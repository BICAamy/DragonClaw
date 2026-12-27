"""离线核对 Step 4.2 的坐标、规划模型和轨迹接口。"""

from contextlib import redirect_stdout
from io import BytesIO, StringIO
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

from dragonclaw.robot import bridge
from dragonclaw.robot.e05 import E05, FLANGE, JOINTS, load_yaml, pose
from dragonclaw.robot.ora_model import export, fixture, parity_samples, readings
from dragonclaw.robot.read_state import show_limits


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.arm = E05()

    def test_fk_samples_and_tools(self):
        for row, sample in zip(readings(), parity_samples(self.arm)):
            q = np.deg2rad(row["joints_deg"])
            frames = self.arm.frames(q)
            np.testing.assert_allclose(frames["grasp_tcp"], sample["simulator"], atol=0.00005)
            delta = np.linalg.inv(frames["grasp_tcp"]) @ frames["probe_tcp"]
            np.testing.assert_allclose(delta[:3, 3], [0, 0, 0.10064], atol=1e-10)
        np.testing.assert_allclose(self.arm.frames(np.zeros(6))[FLANGE][:3, 3], [0, 0, 1.204], atol=1e-12)

    def test_nonzero_ucs_and_tool(self):
        ucs, tcp = [10, 20, 30, 0, 0, 90], [0, 0, 100, 30, 0, 0]
        # 零关节时法兰在基座正上方 1204 mm，UCS 绕 Z 旋转了 90°。
        sample = self.arm.compare([0]*6 + [-20, 10, 1274, 30, 0, -90] + tcp + ucs)
        np.testing.assert_allclose(sample["simulator"], sample["planner"], atol=1e-12)

    def test_cameras(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = {"tool": self.arm.calib["tool"]}
            path = Path(tmp) / "calib.yaml"
            path.write_text(yaml.safe_dump(config))
            arm = E05(path)
            self.assertNotIn("wrist_color", arm.frames(np.zeros(6)))
            with self.assertRaisesRegex(ValueError, "T_flange_wrist"):
                arm.point_in_base("wrist", [0, 0, 0], np.zeros(6))
            with self.assertRaisesRegex(ValueError, "T_base_global"):
                arm.point_in_base("global", [0, 0, 0])
            model = export(arm, Path(tmp))
            self.assertNotIn("wrist_color", model.read_text())
            self.assertNotIn("wrist_color", (Path(tmp) / "e05_pro.urdf").read_text())

            wrist = np.eye(4)
            wrist[:3, 3] = [10, 20, 30]
            config["wrist"] = {"translation_unit": "mm", "T_flange_wrist": wrist.tolist()}
            config["global"] = {"translation_unit": "m", "T_base_global": pose([10, 20, 30, 0, 0, 90]).tolist()}
            path.write_text(yaml.safe_dump(config))
            arm = E05(path)
            np.testing.assert_allclose(arm.point_in_base("wrist", [0, 0, 0], np.zeros(6)), [10, 20, 1234])
            np.testing.assert_allclose(arm.point_in_base("global", [100, 0, 0]), [10, 120, 30])
            kin = load_yaml(export(arm, Path(tmp)))["robot_cfg"]["kinematics"]
            self.assertIn("wrist_color", kin["collision_spheres"])
            self.assertIn("wrist_color_joint", Path(kin["urdf_path"]).read_text())

    def test_export(self):
        with tempfile.TemporaryDirectory() as tmp:
            kin = load_yaml(export(self.arm, Path(tmp)))["robot_cfg"]["kinematics"]
            self.assertTrue(Path(kin["urdf_path"]).exists())
            self.assertEqual(kin["cspace"]["joint_names"], JOINTS)
            self.assertEqual(kin["tool_frames"], ["grasp_tcp"])
            self.assertEqual(len(kin["collision_link_names"]), 9 if self.arm.wrist is None else 10)
            self.assertEqual(len(fixture(self.arm, parity_samples(self.arm))["chain"]), 6)
            np.testing.assert_allclose(np.degrees(self.arm.upper), [360, 135, 153, 360, 180, 360])
            np.testing.assert_allclose(self.arm.lower, -self.arm.upper)
            np.testing.assert_allclose(np.degrees(self.arm.rated_speed), [180]*4 + [200]*2)

    def test_read_only_limits(self):
        def respond(box, arm, result):
            result.extend([360, 135, 153, 360, 180, 360, -360, -135, -153, -360, -180, -360])
            return 0

        client = Mock()
        client.HRIF_ReadMaxRange.side_effect = respond
        for command in (client.HRIF_ReadJointMaxVel, client.HRIF_ReadJointMaxAcc, client.HRIF_ReadJointMaxJerk):
            command.return_value = 1
        with redirect_stdout(StringIO()) as text:
            show_limits(client)
        self.assertIn("关节下限（°） [-360.0, -135.0", text.getvalue())


class BridgeTests(unittest.TestCase):
    def test_no_jump_or_reordered_joints(self):
        arm = E05()
        q = readings()[0]["joints_deg"]
        path = {"joint_names": JOINTS, "dt_s": 0.004, "positions": [np.deg2rad(q).tolist()] * 2}
        np.testing.assert_allclose(bridge.joint_targets(arm, path, q), [q, q])
        for change in ({"joint_names": JOINTS[::-1]}, {"dt_s": 1.0}, {"positions": [[0]*6, [0]*6]},
                       {"positions": [np.deg2rad(q), [0]*6]}, {"positions": [[np.nan]*6]*2}):
            with self.assertRaises(ValueError):
                bridge.joint_targets(arm, dict(path, **change), q)

    def test_2811_waypoints_are_buffered_before_start(self):
        points = np.linspace([-10] * 6, [1] * 6, 2811).tolist()
        counts = iter([0, 500, 1000, 1500, 2000, 2500, 2811, 2811, 2811])
        indices = iter([0] * 7 + [3, 2811])
        moving = iter([1, 1, 0])

        def reply(name, *fields, show):
            if name == "ReadServoEsJState":
                return [0, next(indices), next(counts)]
            if name == "ReadRobotState":
                return [next(moving), 1] + [0] * 10 + [1]
            if name == "ReadCurFSM":
                return [33]
            if name == "ReadActPos":
                return points[-1]

        robot = Mock()
        robot.request.side_effect = reply
        with patch.object(bridge.time, "sleep") as sleep, \
                patch.object(bridge.time, "monotonic", side_effect=[0, .03, 11.25, 11.26, 11.27]):
            bridge.stream(robot, points, 0.004)
        calls = [call.args for call in robot.request.call_args_list if not call.args[0].startswith("Read")]
        self.assertEqual([c[0] for c in calls], ["InitServoEsJ"] + ["PushServoEsJ"] * 6
                         + ["StartServoEsJ", "GrpStop"])
        self.assertEqual(calls[-2], ("StartServoEsJ", 0, 0.004, 0.05))
        self.assertEqual([c[2] for c in calls[1:7]], [500] * 5 + [311])
        rows = np.vstack([np.array(c[3:], dtype=float).reshape(c[2], 7) for c in calls[1:7]])
        np.testing.assert_array_equal(rows[:, 0], np.arange(2811))
        np.testing.assert_allclose(rows[:, 1:], points, atol=1e-9)
        self.assertTrue(all(c.args[0] > .020 for c in sleep.call_args_list))

    def test_reset_and_receipt_can_lag_without_resending(self):
        robot = Mock()
        stopped = [0, 1] + [0] * 10 + [1]
        q = [0] * 6
        robot.request.side_effect = [
            [], [0, 500, 500], [1, 0, 0], [0, 0, 0],  # 初始化还在清上一段
            [], [0, 0, 0], [0, 0, 500],  # 首次回读尚未更新
            [], [0, 500, 500], stopped, q, [], stopped, [27], stopped, [33], q,
        ]
        with patch.object(bridge.time, "sleep") as sleep, \
                patch.object(bridge.time, "monotonic", side_effect=[0, 1, 2, 2.1, 2.2]):
            bridge.stream(robot, [q] * 500, .004)
        commands = [c.args[0] for c in robot.request.call_args_list]
        self.assertEqual(commands.count("PushServoEsJ"), 1)
        self.assertEqual(commands.index("StartServoEsJ"), 7)
        self.assertEqual(commands.count("ReadCurFSM"), 2)
        self.assertGreaterEqual(sleep.call_args_list[0].args[0], .05)

    def test_descent_reloads_only_its_missing_first_batch(self):
        q = [-12.957, -82.713, 15.485, 0, 81.802, 59.683]
        stopped = [0, 1] + [0] * 10 + [1]
        empty = [0, 0, 0]
        robot = Mock()
        robot.request.side_effect = [
            [], empty, [], *([empty] * 20), stopped, [33], q,
            [], empty, [], [0, 0, 500], [], [0, 0, 1000], [], [0, 0, 1500], [], [0, 0, 1876],
            stopped, [33], q, [], [0, 1876, 1876], stopped, q, [], stopped, [33], q,
        ]
        with patch.object(bridge.time, "sleep"), redirect_stdout(StringIO()), \
                patch.object(bridge.time, "monotonic", side_effect=[0, 2, 7.51, 7.52]):
            bridge.stream(robot, [q] * 1876, .004)
        sent = [c.args for c in robot.request.call_args_list if not c.args[0].startswith("Read")]
        self.assertEqual([c[0] for c in sent], ["InitServoEsJ", "PushServoEsJ", "InitServoEsJ"]
                         + ["PushServoEsJ"] * 4 + ["StartServoEsJ", "GrpStop"])
        self.assertEqual(sent[1], sent[3])
        self.assertEqual([c[3] for c in sent[3:7]], [0, 500, 1000, 1500])

    def test_first_batch_recovery_limits(self):
        idle = [0, 1] + [0] * 10 + [1]
        q = [0] * 6
        empty = [0, 0, 0]
        missing = [[], empty, []] + [empty] * 20
        for replies, expected, pushes in [
            (missing + [idle, [33], q] + missing, TimeoutError, 2),
            (missing + [idle, [33], [1] * 6], ValueError, 1),
            (missing + [idle, [27]], RuntimeError, 1),
            ([[], empty, [], [0, 0, 10]] + [empty] * 19, TimeoutError, 1),
            ([[], empty, [], [0, 0, 500], []] + [empty] * 20, TimeoutError, 2),
        ]:
            robot = Mock()
            robot.request.side_effect = replies
            with patch.object(bridge.time, "sleep"), redirect_stdout(StringIO()), self.assertRaises(expected):
                bridge.stream(robot, [q] * 1876, .004)
            names = [c.args[0] for c in robot.request.call_args_list]
            self.assertEqual(names.count("PushServoEsJ"), pushes)
            self.assertNotIn("StartServoEsJ", names)

    def test_reload_replaces_old_ramp_with_measured_start(self):
        arm = E05()
        q = np.array([-16.1153, -84.2148, 12.3414, 0, 83.4438, 51.4647])
        actual = np.array([-16.116, -84.215, 12.341, .001, 83.444, 51.464])
        first = actual - [-.004, -.005, -.004, 0, 0, -.001]
        path = [q.tolist()] * 1877
        expected = bridge.connect_start(arm, actual, path)
        n = len(expected)
        idle, empty = [0, 1] + [0] * 10 + [1], [0, 0, 0]
        robot = Mock()
        robot.request.side_effect = [
            first, [], empty, [], *([empty] * 20), idle, [33], actual,
            [], empty, [], [0, 0, 500], [], [0, 0, 1000], [], [0, 0, 1500], [], [0, 0, n],
            idle, [33], actual, [], [0, n, n], idle, q, [], idle, [33], q,
        ]
        with patch.object(bridge.time, "sleep"), redirect_stdout(StringIO()), \
                patch.object(bridge.time, "monotonic", side_effect=[0, 2, (n - 1) * .004, 8]):
            result = bridge.run_segment(robot, path, .004, arm=arm)
        pushes = [c.args for c in robot.request.call_args_list if c.args[0] == "PushServoEsJ"]
        rows = np.vstack([np.array(c[3:], float).reshape(-1, 7) for c in pushes[1:]])
        self.assertEqual(result["count"], n)
        np.testing.assert_array_equal(rows[:, 0], np.arange(n))
        np.testing.assert_allclose(rows[0, 1:], actual)
        np.testing.assert_allclose(rows[:, 1:], expected, atol=1e-9)

    def test_refill_only_when_buffer_has_room(self):
        robot = Mock()
        state = [1, 1] + [0] * 10 + [1]
        robot.request.side_effect = [
            [], [0, 0, 0], [], [0, 0, 2], [],  # 预装前两个点并启动
            [1, 0, 2], state, [0, 1, 2], state, [],  # 空出位置后补一个点
            [0, 3, 3], state, [0] * 6, [], [0, 1] + [0] * 10 + [1], [33], [0] * 6,
        ]
        with patch.object(bridge, "BUFFER_SIZE", 2), patch.object(bridge, "BATCH_SIZE", 2), \
                patch.object(bridge.time, "sleep"), \
                patch.object(bridge.time, "monotonic", side_effect=[0, .03, .06, .09, .10, .11]):
            bridge.stream(robot, [[0] * 6] * 3, .004)
        pushes = [c.args for c in robot.request.call_args_list if c.args[0] == "PushServoEsJ"]
        self.assertEqual([c[2:4] for c in pushes], [(2, 0), (1, 2)])

    def test_explicit_plan_and_connection_required(self):
        with self.assertRaises(TypeError):
            bridge.serve_once(None)
        for plan in (None, {"status": "refused"}):
            with self.assertRaises(ValueError):
                bridge.submit(bridge.PORT, plan)

    def test_json_packets(self):
        packet = BytesIO()
        for row in readings():
            bridge.send_json(packet, {"joints_deg": row["joints_deg"]})
        packet.seek(0)
        for row in readings():
            self.assertEqual(bridge.receive_json(packet)["joints_deg"], row["joints_deg"])


if __name__ == "__main__":
    unittest.main()
