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

    def test_delayed_point_does_not_shorten_next_interval(self):
        # 第二个点晚 3.5 ms，第三个点仍需间隔 4 ms。
        lateness = iter((0, 0.0035, 0))
        robot = Mock()
        with patch.object(bridge, "wait_until", side_effect=lambda t: t + next(lateness)):
            intervals = bridge.stream(robot, [[0] * 6] * 3, 0.004)
        commands = [call.args[0] for call in robot.request.call_args_list]
        self.assertEqual(commands, ["StartServo", "PushServoJ", "PushServoJ", "PushServoJ", "GrpStop"])
        np.testing.assert_allclose(intervals, [7.5, 4.0], atol=1e-5)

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
