"""Step 4.3 离线测试。用 ORA 的实际接口验证，不连接设备。"""

from contextlib import closing
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from dragonclaw.robot import bridge, execute_plan
from dragonclaw.robot.e05 import E05, JOINTS, URDF, load_yaml
from dragonclaw.robot.motion_scene import color_from_depth, load_scene
from dragonclaw.robot.ora_model import OUTPUT, TOOL, export, readings
from dragonclaw.robot.ora_plan import (
    RUNTIME, collision_message, failure_message, plan_request, target_pose, timing_spec, verify_trajectory, xyzw,
)

ORA = OUTPUT / "runtime"
TIMING = Path(os.environ.get("ORA_TIMING_PYTHON", RUNTIME / "motion-timing/bin/python"))


class PlanningTests(unittest.TestCase):
    def setUp(self):
        self.arm = E05()
        self.degrees = readings()[0]["joints_deg"]
        self.q = np.deg2rad(self.degrees)
        self.start = self.arm.frames(self.q)[TOOL]

    def test_export_kinematics_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = load_yaml(export(self.arm, Path(tmp)))
            self.assertFalse(cfg["load_dynamics"])
            model = cfg["robot_cfg"]["kinematics"]["urdf_path"]
            self.assertTrue(all(float(x.get("effort")) > 0 for x in ET.parse(model).findall("joint/limit")))
            self.assertNotEqual(URDF, Path(model))

    def test_goal_is_grasp_center_in_base(self):
        goal = target_pose(self.start, None, [0, 0, 10])
        np.testing.assert_allclose(goal[:3, 3] * 1000, [532.398, -129.552, 280.623], atol=0.001)
        np.testing.assert_allclose(goal[:3, :3], self.start[:3, :3])
        actual = target_pose(self.start, [500, -120, 300, 0, 0, 90], None)
        np.testing.assert_allclose(xyzw(actual), [.5, -.12, .3, 0, 0, np.sqrt(.5), np.sqrt(.5)])

    def test_reject_incomplete_or_wrong_endpoint(self):
        answer = {"timing": {"report": {"fraction_of_move": 0.9}},
                  "trajectory": {"positions": [self.q.tolist()] * 2, "joint_names": JOINTS, "dt_s": .004}}
        with self.assertRaisesRegex(ValueError, "完整路径"):
            verify_trajectory(self.arm, answer, self.degrees, self.start)
        answer["timing"]["report"]["fraction_of_move"] = 1
        with self.assertRaisesRegex(ValueError, "终点超差"):
            verify_trajectory(self.arm, answer, self.degrees, target_pose(self.start, None, [0, 0, 10]))

    def test_extrinsics_are_column_major(self):
        extr = SimpleNamespace(rotation=[0, 1, 0, -1, 0, 0, 0, 0, 1], translation=[0.03, 0, 0])
        np.testing.assert_allclose(color_from_depth(extr) @ [1, 0, 0, 1], [.03, 1, 0, 1])

    def test_goal_collision_and_ik_failure_have_distinct_messages(self):
        answer = {"reason": "goal_unreachable"}
        self.assertNotIn("碰撞", failure_message(answer))
        answer["detail"] = {"goal_diagnosis": {
            "cause": "robot_in_collision", "link": "pgc_fingers", "penetration_m": .0134944,
        }}
        self.assertEqual(failure_message(answer), "指尖与场景碰撞，模型重叠 13.49 mm")
        self.assertIn("碰撞", failure_message({"reason": "goal_in_collision"}))
        self.assertEqual(collision_message({"link": "self_collision"}), "自碰撞")

    def test_reject_wrong_start_before_servo(self):
        robot = Mock()
        robot.request.side_effect = [["1", "1", "1000"], ["0", "1"] + ["0"] * 11, ["0"] * 6]
        with self.assertRaisesRegex(ValueError, "起点"):
            execute_plan.execute(robot, [self.degrees] * 2, .004)
        self.assertEqual([call.args[0] for call in robot.request.call_args_list],
                         ["ReadHoldingRegisters", "ReadRobotState", "ReadActPos"])

    def test_execute_command_needs_no_keyboard_input(self):
        points = [self.degrees] * 2
        with patch.object(sys, "argv", ["execute_plan", "20261225_143516_896752"]), \
                patch.object(execute_plan, "download"), patch.object(execute_plan, "RobotCommands") as connect, \
                patch.object(execute_plan, "prepare", return_value=(points, .004)), \
                patch.object(execute_plan, "execute") as execute, patch("builtins.input") as prompt:
            execute_plan.main()
        prompt.assert_not_called()
        execute.assert_called_once_with(connect.return_value, points, .004)

    def test_drained_buffer_does_not_stop_approaching_arm(self):
        goal = [-10.3002, -91.2011, 29.9121, -187.2481, 26.3846, 178.7922]
        partial = [-11.753, -64.356, 86.914, -185.648, 58.7, 175.113]
        start = [-11.936, -60.855, 96.882, -185.442, 62.921, 174.635]
        points = np.linspace(start, goal, 2876)
        active = [1, 1] + [0] * 10 + [1]
        stopped = [0, 1] + [0] * 10 + [1]
        robot = Mock()
        robot.request.side_effect = [
            [], [0, 0, 0], [], [0, 0, 2876], [], [0, 2876, 2876],
            active, partial, active, goal, [], stopped, [33], goal,
        ]
        with patch.object(bridge, "BATCH_SIZE", len(points)), patch.object(bridge.time, "sleep"), \
                patch.object(bridge.time, "monotonic", side_effect=[0, 2.901, 2.905, 11.51, 11.52]):
            drained, elapsed, actual = bridge.stream(robot, points, .004)
        self.assertEqual((drained, elapsed), (2.901, 11.51))
        np.testing.assert_allclose(actual, goal)
        self.assertEqual([c.args[0] for c in robot.request.call_args_list[-6:]],
                         ["ReadRobotState", "ReadActPos", "GrpStop", "ReadRobotState", "ReadCurFSM", "ReadActPos"])

    def test_partial_motion_cannot_report_success(self):
        state = [0, 1] + [0] * 10 + [1]
        for before, after, expected in ((1, 1, TimeoutError), (0, 1, RuntimeError)):
            robot = Mock()
            robot.request.side_effect = [
                [], [0, 0, 0], [], [0, 0, 2], [], [0, 2, 2], state, [before] * 6, [], state, [33], [after] * 6,
            ]
            with patch.object(bridge.time, "sleep"), \
                    patch.object(bridge.time, "monotonic", side_effect=[0, .03, 2.1, 2.2]), \
                    self.assertRaisesRegex(expected, "未到达轨迹终点"):
                bridge.stream(robot, [[0] * 6] * 2, .004)
            self.assertEqual(sum(c.args[0] == "GrpStop" for c in robot.request.call_args_list), 1)

    def test_rejected_upload_does_not_start_motion(self):
        robot = Mock()
        robot.request.side_effect = [[], [0, 0, 0], RuntimeError("PushServoEsJ,Fail")]
        with self.assertRaisesRegex(RuntimeError, "PushServoEsJ"):
            bridge.stream(robot, [self.degrees] * 2, .004)
        self.assertEqual([call.args[0] for call in robot.request.call_args_list],
                         ["InitServoEsJ", "ReadServoEsJState", "PushServoEsJ"])

    def test_interrupted_motion_calls_stop(self):
        robot = Mock()
        robot.request.side_effect = [[], [0, 0, 0], [], [0, 0, 2], [], KeyboardInterrupt(), []]
        with patch.object(bridge.time, "sleep"), self.assertRaises(KeyboardInterrupt):
            bridge.stream(robot, [self.degrees] * 2, .004)
        self.assertEqual(robot.request.call_args.args, ("GrpStop", 0))

    @unittest.skipUnless((ORA / "ora").exists(), "需要已注册 E05-Pro 的 ORA")
    def test_depth_snapshot_and_plan_request(self):
        sys.path.insert(0, str(ORA))
        self.addCleanup(sys.path.pop, 0)
        from ora.environment.controllers import depth_world, motion_planner

        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / "calib.yaml"
            wrist = {"serial": "test", "translation_unit": "m", "T_flange_wrist": np.eye(4).tolist()}
            config.write_text(yaml.safe_dump({"tool": self.arm.calib["tool"], "wrist": wrist}))
            arm = E05(config)
            path = Path(tmp) / "scene.npz"
            color_depth = np.eye(4)
            color_depth[0, 3] = 0.032
            np.savez(path, joints_deg=self.degrees, position=1000, wrist_serial=wrist["serial"],
                     wrist_K=np.eye(3), wrist_T_color_depth=color_depth, wrist_depth_m=[[0.4]])
            q, world = load_scene(path, arm, Path(tmp))
            data = depth_world.read_world_inputs(Path(world["input"]["path"]), world["input"]["sha256"])
            np.testing.assert_allclose(data.joint_positions, self.q)
            np.testing.assert_allclose(data.cameras[0].cam2world_cv, arm.frames(q)["wrist_color"] @ color_depth)
            for scene in (world, {"model": "none"}):
                request = plan_request(arm, q, self.start, scene)
                self.assertEqual(request["goal"]["tool_frame"], TOOL)
                self.assertEqual(request["timing"]["tick_s"], 0.004)
                motion_planner.validate_check_request({
                    "schema": motion_planner.CHECK_REQUEST_SCHEMA, "robot": request["robot"],
                    "start": request["start"], "world": scene, "path": [q.tolist()],
                    "allowed_links": [], "tolerance_m": 0,
                })

    @unittest.skipUnless(TIMING.is_file() and (ORA / "ora").exists(), "需要 ORA 轨迹定时环境")
    def test_real_timing_worker(self):
        sys.path.insert(0, str(ORA))
        self.addCleanup(sys.path.pop, 0)
        from ora.environment.controllers.motion_retime import TimingClient, retime_request

        rows = np.linspace(self.q, self.q + np.deg2rad([0, 0, 0, 0, 0, 1]), 5)
        frames = [self.arm.frames(row)[TOOL] for row in rows]
        request = retime_request(timing_spec(self.arm), JOINTS, rows.tolist(), list(map(xyzw, frames)))
        with closing(TimingClient(TIMING)) as client:
            result = client.retime(request)
        self.assertEqual(result["status"], "timed", result["detail"])
        plan = {"timing": result, "trajectory": result["trajectory"]}
        points, distance, angle = verify_trajectory(self.arm, plan, self.degrees, frames[-1])
        self.assertGreater(len(points), 5)
        self.assertLess(distance + angle, 1e-6)
        np.testing.assert_allclose(points[-1], np.degrees(rows[-1]))


if __name__ == "__main__":
    unittest.main()
