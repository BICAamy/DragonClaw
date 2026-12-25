"""Step 4.3 离线测试。用 ORA 的实际接口验证，不连接设备。"""

from contextlib import closing
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from dragonclaw.robot.e05 import E05, JOINTS, URDF, load_yaml
from dragonclaw.robot.motion_scene import color_from_depth, load_scene
from dragonclaw.robot.ora_model import OUTPUT, TOOL, export, readings
from dragonclaw.robot.ora_plan import RUNTIME, plan_request, target_pose, timing_spec, verify_trajectory, xyzw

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
