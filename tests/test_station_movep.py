"""Local regressions for LimX planning. Never send commands to a robot."""
import json
from threading import Event
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from tron2_pose_studio.client import Tron2OfficialClient
from tron2_pose_studio.station import movep
from tron2_pose_studio.station.isaac import Isaac, wire_command
from tron2_pose_studio.station.isaac_worker import unpack_rows


class MovePTests(TestCase):
    def setUp(self):
        self.task = Obj(side="right", shift=np.array([0, 0, -.042]), goal=np.eye(3),
                        target=lambda cm: np.array([.45, -.2, -.40]), scene=Obj(start=(0.,)*16))
        self.planner = movep.Planner("example.invalid", "/offline")
        self.tcp = (.45, -.2, -.358, 1., 0., 0., 0.)
        self.rows = np.zeros((601, 14))
        self.rows[:, 7] = np.linspace(0, .3, 601)
        self.planner.request = Mock(return_value=(0, self.rows))

    def test_right_arm_pose_and_playback(self):
        res = self.planner.solve(self.task, None, 50, Event())
        args = self.planner.request.call_args.args[0]
        self.assertEqual(args[:2], [1, 2.])
        np.testing.assert_allclose(args[16:], self.tcp)
        route = res["route"]
        self.assertEqual(route.mode, "MoveP")
        np.testing.assert_allclose(route.sample(np.arange(601)/300)[0], self.rows[:, 7:], atol=1e-12)
    def test_linear_and_point_routes_skip_studio_geometry(self):
        from tron2_pose_studio.station import diagnostics as d
        self.task.scene.openings = (95., 95.)
        self.task.limits = d.CURRENT
        pose = d.Pose(self.task.scene.start, self.task.scene.openings)
        for mode, group in (("MoveL", 3), ("MoveP", 1)):
            res = self.planner.solve(self.task, None, 50, Event(), mode)
            self.assertEqual(self.planner.request.call_args.args[0][0], group)
            self.assertEqual(res["route"].scaled(50).mode, mode)
            with patch.object(d, "World", side_effect=AssertionError):
                self.assertEqual(d.review(self.task, None, res["route"], pose), "checked")

    def test_cache_is_exact_and_separates_planners(self):
        planner = movep.Planner("example.invalid", "/offline")
        with patch.object(planner, "_exchange", return_value=(11, None)) as solve:
            for group, z in [(0, .1), (0, .1), (2, .1), (0, .101)]:
                planner.request([group, z], Event())
            self.assertEqual(solve.call_count, 3)

    def test_slow_move_p_offers_preview_only(self):
        from concurrent.futures import Future
        from tron2_pose_studio.station.app import Station
        p = Future()
        linear = Future()
        state = Obj(linear_due=1., linear_preview=None, pending=p, pool=Mock(), status="planning",
                    task=lambda: (self.task, None), movel=Mock(), percent=50, cancel=Event(),
                    planner="movep", route=None)
        state.pool.submit.return_value = linear
        self.assertFalse(Station.preview_linear(state, .7))
        state.pool.submit.assert_not_called()
        self.assertFalse(Station.preview_linear(state, 1.1))
        state.pool.submit.assert_called_once_with(state.movel.solve, self.task, None, 50, state.cancel, "MoveL")
        linear.set_result({"status": "ok"})
        self.assertTrue(Station.preview_linear(state, 2.))
        self.assertFalse(p.cancelled())
        self.assertIsNone(state.route)
        self.assertEqual(state.planner, "movep")

    def test_linear_failures(self):
        for code, status in ((11, "bound"), (9, "no_ik"), (13, "movel_wrist")):
            self.planner.request.return_value = code, None
            res = self.planner.solve(self.task, None, 50, Event(), "MoveL")
            self.assertEqual(res["status"], status)
            self.assertFalse(res["paths"])

    def test_failure_never_uses_studio(self):
        for code, status in ((11, "movep_iterations"), (7, "no_ik"), (-1, "movep_same"), (8, "movep_limit")):
            self.planner.request.return_value = code, None
            result = self.planner.solve(self.task, None, 50, Event())
            self.assertEqual(result["status"], status)
            self.assertFalse(result["paths"])

    def test_ws_command(self):
        client = Mock()
        client.request.return_value = {"data": {"result": "success"}}
        Tron2OfficialClient.move_p(client, "right", self.tcp, 2.)
        client.request.assert_called_once_with("request_movep",
            {"target_group": 1, "time": 2., "pos": list(self.tcp)})

    def test_ws_linear(self):
        client = Mock()
        client.request.return_value = {"data": {"result": "success"}}
        Tron2OfficialClient.move_l(client, "left", self.tcp, 2.)
        client.request.assert_called_once_with("request_movel", {"waypoints": [
            {"target_group": 0, "execution_duration": 2., "execution_speed": 0.,
             "execution_acc": 0., "blending_radius": 0., "poses": list(self.tcp)}]})

    def test_isaac_command(self):
        for mode in ("MoveP", "MoveL"):
            sim = Obj(tx=Mock(), transmit=Mock(), serial=5)
            Isaac.submit_pose(sim, "left", Obj(tcp=self.tcp, duration=2., mode=mode))
            msg = unpack_rows(json.loads(wire_command(sim.tx.submit.call_args.args[1])))
            self.assertEqual(msg, dict(id=6, method=mode, side="left", tcp=list(self.tcp), duration=2.))

    def test_pair_previews_left_then_right_and_retains_native_method(self):
        from tron2_pose_studio.station import diagnostics as d

        self.task.scene.openings = (95., 95.)
        self.task.limits = d.CURRENT
        left = Obj(**vars(self.task))
        left.side = "left"
        left.target = lambda cm: np.array([.45, .2, -.40])
        pair = [(left, None), (self.task, None)]
        pose = d.Pose(self.task.scene.start, self.task.scene.openings)
        for method, first in (("MoveP", 0), ("MoveL", 2)):
            self.planner.request.reset_mock()
            self.planner.request.side_effect = [(0, np.roll(self.rows, 7, axis=1)), (0, self.rows)]
            result = self.planner.solve_pair(pair, 50, Event(), method)
            route = result["route"]
            self.assertEqual([c.args[0][0] for c in self.planner.request.call_args_list], [first, first + 1])
            self.assertEqual((route.mode, route.duration), (method, 2.))
            self.assertEqual(len(route.tcp), 14)
            self.assertEqual((route.tcp[1], route.tcp[8]), (.2, -.2))
            self.assertEqual(d.review(self.task, None, route, pose, pair), "checked")
            np.testing.assert_allclose(route.vertices[-1, [0, 7]], [.3, .3])
            self.planner.request.side_effect = [(-1, None), (0, self.rows)]
            one = self.planner.solve_pair(pair, 50, Event(), method)
            np.testing.assert_allclose(one["trace"], self.rows)
            self.planner.request.side_effect = [(0, np.roll(self.rows, 7, axis=1)), (4, None)]
            self.assertFalse(self.planner.solve_pair(pair, 50, Event(), method)["paths"])

    def test_paired_sdk_payloads(self):
        client = Mock()
        client.request.return_value = {"data": {"result": "success"}}
        poses = [*self.tcp, *self.tcp]
        for fn, title in ((Tron2OfficialClient.move_p, "request_movep"), (Tron2OfficialClient.move_l, "request_movel")):
            client.reset_mock()
            for side, wrong in (("left", poses), ("both", self.tcp), ("bad", self.tcp)):
                with self.assertRaises(ValueError):
                    fn(client, side, wrong, 2.)
            fn(client, "both", poses, 2.)
            client.request.assert_called_once()
            name, payload = client.request.call_args.args
            self.assertEqual(name, title)
            point = payload["waypoints"][0] if "waypoints" in payload else payload
            self.assertEqual(point["target_group"], 2)
            self.assertEqual(point.get("pos", point.get("poses")), poses)
