"""Exercise the real MuJoCo compiler without downloading the robot meshes."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier
from unittest import TestCase

from tron2_pose_studio.reach import world
from tron2_pose_studio.reach.obstacles import Obstacle


class ModelCacheTest(TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.addCleanup(world._compiled_model.cache_clear)
        xml = Path(directory.name) / "mini.xml"
        jaws = "".join(
            f'<body name="grasper_{side}_jaw_{finger}_Link"/>'
            for side in "LR" for finger in ("left", "right")
        )
        xml.write_text(
            '<mujoco><worldbody><body name="base_Link">'
            '<body name="wrist_roll_L_Link"/><body name="wrist_roll_R_Link"/>'
            f'{jaws}</body></worldbody></mujoco>'
        )
        self.xml = str(xml)

    def build(self, height=0.0, yaw=0.0, table=False, **kwargs):
        return world.model(
            self.xml, (), (0.0, 0.0, height), world.TABLE_SIZE, height,
            include_table=table, table_yaw=yaw, **kwargs,
        )

    def test_ignore_only_absent_geometry(self):
        no_table = self.build()
        self.assertIs(no_table, self.build(-0.4, 0.3, jaw_overlap_m=0.06))
        fixture = Obstacle("box", (0, 0, 10), (5, 5, 5))
        first = self.build(obstacles=(fixture,))
        second = self.build(-0.4, obstacles=(fixture,))
        self.assertAlmostEqual(first.geom("fixture_1").pos[2], 0.1)
        self.assertAlmostEqual(second.geom("fixture_1").pos[2], -0.3)

    def test_desk_contact_and_exclusions_stay_distinct(self):
        rigid = self.build(table=True)
        self.assertIsNot(rigid, self.build(table=True, yaw=0.4))
        compliant = self.build(table=True, jaw_overlap_m=0.06)
        self.assertEqual(compliant.ngeom, rigid.ngeom + 1)
        excluded = self.build(table=True, fixed_pairs=(("wrist_roll_L_Link", "wrist_roll_R_Link"),))
        self.assertEqual(excluded.nexclude, rigid.nexclude + 1)

    def test_concurrent_cold_requests_share_model(self):
        ready = Barrier(6)

        def load(_):
            ready.wait(timeout=5)
            return self.build()

        with ThreadPoolExecutor(6) as pool:
            results = list(pool.map(load, range(6)))
        self.assertTrue(all(m is results[0] for m in results))
