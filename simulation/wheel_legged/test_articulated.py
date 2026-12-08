import unittest
import json
from pathlib import Path
from zipfile import ZipFile

import mujoco

from simulation.wheel_legged.run import Robot, simulate, summarize


class ArticulatedTests(unittest.TestCase):
    def test_step_solids_are_attached_and_tire_meshes_contact_ground(self):
        path = Path(__file__).with_name('cad_geometry.zip')
        with ZipFile(path) as archive:
            metadata = json.loads(archive.read('metadata.json'))
        self.assertEqual(len(metadata['solids']), 235)
        self.assertTrue(all(part['triangles'] > 0 for part in metadata['solids']))
        robot = Robot()
        for side in ('left', 'right'):
            wheel = robot.model.geom(f'{side}_tire')
            self.assertEqual(wheel.type[0], mujoco.mjtGeom.mjGEOM_MESH)
            self.assertEqual(wheel.bodyid[0], robot.model.body(f'{side}_wheel').id)
            self.assertTrue(wheel.contype[0])
        for mesh in metadata['meshes']:
            geom = robot.model.geom(mesh['geom'])
            self.assertEqual(geom.bodyid[0], robot.model.body(mesh['body']).id)

    def test_floating_base_gravity_contact_and_closed_chains(self):
        robot = Robot()
        self.assertEqual(robot.model.nv, 16)
        self.assertEqual(robot.model.neq, 2)
        self.assertEqual(robot.model.nu, 6)
        self.assertEqual(float(robot.model.opt.gravity[2]), -9.81)
        self.assertTrue(all(friction > 0 for friction in robot.model.geom_friction[:, 0]))
        self.assertLess(robot.observe()['closure_error_m'], 1e-10)

    def test_stands_after_two_degree_release(self):
        rows = simulate('stand', seconds=8)
        stats = summarize(rows)
        self.assertFalse(stats['fallen'])
        self.assertGreater(rows[-1]['height_m'] - rows[0]['height_m'], 0.010)
        self.assertLess(stats['peak_pitch_deg'], 8)
        self.assertLess(abs(stats['final_pitch_deg']), 1.5)
        self.assertLess(abs(stats['final_speed_m_s']), 0.035)
        self.assertGreater(stats['both_contact_fraction'], 0.98)

    def test_raises_and_lowers_while_driving_both_directions(self):
        stats = summarize(simulate('combined', seconds=11))
        self.assertFalse(stats['fallen'])
        self.assertGreater(stats['height_travel_m'], 0.035)
        self.assertGreater(stats['max_speed_m_s'], 0.06)
        self.assertLess(stats['min_speed_m_s'], -0.05)
        self.assertLess(stats['peak_pitch_deg'], 8)
        self.assertLess(stats['speed_rmse_m_s'], 0.045)
        self.assertLess(stats['max_closure_error_m'], 0.004)
        self.assertGreater(stats['both_contact_fraction'], 0.98)

    def test_friction_is_part_of_the_force_path(self):
        grippy = simulate('drive', seconds=4, start_pitch_deg=0, friction=0.6)
        slippery = simulate('drive', seconds=4, start_pitch_deg=0, friction=0.02)
        self.assertGreater(len(grippy), 500)
        self.assertFalse(summarize(grippy)['fallen'])
        self.assertTrue(summarize(slippery)['fallen'])
        self.assertLess(slippery[-1]['t_s'], grippy[-1]['t_s'])
