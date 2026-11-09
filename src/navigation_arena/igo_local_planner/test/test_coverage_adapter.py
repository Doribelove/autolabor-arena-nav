#!/usr/bin/env python3
"""Task limits and cusp changes must reach IGO, and restore after coverage."""
import importlib.util
from pathlib import Path
import unittest
from unittest import mock

root = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location('coverage_igo_test', str(
    root/'src/application/autolabor_coverage/scripts/coverage_manager.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Adapter(unittest.TestCase):
    def test_cusp_sweep_and_restore(self):
        manager = module.CoverageManager.__new__(module.CoverageManager)
        manager.original_teb = None
        manager.task_max_speed = .8
        manager.task_max_angular_speed = .6
        manager.task_linear_accel = 1.
        manager.task_angular_accel = .5
        manager.entry_position_tolerance = .4
        manager.entry_yaw_tolerance = .4
        manager.hybrid_cusp_position_tolerance = .2
        manager.hybrid_cusp_yaw_tolerance = .2
        manager.hybrid_transit_lookahead_distance = 3.
        original = dict(motion_direction_mode=0, max_vel_x=.8,
                        max_vel_x_backwards=.3, max_vel_theta=.6,
                        acc_lim_x=2., acc_lim_theta=.5,
                        allow_init_with_backwards_motion=True,
                        xy_goal_tolerance=.5, yaw_goal_tolerance=.3,
                        global_plan_overwrite_orientation=True,
                        max_global_plan_lookahead_dist=4.)
        current = dict(original)
        client = mock.Mock()
        client.get_configuration.side_effect = lambda **kwargs: dict(current)
        def update(values):
            self.assertTrue(set(values).issubset(original))
            current.update(values)
            return dict(current)
        client.update_configuration.side_effect = update
        with mock.patch.object(manager, '_local_planner_namespace', return_value='/move_base/IGOLocalPlannerROS'), mock.patch(
                'dynamic_reconfigure.client.Client', return_value=client):
            manager._teb_hybrid_expected_reverse = True
            manager._teb_hybrid_cusp_goal = True
            self.assertTrue(manager._set_teb(.3, hybrid_tracking=True))
            self.assertEqual(current['motion_direction_mode'], -1)
            self.assertEqual(current['max_vel_x'], .6)
            self.assertFalse(current['global_plan_overwrite_orientation'])
            self.assertEqual(current['xy_goal_tolerance'], .2)
            self.assertTrue(manager._set_teb(0., straight_tracking=True, hybrid_tracking=False))
            self.assertEqual(current['motion_direction_mode'], 1)
            self.assertEqual(current['max_vel_x_backwards'], 0.)
            self.assertFalse(current['allow_init_with_backwards_motion'])
            self.assertTrue(manager._restore_teb())
            self.assertEqual(current, original)
            self.assertIsNone(manager.original_teb)


if __name__ == '__main__':
    unittest.main()
