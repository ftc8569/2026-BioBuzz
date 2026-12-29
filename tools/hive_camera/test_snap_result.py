import math
import unittest

import numpy as np

from hive_snapscript import UP_CAMERA, rz
from snap_result import decode_snap_result


class SnapResultTests(unittest.TestCase):
    def test_missing_python_output_does_not_assume_pipeline_slot(self):
        result = decode_snap_result({'Results': {'pID': 9}})
        self.assertEqual(result['status'], 'unavailable')
        self.assertEqual(result['pipeline_index'], 9)
        self.assertEqual(
            result['reason'],
            'No HIVE Python output; verify the configured SnapScript pipeline is active',
        )

    def test_flags_zero_never_becomes_a_zero_angle_pose(self):
        result = decode_snap_result({
            'Results': {
                'pID': 8, 'ta': 1.15, 'tl': 90,
                'PythonOut': [0, 0, 0, 0, 0, 0, 0, 100],
            }
        })
        self.assertEqual(result['status'], 'no usable pose')
        self.assertNotIn('position_m', result)
        self.assertNotIn('hive_delta_deg', result)

    def test_malformed_flag_values_are_unavailable_without_pose(self):
        for flags in (3.5, -2, 16):
            with self.subTest(flags=flags):
                result = decode_snap_result({
                    'Results': {
                        'pID': 8,
                        'PythonOut': [flags, 0.1, -0.2, 0.8, 15, 23, -31, 100],
                    }
                })
                self.assertEqual(result['status'], 'unavailable')
                self.assertEqual(
                    result['reason'],
                    'No HIVE Python output; verify the configured SnapScript pipeline is active',
                )
                self.assertNotIn('position_m', result)
                self.assertNotIn('hive_delta_deg', result)
                self.assertNotIn('rotation_camera_to_field', result)

    def test_exact_negative_one_remains_clock_synchronization(self):
        result = decode_snap_result({
            'PythonOut': [-1, 0.1, -0.2, 0.8, 15, 23, -31, 100],
        })
        self.assertEqual(result['status'], 'synchronizing clocks')
        self.assertNotIn('position_m', result)
        self.assertNotIn('hive_delta_deg', result)

    def test_nontracking_result_preserves_solver_latency(self):
        result = decode_snap_result({
            'Results': {
                'tl': 12.5,
                'PythonOut': [0, 0, 0, 0, 0, 0, 0, 100],
            }
        })
        self.assertEqual(result['status'], 'no usable pose')
        self.assertEqual(result.get('solve_ms'), 12.5)
        self.assertNotIn('position_m', result)
        self.assertNotIn('hive_delta_deg', result)

    def test_nontracking_result_omits_absent_or_malformed_solver_latency(self):
        for latency in ('missing', None, 'invalid', float('nan')):
            with self.subTest(latency=latency):
                results = {'PythonOut': [0, 0, 0, 0, 0, 0, 0, 100]}
                if latency != 'missing':
                    results['tl'] = latency
                result = decode_snap_result({'Results': results})
                self.assertNotIn('solve_ms', result)

    def test_visible_hives_keep_their_angles_and_pipeline(self):
        result = decode_snap_result({
            'Results': {
                'pID': 9, 'ts': 123, 'tl': 12,
                'PythonOut': [7, 0.1, -0.2, 0.8, 15, 23, -31, 100],
            }
        })
        self.assertEqual(result['status'], 'tracking')
        self.assertEqual(result['pipeline_index'], 9)
        self.assertEqual(result['hive_delta_deg'], {'red': 23.0, 'blue': -31.0})
        self.assertEqual(result['frame_timestamp'], 123)
        self.assertEqual(result['solve_ms'], 12)

    def test_missing_hive_visibility_bit_does_not_create_angle(self):
        result = decode_snap_result({
            'PythonOut': [3, 0.1, -0.2, 0.8, 15, 23, 0, 100],
        })
        self.assertEqual(result['hive_delta_deg'], {'red': 23.0})
        self.assertNotIn('blue', result['hive_delta_deg'])

    def test_ninety_degree_image_yaw_rotates_field_heading(self):
        def packet(yaw):
            return {'PythonOut': [1, 0.1, -0.2, 0.8, yaw, 0, 0, 100]}

        zero = decode_snap_result(packet(0))
        quarter_turn = decode_snap_result(packet(90))
        np.testing.assert_allclose(
            quarter_turn['rotation_camera_to_field'],
            rz(math.pi / 2) @ zero['rotation_camera_to_field'],
            atol=1e-12,
        )


if __name__ == '__main__':
    unittest.main()
