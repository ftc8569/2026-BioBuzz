import unittest
import numpy as np
from localize import tag_pose, camera_rotation, solve, decode

class LocalizationTests(unittest.TestCase):
    def observations(self, camera, red=0.7, blue=-0.6):
        return [(i, np.linalg.inv(camera) @ tag_pose(i, red if i < 38 else blue))
                for i in (30, 32, 38, 41)]

    def test_upward_camera(self):
        camera = np.eye(4)
        camera[:3,:3] = camera_rotation(0.45, 90, 0)
        camera[:3,3] = [0.3, -0.4, 0.5]
        result = solve(self.observations(camera))
        np.testing.assert_allclose(result['position_m'], camera[:3,3], atol=1e-4)
        self.assertAlmostEqual(result['hive_delta_deg']['red'], np.degrees(0.7), places=3)
        self.assertLess(result['fit_error'], 1e-5)

    def test_arbitrary_camera_with_anchor(self):
        camera = np.eye(4)
        camera[:3,:3] = camera_rotation(-0.8, 37, 22)
        camera[:3,3] = [-0.2, 0.6, 0.8]
        result = solve(self.observations(camera), free=True, known_red=0.7)
        np.testing.assert_allclose(result['position_m'], camera[:3,3], atol=1e-4)
        np.testing.assert_allclose(result['rotation_camera_to_field'], camera[:3,:3], atol=1e-4)

    def test_unanchored_free_pose_rejected(self):
        with self.assertRaises(ValueError):
            solve([(30, np.eye(4))], free=True)

    def test_empty_and_missing_poses(self):
        self.assertEqual(decode({'Fiducial':[{'fID':30}]}), [])
        self.assertIsNone(solve([]))

class NativeRegressionTests(unittest.TestCase):
    def test_live_native_axes_fit_upward_camera(self):
        import json
        from pathlib import Path
        packet = json.loads((Path(__file__).parent/'fixtures/native_tags.json').read_text())
        result = solve(decode(packet))
        self.assertIsNotNone(result, 'Native Limelight poses must fit the upward camera model')
        self.assertLess(result['fit_error'], .03)

    def test_configured_tilt_and_single_hive(self):
        for pitch,roll in [(35,17),(90,-50),(120,20)]:
            camera = np.eye(4)
            camera[:3,:3] = camera_rotation(2.5,pitch,roll)
            camera[:3,3] = [.2,.1,.4]
            obs = [(i,np.linalg.inv(camera) @ tag_pose(i,-.5)) for i in [38,39]]
            result = solve(obs,pitch=pitch,roll=roll)
            self.assertIsNotNone(result)
            np.testing.assert_allclose(result['position_m'],camera[:3,3],atol=1e-5)

if __name__ == '__main__':
    unittest.main()
