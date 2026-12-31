import unittest
from unittest.mock import patch
import json
from pathlib import Path
import numpy as np
from localize import tag_pose, camera_rotation, decode
import hive_snapscript as snap

class SnapTests(unittest.TestCase):
    def test_active_profile_matches_turret_mount(self):
        np.testing.assert_allclose(snap.UP_CAMERA, camera_rotation(0, 50, 0), atol=1e-12)

    def test_rotating_mount_exports_optical_x_yaw_in_field_axes(self):
        for degrees in (0, 35, -90, 90):
            angle = np.radians(degrees)
            camera = snap.transform([.024101 + .110290*np.cos(angle), .110290*np.sin(angle), .299853],
                                    snap.rz(angle) @ snap.UP_CAMERA)
            observations = [(i, np.linalg.inv(camera) @ tag_pose(i, .7 if i < 38 else -.6))
                            for i in (30, 31, 38, 41)]
            result = snap.solve(observations)
            np.testing.assert_allclose(result['position'], camera[:3, 3], atol=1e-7)
            self.assertAlmostEqual(np.cos(result['yaw'] - angle + np.pi/2), 1., places=8)

    def test_legacy_roll_for_recorded_inverted_fixtures(self):
        np.testing.assert_allclose(snap.camera_mount(40, 180), camera_rotation(0, 50, 180), atol=1e-12)

    def test_upward_solver_matches_synthetic(self):
        camera=np.eye(4);camera[:3,:3]=camera_rotation(.6);camera[:3,3]=[.2,-.3,.4]
        obs=[(i,np.linalg.inv(camera)@tag_pose(i,.7 if i<38 else -.6)) for i in [30,32,38,41]]
        with patch.object(snap,'UP_CAMERA',camera_rotation(0)):
            result=snap.solve(obs)
        np.testing.assert_allclose(result['position'],camera[:3,3],atol=1e-4)
        self.assertAlmostEqual(result['angles']['red'],.7,places=3)

    def test_configured_40_degree_upside_down_mount(self):
        expected_rotation=camera_rotation(.6,50,180)
        camera=np.eye(4);camera[:3,:3]=expected_rotation;camera[:3,3]=[.2,-.3,.4]
        obs=[(i,np.linalg.inv(camera)@tag_pose(i,.7 if i<38 else -.6)) for i in [30,32,38,41]]
        with patch.object(snap, 'UP_CAMERA', snap.camera_mount(40, 180)):
            result=snap.solve(obs)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result['position'],camera[:3,3],atol=1e-4)
        np.testing.assert_allclose(result['rotation'],expected_rotation,atol=1e-4)

    def test_native_fixture(self):
        p=json.loads((Path(__file__).parent/'fixtures/native_tags.json').read_text())
        with patch.object(snap,'UP_CAMERA',camera_rotation(0)):
            result=snap.solve(decode(p))
        self.assertIsNotNone(result)
        self.assertLess(result['error'],.03)

    def test_clock_exchange(self):
        clock=snap.ClockAlignment()
        self.assertTrue(clock.observe(1000,502,503,1007))
        self.assertAlmostEqual(clock.to_robot(600,1007),1101)
        self.assertAlmostEqual(clock.uncertainty_ms,3,places=3)
        self.assertIsNone(clock.to_robot(600,20000))

    def test_stale_orientation_is_rejected(self):
        values=[1,0,1,1000,0,0,0,1000,1,500,2,1]
        self.assertIsNone(snap.input_orientation(values,1000))

    def test_projected_corners_recover_native_target_axes(self):
        import cv2
        rotation=cv2.Rodrigues(np.array([.3,-.1,.6]))[0]
        expected=np.eye(4);expected[:3,:3]=rotation;expected[:3,3]=[.1,-.2,1.2]
        h=snap.TAG_SIZE_M/2
        points=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]])
        corners=cv2.projectPoints(points,cv2.Rodrigues(rotation)[0],expected[:3,3],
                                  snap.CAMERA_MATRIX,snap.DISTORTION)[0]
        actual=snap.pose_from_corners(corners,(960,1280,3))
        np.testing.assert_allclose(actual,expected,atol=1e-5)

    def test_gyro_history_interpolates_at_capture(self):
        snap._gyro_history.clear()
        first=[1,0,1,0,0,0,0,1000,1,500,2,1,40]
        second=[1,0,2,0,20,0,0,1040,1,500,2,1,40]
        snap.input_orientation(first,540)
        r,age=snap.input_orientation(second,560)
        np.testing.assert_allclose(r,snap.rz(np.radians(10))@snap.CAMERA_TO_ROBOT,atol=1e-6)
        self.assertEqual(age,0)

    def test_sync_reply_eight_slots_and_repeated_until_ack(self):
        image=np.zeros((32,32,3),np.uint8)
        inputs=[1,1,900,1000]
        _,_,out=snap.runPipeline(image,inputs)
        self.assertEqual(len(out),8)
        self.assertEqual(out[:3],[-1,900,1000])
        self.assertGreaterEqual(out[4],out[3])
        _,_,again=snap.runPipeline(image,inputs)
        self.assertEqual(again[3],out[3])
        self.assertGreaterEqual(again[4],out[4])

    def test_full_orientation_constraint_recovers_tilted_camera(self):
        camera=np.eye(4);camera[:3,:3]=camera_rotation(.5,65,10);camera[:3,3]=[.1,-.2,.4]
        obs=[(i,np.linalg.inv(camera)@tag_pose(i,.4 if i<38 else -.7)) for i in [30,31,38,39]]
        result=snap.solve(obs,orientation=camera[:3,:3])
        np.testing.assert_allclose(result['position'],camera[:3,3],atol=1e-4)
        self.assertAlmostEqual(result['angles']['blue'],-.7,places=3)

    def test_both_cells_share_hive_centerline(self):
        # Sticker origins are at opposite strip edges; cell center X must coincide.
        for a,b in [(30,34),(38,42)]:
            means=[np.mean([snap.tag_pose(i,0)[:3,3] for i in range(start,start+4)],axis=0) for start in [a,b]]
            self.assertAlmostEqual(means[0][0],means[1][0],delta=1e-5)

    def test_actual_wide_view_camera_frame_recovers_pose(self):
        data=json.loads((Path(__file__).parent/'fixtures/wide_view_python_poses.json').read_text())
        adapter=snap.transform([0,0,0],snap.rz(np.pi))
        obs=[(o['id'],np.array(o['pose'])@adapter) for o in data['observations']]
        with patch.object(snap, 'UP_CAMERA', snap.camera_mount(40, 180)):
            result=snap.solve(obs)
        self.assertIsNotNone(result)
        self.assertLess(result['error'],.10)
        self.assertGreater(result['position'][2],0)

    def test_stream_is_monochrome_and_orphaned_probe_expires(self):
        class Detector:
            def detect(self,image):return []
        image=np.zeros((48,64,3),np.uint8);image[:,:,0]=200
        with patch.object(snap,'_detector',Detector()),patch.object(snap.time,'monotonic',return_value=100.):
            _,_,probe=snap.runPipeline(image,[1,1,321,1234])
        self.assertEqual(probe[0],-1)
        with patch.object(snap,'_detector',Detector()),patch.object(snap.time,'monotonic',return_value=100.3):
            _,output,pose=snap.runPipeline(image,[1,1,321,1234])
        self.assertEqual(pose[0],0)
        np.testing.assert_array_equal(output[:,:,0],output[:,:,1])
        np.testing.assert_array_equal(output[:,:,1],output[:,:,2])

    def test_direct_limelight_bundled_detector_wide_view(self):
        data=json.loads((Path(__file__).parent/'fixtures/bundled_wide_view_poses.json').read_text())
        obs=[(o['id'],np.array(o['pose'])) for o in data['observations']]
        with patch.object(snap.cv2, 'Rodrigues', wraps=snap.cv2.Rodrigues) as rodrigues:
            with patch.object(snap, 'UP_CAMERA', snap.camera_mount(40, 180)):
                result=snap.solve(obs)
        self.assertIsNotNone(result)
        self.assertLess(result['error'],.03)
        self.assertIn('red',result['angles'])
        self.assertIn('blue',result['angles'])
        # Each of at most 12 iterations evaluates the current pose, its three
        # rotation perturbations and a candidate. The final fit adds one pass.
        self.assertLessEqual(rodrigues.call_count, len(obs) * (12 * 5 + 1))

if __name__=='__main__':unittest.main()
