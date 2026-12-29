import unittest
from unittest.mock import patch
from contextlib import redirect_stdout
import io,json,math
import numpy as np
import snapscript_monitor as monitor
from hive_snapscript import ClockAlignment, ROBOT_CAMERA, rz

class MonitorTests(unittest.TestCase):
    def test_valid_pose_uses_robot_mount_for_heading(self):
        packet = {'pID': 8, 'PythonOut': [1, 0.1, 0.2, 0.3, 0, 0, 0, 200]}
        result = monitor.decode_output(packet, ClockAlignment(), 210)
        expected = rz(-math.atan2(ROBOT_CAMERA[1, 0], ROBOT_CAMERA[0, 0])) @ ROBOT_CAMERA
        np.testing.assert_allclose(result['rotation_camera_to_field'], expected, atol=1e-12)

    def test_sync_frames_show_status(self):
        r=monitor.decode_output({'PythonOut':[-1,7,100,200,201,1,200,1]},ClockAlignment(),110)
        self.assertIsNotNone(r)
        self.assertEqual(r['status'],'synchronizing clocks')

    def test_no_pose_with_contour_explains_geometry_rejection(self):
        r=monitor.decode_output({'pID':8,'ta':.3,'PythonOut':[0,0,0,0,0,0,0,200]},ClockAlignment(),110)
        self.assertEqual(r['pipeline_index'],8)
        self.assertIn('geometry',r['reason'])

    def test_normal_exit_clears_pending_sync_and_startup_state(self):
        requests=[]
        class Response:
            status=200
            def read(self):return b''
        class Connection:
            def request(self,method,path,body,headers):requests.append(json.loads(body))
            def getresponse(self):return Response()
            def close(self):pass
        class Stream:
            def recv(self):return json.dumps({'PythonOut':[0,0,0,0,0,0,0,200]})
            def close(self):pass
        with patch.object(monitor.socket,'gethostbyname',return_value='127.0.0.1'), \
             patch.object(monitor.http.client,'HTTPConnection',return_value=Connection()), \
             patch.object(monitor.websocket,'create_connection',return_value=Stream()), \
             patch('sys.argv',['monitor','--frames','1','--json']),redirect_stdout(io.StringIO()):
            monitor.main()
        self.assertEqual(requests[0][1],0)
        self.assertEqual(requests[-1][1],0)

if __name__=='__main__':unittest.main()
