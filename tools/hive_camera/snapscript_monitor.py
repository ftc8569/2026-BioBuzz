#!/usr/bin/env python3
"""Read on-camera results, perform clock probes, and display; no localization on this host."""
import argparse
import http.client
import json
import time
import sys
import socket
import numpy as np
import websocket
from hive_snapscript import ClockAlignment, ROBOT_CAMERA
from localize import TerminalDisplay
from snap_result import decode_snap_result


def decode_output(packet,clock,now_robot_ms):
    body=packet.get('Results',packet)
    result=decode_snap_result(packet,ROBOT_CAMERA)
    if result['status']!='tracking':
        return result
    result['callback_camera_ms']=float(body['PythonOut'][7])
    capture_ms=clock.to_robot(result['callback_camera_ms']-body.get('cl',0),now_robot_ms)
    if capture_ms is not None:
        result['capture_estimate_robot_ms']=capture_ms
        result['clock_uncertainty_ms']=clock.uncertainty_ms+abs(now_robot_ms-clock.updated_ms)*50e-6
        result['capture_age_estimate_ms']=now_robot_ms-capture_ms
    result['warning']=('Height below tiles; physical calibration needed. ' if result['position_m'][2]<-.02 else '')+(
        'Capture clock synchronized (estimated exposure time)' if capture_ms is not None else 'Clock not synchronized yet')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',default='limelight.local')
    parser.add_argument('--frames',type=int,default=0)
    parser.add_argument('--json',action='store_true')
    args=parser.parse_args()
    address=socket.gethostbyname(args.host)  # Resolve mDNS once, before starting probes.
    origin=time.monotonic();now=lambda:(time.monotonic()-origin)*1000
    clock=ClockAlignment();display=TerminalDisplay(sys.stdout.isatty() and not args.json)
    conn=http.client.HTTPConnection(address,5807,timeout=2)
    stream=None;sequence=0;pending=None;next_probe=0.;count=0;first=None;last_entry=None
    normal_input=[1,0,0,0,0,0,0,0,0,0,0,0,0]
    def send_inputs(values):
        conn.request('POST','/update-pythoninputs',json.dumps(values),{'Content-Type':'application/json'})
        response=conn.getresponse();response.read()
        if response.status!=200:raise RuntimeError('Camera rejected Python input update')
    try:
        send_inputs(normal_input)  # Recover an orphaned probe from a stopped monitor.
        display.show({'status':'connecting','reason':'Opening SnapScript result stream'})
        stream=websocket.create_connection('ws://'+address+':5806',timeout=3,http_no_proxy=['*'])
        while not args.frames or count<args.frames:
            current=now()
            if current>=next_probe:
                sequence+=1;t0=float(np.float32(current));pending=(sequence,t0)
                conn.request('POST','/update-pythoninputs',json.dumps([1,1,sequence,t0,0,0,0,0,0,0,0,0,0]),{'Content-Type':'application/json'})
                response=conn.getresponse();response.read()
                if response.status!=200:raise RuntimeError('Clock probe rejected by camera')
                next_probe=current+1000
            packet=json.loads(stream.recv());received=now();body=packet.get('Results',packet);out=body.get('PythonOut',[])
            if len(out)==8 and out[0]==-1:
                display.show(decode_output(packet,clock,received))
                if pending and (out[1],out[2])==pending:
                    accepted=clock.observe(out[2],out[3],out[4],received)
                    if not accepted and clock.offset_ms is None:
                        print('Clock probe rejected: '+str([out[2],out[3],out[4],received]),file=sys.stderr)
                    pending=None
                    conn.request('POST','/update-pythoninputs',json.dumps([1,0,sequence,0,0,0,0,0,0,0,0,0,0]),{'Content-Type':'application/json'})
                    ack=conn.getresponse();ack.read()
                continue
            if len(out)==8:
                if last_entry is not None and out[7]<last_entry:clock=ClockAlignment()
                if out[7]==last_entry:continue
                last_entry=out[7]
            result=decode_output(packet,clock,received)
            if result is not None:
                count+=1
                if first is None:first=received
                hz=(count-1)*1000/(received-first) if received>first else 0
                display.show(result,hz)
    except KeyboardInterrupt:pass
    finally:
        try:
            send_inputs(normal_input)  # Never leave the camera indefinitely serving sync replies.
        except (OSError,http.client.HTTPException,RuntimeError):
            pass
        display.close()
        if stream:stream.close()
        conn.close()

if __name__=='__main__':main()
