#!/usr/bin/env python3
"""Experimental camera-only BIOBUZZ localization. Reads Limelight; never writes it."""
import argparse
import json
import math
import time
import http.client
import sys
import shutil
import websocket
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

INCH = 0.0254
PIVOT = np.array([0., 0., 43.95 * INCH])
CAD_TO_FIELD = np.array([[1,0,0],[0,0,-1],[0,1,0]])
S = math.sqrt(3) / 2
# Nominal sticker transforms copied from the repository's HiveFieldModel.
CLUSTERS = [
    (30, [-.53954,.8737950292,-.3444707674], [[1,0,0],[0,.5,-S],[0,S,.5]]),
    (34, [-.10774,1.29338,.38227], [[-1,0,0],[0,-.5,-S],[0,-S,.5]]),
    (38, [.5399623190,.8737950292,.3444707674], [[-1,0,0],[0,.5,-S],[0,-S,-.5]]),
    (42, [.10816,1.29338,-.38227], [[1,0,0],[0,-.5,-S],[0,S,-.5]])]

def transform(position, rotation):
    t = np.eye(4)
    t[:3,:3], t[:3,3] = rotation, position
    return t

def tag_pose(tag_id, angle):
    # STEP origin is the sticker corner, not the tag-cluster center.
    # Cluster center: (8.5, 2.75) inches; tag X offsets: +6.5,+2.75,-2.75,-6.5.
    for start, origin, rotation in CLUSTERS:
        if start <= tag_id < start + 4:
            r = np.array(rotation)
            center = CAD_TO_FIELD @ (np.array(origin) + r @ np.array([
                [15.,11.25,5.75,2.][tag_id-start]*INCH,2.75*INCH,0]))
            tip = Rotation.from_rotvec([angle,0,0]).as_matrix()
            return transform(PIVOT + tip @ (center-PIVOT),
                             tip @ CAD_TO_FIELD @ r @ np.diag([-1,1,-1]))
    raise ValueError('Unknown tag ID')

def camera_rotation(yaw, pitch=90., roll=0.):
    """Optical +Z forward, +X image right, +Y image down. Pitch is elevation."""
    level = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
    return (Rotation.from_rotvec([0,0,yaw]).as_matrix()
            @ Rotation.from_rotvec([0,-math.radians(pitch),0]).as_matrix()
            @ level @ Rotation.from_rotvec([0,0,math.radians(roll)]).as_matrix())

def decode(packet):
    packet = packet.get('Results', packet)
    observations = []
    if not packet.get('v', 1):
        return observations
    for target in packet.get('Fiducial', []):
        tag_id = target.get('fID')
        pose = target.get('t6c_ts', target.get('c6c_ts', []))
        if tag_id not in range(30,46) or not isinstance(pose, list) or len(pose) != 6:
            continue
        values = np.asarray(pose, dtype=float)
        if not np.isfinite(values).all() or np.linalg.norm(values[:3]) < .05:
            continue
        # Limelight JSON: x,y,z,roll,pitch,yaw, meters/degrees.
        tag_to_camera = transform(values[:3], Rotation.from_euler('xyz', values[3:], degrees=True).as_matrix())
        observations.append((int(tag_id), np.linalg.inv(tag_to_camera)))
    return observations

def solve(observations, pitch=90., roll=0., free=False, known_red=None, known_blue=None):
    if not observations:
        return None
    colors = sorted(set('red' if i < 38 else 'blue' for i,_ in observations))
    known = {k:v for k,v in [('red',known_red),('blue',known_blue)] if v is not None}
    if free and not any(k in known for k in colors):
        raise ValueError('Free orientation needs a known angle for a VISIBLE hive')
    unknown = [k for k in colors if k not in known]
    base = 6 if free else 4
    def unpack(x):
        r = Rotation.from_rotvec(x[3:6]).as_matrix() if free else camera_rotation(x[3],pitch,roll)
        angles = dict(known)
        angles.update(zip(unknown,x[base:]))
        return transform(x[:3],r), angles
    measured_p = np.array([t[:3,3] for _,t in observations])
    measured_r = np.array([t[:3,:3] for _,t in observations])
    nominal = np.array([tag_pose(i,0.) for i,_ in observations])
    color_index = np.array([colors.index('red' if i < 38 else 'blue') for i,_ in observations])
    def models(angles):
        q = np.array([angles[c] for c in colors])[color_index]
        c, sn = np.cos(q), np.sin(q)
        rx = np.zeros((len(q),3,3))
        rx[:,0,0], rx[:,1,1], rx[:,2,2] = 1,c,c
        rx[:,1,2], rx[:,2,1] = -sn,sn
        return (np.einsum('nij,nj->ni',rx,nominal[:,:3,3]-PIVOT)+PIVOT,
                rx @ nominal[:,:3,:3])
    def residual(x):
        camera, angles = unpack(x)
        model_p, model_r = models(angles)
        predicted_p = measured_p @ camera[:3,:3].T + camera[:3,3]
        predicted_r = camera[:3,:3] @ measured_r
        dr = Rotation.from_matrix(np.swapaxes(predicted_r,1,2) @ model_r).as_rotvec()
        return np.c_[predicted_p-model_p, .5*dr].ravel()
    # Camera's field-Z row is independent of yaw for configured pitch/roll.
    # Rx(q) rotates nominal tag rows 1/2; their dot products give sin(q)/cos(q).
    angles = dict(known)
    if not free:
        observed_z = camera_rotation(0,pitch,roll)[2] @ measured_r
        for color in unknown:
            indices = [j for j,(i,_) in enumerate(observations) if ('red' if i<38 else 'blue') == color]
            sine = np.mean([observed_z[j] @ nominal[j,1,:3] for j in indices])
            cosine = np.mean([observed_z[j] @ nominal[j,2,:3] for j in indices])
            angles[color] = float(np.clip(math.atan2(sine,cosine),
                                         -.2 if color=='red' else -1.3,
                                         1.3 if color=='red' else .2))
    else:
        # A visible anchor determines full camera rotation directly.
        anchor = next(j for j,(i,_) in enumerate(observations) if ('red' if i<38 else 'blue') in known)
        i,t = observations[anchor]
        anchored_camera = tag_pose(i,known['red' if i<38 else 'blue']) @ np.linalg.inv(t)
        observed_z = anchored_camera[2,:3] @ measured_r
        for color in unknown:
            indices = [j for j,(i,_) in enumerate(observations) if ('red' if i<38 else 'blue') == color]
            angles[color] = float(np.clip(math.atan2(
                np.mean([observed_z[j] @ nominal[j,1,:3] for j in indices]),
                np.mean([observed_z[j] @ nominal[j,2,:3] for j in indices])),
                -.2 if color=='red' else -1.3,1.3 if color=='red' else .2))
    model_p, model_r = models(angles)
    candidate_r = model_r @ np.swapaxes(measured_r,1,2)
    if free:
        r = anchored_camera[:3,:3]
        orientation = Rotation.from_matrix(r).as_rotvec()
    else:
        base_r = camera_rotation(0,pitch,roll)
        yaw_rotations = candidate_r @ base_r.T
        yaw = math.atan2(np.mean(yaw_rotations[:,1,0]),np.mean(yaw_rotations[:,0,0]))
        orientation = [yaw]
        r = camera_rotation(yaw,pitch,roll)
    position = np.mean(model_p-measured_p @ r.T,axis=0)
    x = np.r_[position,orientation,[angles[c] for c in unknown]]
    lower = [-np.inf]*base + [-.2 if c == 'red' else -1.3 for c in unknown]
    upper = [np.inf]*base + [1.3 if c == 'red' else .2 for c in unknown]
    fit = least_squares(residual,x,bounds=(lower,upper),loss='soft_l1',f_scale=.05,max_nfev=40)
    error = float(np.sqrt(np.mean(residual(fit.x)**2)))
    if not fit.success or error > .10 or np.linalg.matrix_rank(fit.jac) < len(fit.x):
        return None
    camera, angles = unpack(fit.x)
    tips = {}
    for color in colors:
        # Compare mean heights of audience versus opposite sticker centers.
        audience, opposite = (34,30) if color == 'red' else (38,42)
        height = lambda start: np.mean([tag_pose(i,angles[color])[2,3] for i in range(start,start+4)])
        difference = height(audience)-height(opposite)
        tips[color] = ('transition/uncertain' if abs(difference) < .03 else
                       'audience side down' if difference < 0 else 'opposite side down')
    return dict(position_m=camera[:3,3].tolist(), rotation_camera_to_field=camera[:3,:3].tolist(),
                hive_delta_deg={k:math.degrees(angles[k]) for k in colors}, tip=tips,
                tag_ids=[i for i,_ in observations], fit_error=error,
                orientation_constraint='known hive angle' if free else 'configured pitch/roll')

class TerminalDisplay:
    """Refresh a compact dashboard while leaving redirected output as JSONL."""
    def __init__(self, pretty):
        self.pretty = pretty
        self.rows = 0

    def show(self, result, hz=0.):
        if not self.pretty:
            print(json.dumps(result,allow_nan=False),flush=True)
            return
        position = result.get('position_m')
        lines = [
            'BIOBUZZ | CAMERA LOCALIZATION',
            f"Status  {'TRACKING' if position is not None else result.get('status','unavailable').upper()}",
            f"Rate    {hz:5.1f} FPS    Solve {result.get('solve_ms',0.):5.1f} ms",
            '',
            'CAMERA POSITION       meters       inches',
        ]
        for index, label in enumerate(['X (toward blue)','Y (away audience)','Z (height)']):
            lines.append(f'  {label:<18} {position[index]:+8.3f}    {position[index]/INCH:+8.2f}'
                         if position is not None else f'  {label:<18}       --          --')
        r = result.get('rotation_camera_to_field')
        lines += ['', 'OPTICAL AXIS IN FIELD  ' +
                  ('  '.join(f'{r[i][2]:+.3f}' for i in range(3)) if r else '--'),
                  'IMAGE UP IN FIELD      ' +
                  ('  '.join(f'{-r[i][1]:+.3f}' for i in range(3)) if r else '--'), '', 'HIVES']
        for color in ['red','blue']:
            angle = result.get('hive_delta_deg',{}).get(color)
            state = result.get('tip',{}).get(color,'not visible')
            lines.append(f"  {color.upper():<5} {state:<25} " +
                         (f'{angle:+6.1f} deg from CAD' if angle is not None else '--'))
        ids = result.get('tag_ids',result.get('detected_ids',[]))
        lines += ['', 'Tags    ' + (', '.join(map(str,ids)) or '--'),
                  'Fit     ' + (f"{result['fit_error']:.4f} (weighted residual)" if 'fit_error' in result else '--'),
                  'Note    ' + result.get('warning',result.get('reason','--')),
                  'Ctrl+C to stop']
        width = max(1,shutil.get_terminal_size((100,24)).columns-1)
        # Keep every row on one terminal line; strip control characters from camera errors.
        lines = [''.join(c if c.isprintable() else ' ' for c in line)[:width] for line in lines]
        prefix = f'\x1b[{self.rows}A' if self.rows else '\x1b[?25l'
        sys.stdout.write(prefix + ''.join('\r\x1b[2K'+line+'\n' for line in lines))
        sys.stdout.flush()
        self.rows = len(lines)

    def close(self):
        if self.pretty and self.rows:
            sys.stdout.write('\x1b[?25h')
            sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',default='limelight.local')
    parser.add_argument('--transport',choices=['websocket','http'],default='websocket')
    parser.add_argument('--pitch',type=float,default=90.,help='optical elevation degrees; 90 = straight up')
    parser.add_argument('--roll',type=float,default=0.,help='optical roll degrees')
    parser.add_argument('--free-orientation',action='store_true')
    parser.add_argument('--known-red-deg',type=float,help='red rotation delta from CAD; NOT absolute cell tilt')
    parser.add_argument('--known-blue-deg',type=float)
    parser.add_argument('--once',action='store_true')
    parser.add_argument('--frames',type=int,help='stop after this many unique frames')
    parser.add_argument('--stats',action='store_true',help='print throughput/timing to stderr on exit')
    output = parser.add_mutually_exclusive_group()
    output.add_argument('--json',action='store_true',help='print JSON lines instead of the live dashboard')
    output.add_argument('--pretty',action='store_true',help='force the updating terminal dashboard')
    parser.add_argument('--record',help='append raw timestamped JSON frames for replay')
    parser.add_argument('--replay',help='read recorded JSONL instead of camera')
    args = parser.parse_args()
    if args.free_orientation and args.known_red_deg is None and args.known_blue_deg is None:
        parser.error('--free-orientation requires a known hive angle')
    display = TerminalDisplay(args.pretty or (sys.stdout.isatty() and not args.json))
    connection = http.client.HTTPConnection(args.host,5807,timeout=2)
    stream = None
    started = time.perf_counter()
    frames = poses = duplicates = 0
    solve_seconds = 0.
    first_frame_at = last_frame_at = None
    previous_stamp, changed_at = None, time.monotonic()
    source = open(args.replay) if args.replay else None
    record = open(args.record,'a') if args.record else None
    try:
        while True:
            try:
                if source:
                    line = source.readline()
                    if not line:
                        break
                    packet = json.loads(line)['packet']
                elif args.transport == 'websocket':
                    if stream is None:
                        stream = websocket.create_connection('ws://' + args.host + ':5806',timeout=2,http_no_proxy=['*'])
                    packet = json.loads(stream.recv())
                else:
                    connection.request('GET','/results')
                    response = connection.getresponse()
                    payload = response.read()
                    if response.status != 200:
                        raise ValueError('Camera HTTP status ' + str(response.status))
                    packet = json.loads(payload)
                body = packet.get('Results',packet)
                stamp = body.get('fidx', body.get('ts_us',body.get('ts')))
                if stamp is None:
                    raise ValueError('Missing frame timestamp; cannot check freshness')
                if not source and stamp == previous_stamp:
                    duplicates += 1
                    if time.monotonic()-changed_at > .25:
                        raise ValueError('Stale frame')
                    if not args.once:
                        continue
                previous_stamp, changed_at = stamp, time.monotonic()
                if record:
                    record.write(json.dumps(dict(received_unix=time.time(),packet=packet))+'\n')
                last_frame_at = time.perf_counter()
                if first_frame_at is None: first_frame_at = last_frame_at
                frames += 1
                observations = decode(packet)
                tick = time.perf_counter()
                result = solve(observations,args.pitch,args.roll,args.free_orientation,
                               None if args.known_red_deg is None else math.radians(args.known_red_deg),
                               None if args.known_blue_deg is None else math.radians(args.known_blue_deg))
                solve_seconds += time.perf_counter()-tick
                poses += result is not None
                if result is None:
                    detected = [t.get('fID') for t in body.get('Fiducial',[])]
                    result = {'status':'no usable pose','detected_ids':detected,
                              'usable_3d_tags':len(observations),
                              'reason':('geometry/tilt constraint rejected' if observations else
                                        'tags detected but no valid 3D poses; enable Full 3D' if detected else
                                        'no detected tags')}
                result['frame_timestamp'] = stamp
                result['solve_ms'] = (time.perf_counter()-tick)*1000
                if result.get('position_m', [0,0,0])[2] < -.02:
                    result['warning'] = 'Estimated below tile surface; verify camera tilt, tag size, calibration and field model'
                hz = ((frames-1)/(last_frame_at-first_frame_at)
                      if frames > 1 and last_frame_at > first_frame_at else 0.)
                display.show(result,hz)
            except (OSError,ValueError,KeyError,TypeError,http.client.HTTPException,websocket.WebSocketException) as exc:
                connection.close()
                if stream is not None:
                    stream.close()
                    stream = None
                display.show({'status':'unavailable','reason':str(exc)})
            if args.once or (args.frames is not None and frames >= args.frames):
                break
    except KeyboardInterrupt:
        pass
    finally:
        display.close()
        if stream is not None: stream.close()
        connection.close()
        if args.stats:
            elapsed = time.perf_counter()-started
            print(json.dumps({'frames':frames,'poses':poses,'elapsed_s':elapsed,
                              'unique_frame_hz':((frames-1)/(last_frame_at-first_frame_at)
                                                 if frames > 1 and last_frame_at > first_frame_at else 0.),
                              'duplicate_polls':duplicates,
                              'mean_solve_ms':1000*solve_seconds/max(1,frames)}),file=sys.stderr)
        if source: source.close()
        if record: record.close()

if __name__ == '__main__':
    main()
