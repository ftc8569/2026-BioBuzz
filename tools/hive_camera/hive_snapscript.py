"""Standalone BIOBUZZ SnapScript. NumPy/OpenCV only; protocol in SNAPSCRIPT.md."""
import math
import time
import cv2
import numpy as np

# Default calibration read from this camera's /hwreport, 1280x960. Replace for another lens/calibration.
CALIBRATION_SIZE = (1280, 960)
CAMERA_MATRIX = np.array([[1221.445,0,637.226],[0,1223.398,502.549],[0,0,1.]])
DISTORTION = np.array([.17716814022120847,-.4573406421907695,
                       .00036002841308005,.002752733239126054,.17825941966394934])
TAG_SIZE_M = .08255
MAX_REPROJECTION_PX = 3.0
DETECTOR_SCALE = .5  # Detect at half resolution; solve PnP using full-resolution coordinates.
ORIENTATION_MAX_AGE_MS = 25.
MAX_CLOCK_UNCERTAINTY_MS = 50.
DEFAULT_CAPTURE_LATENCY_MS = 37.62

def rx(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[1.,0,0],[0,c,-s],[0,s,c]])

def ry(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,0,s],[0,1.,0],[-s,0,c]])

def rz(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1.]])

LEVEL_CAMERA = np.array([
    [0.,  0., 1.],
    [-1., 0., 0.],
    [0., -1., 0.]
])

def camera_mount(tilt_from_vertical_deg, roll_deg):
    return (ry(-math.radians(90.0 - tilt_from_vertical_deg))
            @ LEVEL_CAMERA
            @ rz(math.radians(roll_deg)))

CAMERA_TILT_FROM_VERTICAL_DEG = 40.0
CAMERA_ROLL_DEG = 0.0
UP_CAMERA = camera_mount(CAMERA_TILT_FROM_VERTICAL_DEG, CAMERA_ROLL_DEG)
ROBOT_CAMERA = UP_CAMERA.copy()
# Assumes the lens tilts toward robot +X; verify the mounting before gyro use.
CAMERA_TO_ROBOT = UP_CAMERA.copy()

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
            tip = rx(angle)
            return transform(PIVOT + tip @ (center-PIVOT),
                             tip @ CAD_TO_FIELD @ r @ np.diag([-1,1,-1]))
    raise ValueError('Unknown tag ID')

# Precompute fixed geometry once when the script loads.
NOMINAL = {i:tag_pose(i,0.) for i in range(30,46)}

class ClockAlignment:
    """NTP-style offset: robot monotonic ms = camera monotonic ms + offset."""
    def __init__(self):
        self.offset_ms = None
        self.uncertainty_ms = float('inf')
        self.updated_ms = None

    def observe(self,t0,t1,t2,t3):
        if not all(math.isfinite(v) for v in [t0,t1,t2,t3]):return False
        if t3<t0 or t2<t1:return False
        rtt=(t3-t0)-(t2-t1)
        quantization=sum(.5*float(np.spacing(np.float32(v))) for v in [t0,t1,t2])
        if rtt < -2*quantization or rtt>1000:return False
        uncertainty=max(0.,rtt)/2+quantization
        # Periodic fresh samples allow clock drift tracking; do not retain an ancient minimum.
        if self.updated_ms is None or t3-self.updated_ms>5000 or uncertainty<=self.uncertainty_ms:
            self.offset_ms=((t0-t1)+(t3-t2))/2
            self.uncertainty_ms=uncertainty
            self.updated_ms=t3
            return True
        return False

    def to_robot(self,camera_ms,now_robot_ms):
        if self.updated_ms is None or not 0<=now_robot_ms-self.updated_ms<=10000:return None
        return camera_ms+self.offset_ms


_gyro_history=[]

def input_orientation(values,entry_ms):
    """Return (field-from-camera rotation, age) or None. Never interpret raw Hub axes implicitly."""
    if len(values)<13 or values[0]!=1 or values[8]!=1 or values[11]!=1:return None
    if not all(math.isfinite(float(v)) for v in values[:13]):return None
    if not 0<=values[10]<=MAX_CLOCK_UNCERTAINTY_MS or not 0<=values[12]<=250:return None
    estimated_capture_robot_ms=entry_ms-values[12]+values[9]
    yaw,pitch,roll=np.radians(values[4:7])
    rotation=rz(yaw)@ry(pitch)@rx(roll)@CAMERA_TO_ROBOT
    sample_ms=values[7]
    if _gyro_history and sample_ms<_gyro_history[-1][0]:_gyro_history.clear()
    if not _gyro_history or sample_ms>_gyro_history[-1][0]:
        _gyro_history.append((sample_ms,rotation))
        del _gyro_history[:-64]
    for (t0,r0),(t1,r1) in zip(_gyro_history,_gyro_history[1:]):
        if t0<=estimated_capture_robot_ms<=t1 and t1-t0<=100:
            fraction=(estimated_capture_robot_ms-t0)/(t1-t0)
            delta=cv2.Rodrigues(r0.T@r1)[0]
            return r0@cv2.Rodrigues(delta*fraction)[0],0.
    nearest=min(_gyro_history,key=lambda x:abs(estimated_capture_robot_ms-x[0]))
    age=estimated_capture_robot_ms-nearest[0]
    if not -5<=age<=ORIENTATION_MAX_AGE_MS:return None
    return nearest[1],age


def solve(observations,orientation=None):
    if not observations:return None
    colors=sorted(set('red' if i<38 else 'blue' for i,_ in observations))
    p=np.array([t[:3,3] for _,t in observations])
    r=np.array([t[:3,:3] for _,t in observations])
    nominal=np.array([NOMINAL[i] for i,_ in observations])
    relative_centers=nominal[:,:3,3]-PIVOT
    nominal_rotations=nominal[:,:3,:3].copy()
    indices=np.array([colors.index('red' if i<38 else 'blue') for i,_ in observations])
    vertical=(UP_CAMERA if orientation is None else orientation)[2]@r
    angles=[]
    for c in colors:
        ix=np.where(indices==colors.index(c))[0]
        sine=np.mean([vertical[j]@nominal[j,1,:3] for j in ix])
        cosine=np.mean([vertical[j]@nominal[j,2,:3] for j in ix])
        angles.append(np.clip(math.atan2(sine,cosine),-.2 if c=='red' else -1.3,1.3 if c=='red' else .2))
    def models(q):
        rot=np.array([rx(angle) for angle in q])[indices]
        return np.einsum('nij,nj->ni',rot,relative_centers)+PIVOT,rot@nominal_rotations
    mp,mr=models(angles)
    rotations=mr@np.swapaxes(r,1,2)@UP_CAMERA.T
    yaw=math.atan2(np.mean(rotations[:,1,0]),np.mean(rotations[:,0,0]))
    cam=rz(yaw)@UP_CAMERA if orientation is None else orientation
    base=4 if orientation is None else 3
    x=np.r_[np.mean(mp-p@cam.T,axis=0),[yaw] if orientation is None else [],angles]
    def residual(v):
        rot=rz(v[3])@UP_CAMERA if orientation is None else orientation
        model_p,model_r=models(v[base:])
        predicted_r=rot@r
        dr=np.array([cv2.Rodrigues(a.T@b)[0].ravel() for a,b in zip(predicted_r,model_r)])
        return np.c_[p@rot.T+v[:3]-model_p,.5*dr].ravel()
    # Position adds directly to each XYZ residual and leaves rotation residuals
    # unchanged. Fill its exact derivatives once and difference only rotations.
    jac=np.zeros((6*len(observations),len(x)))
    jac.reshape(len(observations),6,len(x))[:,:3,:3]=np.eye(3)
    identity=np.eye(len(x))
    def cost(e):
        magnitude=np.abs(e)
        return np.sum(np.where(magnitude<=.05,e*e,.1*magnitude-.0025))
    damping=1e-4
    for _ in range(12):
        residual0=residual(x)
        for j in range(3,len(x)):
            shifted=x.copy();shifted[j]+=1e-5
            jac[:,j]=(residual(shifted)-residual0)/1e-5
        # Huber-like scalar weights keep pose noise from dominating the refinement.
        weights=np.minimum(1.,.05/np.maximum(np.abs(residual0),1e-12))
        try:step=np.linalg.solve(jac.T@(weights[:,None]*jac)+damping*identity,-jac.T@(weights*residual0))
        except np.linalg.LinAlgError:return None
        candidate=x+step
        for j,c in enumerate(colors):candidate[base+j]=np.clip(candidate[base+j],-.2 if c=='red' else -1.3,1.3 if c=='red' else .2)
        # Same robust objective as the weights, rather than accepting on plain squared error.
        if cost(residual(candidate))<=cost(residual0):
            x=candidate;damping=max(1e-8,damping/3)
            if np.max(np.abs(step))<1e-6:break
        else:damping=min(1e6,damping*10)
    error=float(np.sqrt(np.mean(residual(x)**2)))
    if not math.isfinite(error) or error>.10 or np.linalg.matrix_rank(jac)<len(x):return None
    rot=rz(x[3])@UP_CAMERA if orientation is None else orientation
    return dict(position=x[:3],rotation=rot,yaw=math.atan2(rot[1,0],rot[0,0]),
                angles=dict(zip(colors,x[base:])),error=error)


def pose_from_corners(corners,image_shape):
    """Bundled detector order: left-bottom, right-bottom, right-top, left-top.
    Target axes match native t6t_cs: +X right, +Y down, +Z into the printed tag.
    """
    height,width=image_shape[:2]
    k=CAMERA_MATRIX.copy();k[0]*=width/CALIBRATION_SIZE[0];k[1]*=height/CALIBRATION_SIZE[1]
    h=TAG_SIZE_M/2
    points=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],np.float64)
    corners=np.asarray(corners,np.float64).reshape(4,2)
    ok,rv,tv=cv2.solvePnP(points,corners,k,DISTORTION,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or tv[2,0]<=.05:return None
    projected=cv2.projectPoints(points,rv,tv,k,DISTORTION)[0].reshape(4,2)
    if np.sqrt(np.mean((projected-corners)**2))>MAX_REPROJECTION_PX:return None
    return transform(tv.ravel(),cv2.Rodrigues(rv)[0])

_detector=None
_frame=0
_last_sync=None
_sync_received_ms=0.

def runPipeline(image,llrobot):
    global _detector,_frame,_last_sync,_sync_received_ms
    entry_ms=time.monotonic()*1000
    _frame+=1
    values=list(llrobot) if llrobot is not None else []
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY) if image.ndim==3 else image
    image=cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR)  # Monochrome stream, including annotations.
    contour=np.array([[]])
    # Repeat typed sync replies until Hub acknowledges with mode 0; a polled client cannot miss them.
    if len(values)>=4 and values[0]==1 and values[1]==1 and all(math.isfinite(float(v)) for v in values[:4]):
        token=(values[2],values[3])
        if token!=_last_sync:
            _last_sync=token
            _sync_received_ms=entry_ms
        if entry_ms-_sync_received_ms<=250.:
            return contour,image,[-1.,values[2],values[3],_sync_received_ms,time.monotonic()*1000,float(_frame),entry_ms,1.]
        # A stopped client must not hold localization in sync mode forever.
    if _detector is None:
        from apriltag import apriltag
        _detector=apriltag('tag36h11')
    observations=[]
    detection_image=cv2.resize(gray,None,fx=DETECTOR_SCALE,fy=DETECTOR_SCALE,interpolation=cv2.INTER_AREA)
    detections = list(_detector.detect(detection_image))
    # Retry only if no HIVE tag decoded. Meter the median to ignore isolated
    # lights. Apply gain only to the detector input, never the displayed frame.
    if not any(int(tag['id']) in NOMINAL for tag in detections):
        level = float(np.median(detection_image[::8,::8]))
        gain = min(8.0, 175.0 / max(1.0, level))
        if gain > 1.0:
            boosted = cv2.convertScaleAbs(detection_image, alpha=gain)
            detections = _detector.detect(boosted)
    for d in detections:
        tag_id=int(d['id'])
        if tag_id not in NOMINAL:continue
        corners=np.asarray(d['lb-rb-rt-lt'])/DETECTOR_SCALE
        pose=pose_from_corners(corners,image.shape)
        if pose is None:continue
        observations.append((tag_id,pose))
        contour=corners.astype(np.int32).reshape(-1,1,2)
        cv2.polylines(image,[contour],True,(255,255,255),1)
        cv2.putText(image,str(tag_id),tuple(contour[0,0]),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
    requested=len(values)>8 and values[0]==1 and values[8]==1
    if not requested:_gyro_history.clear()
    gyro=input_orientation(values,entry_ms) if requested else None
    result=solve(observations,gyro[0] if gyro else None) if not requested or gyro else None
    output=[0.,0.,0.,0.,0.,0.,0.,entry_ms]
    if result is not None:
        flags=1|(2 if 'red' in result['angles'] else 0)|(4 if 'blue' in result['angles'] else 0)|(8 if gyro else 0)
        # Slot 4 is optical/image yaw: zero aligns optical +X with field +X.
        output=[float(flags),*result['position'].tolist(),math.degrees(result['yaw']),
                math.degrees(result['angles'].get('red',0.)),math.degrees(result['angles'].get('blue',0.)),entry_ms]
    label=('TRACKING' if result else 'STALE GYRO' if requested and not gyro else 'NO POSE')
    cv2.putText(image,label,(10,22),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255) if result else (255,255,255),2)
    return contour,image,output
