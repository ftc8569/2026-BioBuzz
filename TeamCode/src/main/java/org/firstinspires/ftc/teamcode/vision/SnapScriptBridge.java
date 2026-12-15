package org.firstinspires.ftc.teamcode.vision;

/** Pure Java protocol/clock helper. No hardware access, OpMode, or robot execution. */
public final class SnapScriptBridge {
    private double offset = Double.NaN, halfRtt = Double.POSITIVE_INFINITY;
    private double syncedAt = Double.NaN, pendingSequence = Double.NaN, pendingT0;
    private double lastCameraEntry = Double.NaN;
    private long sequence;
    private static final double EXPIRY_MS = 10000;
    private static final long CLOCK_ORIGIN_NANOS = System.nanoTime();
    /** App-relative monotonic time. Use this clock for every bridge and IMU timestamp. */
    public static double monotonicMillis() { return (System.nanoTime()-CLOCK_ORIGIN_NANOS) / 1e6; }
    private boolean synchronizedAt(double now) {
        return Double.isFinite(offset) && now >= syncedAt && now - syncedAt <= EXPIRY_MS;
    }
    public static double fromNanoTime(long nanos) { return (nanos-CLOCK_ORIGIN_NANOS)/1e6; }
    public boolean awaitingSync() { return Double.isFinite(pendingSequence); }
    /** Call periodically (e.g. once/sec), BEFORE sending updatePythonInputs(). */
    public double[] syncProbe(double nowRobotMs) {
        pendingSequence = ++sequence; pendingT0 = (double)(float)nowRobotMs;
        return new double[]{1,1,pendingSequence,pendingT0,0,0,0,0,0,0,0,0,0};
    }
    /** YPR must already use field +X/+Y/+Z axes, radians converted to degrees by caller.
     * captureLatencyMs is the most recently measured LLResult.getCaptureLatency().
     * Camera mounting rotation is configured in the SnapScript CAMERA_TO_ROBOT. */
    public double[] orientationInput(double yawDeg, double pitchDeg, double rollDeg,
                                     double imuSampleRobotMs, double nowRobotMs,
                                     double captureLatencyMs, boolean useGyro) {
        return new double[]{1,0,sequence,nowRobotMs,yawDeg,pitchDeg,rollDeg,imuSampleRobotMs,
            useGyro ? 1 : 0, Double.isFinite(offset) ? offset : 0,
            synchronizedAt(nowRobotMs) ? uncertaintyMs(nowRobotMs) : 0,
            synchronizedAt(nowRobotMs) ? 1 : 0,captureLatencyMs};
    }
    /** Process a new output immediately on first receipt. Returns false for invalid/repeated packets. */
    public boolean accept(double[] out, double receiveRobotMs) {
        if (out == null || out.length < 8 || !Double.isFinite(receiveRobotMs)) return false;
        for (double v : out) if (!Double.isFinite(v)) return false;
        if (out[0] == -1) {
            if (out[7] != 1 || out[1] != pendingSequence || out[2] != pendingT0) return false;
            double t0=out[2], t1=out[3], t2=out[4], t3=receiveRobotMs;
            double rtt=(t3-t0)-(t2-t1);
            double quantization = .5*Math.ulp((float)t1)+.5*Math.ulp((float)t2)+.5*Math.ulp((float)t0);
            if (t2<t1 || t3<t0 || rtt < -2*quantization || rtt>1000) return false;
            rtt=Math.max(0,rtt);
            pendingSequence=Double.NaN; // one response per request; stale polls cannot re-sync
            if (Double.isFinite(lastCameraEntry) && t1<lastCameraEntry) resetClock();
            if (!synchronizedAt(t3) || t3-syncedAt>5000 || rtt/2+quantization<=halfRtt) {
                offset=((t0-t1)+(t3-t2))/2; halfRtt=rtt/2+quantization; syncedAt=t3;
            }
            lastCameraEntry=t1;
            return true;
        }
        if (out[0]<0 || out[0]>15 || out[0]!=(int)out[0]) return false;
        if (Double.isFinite(lastCameraEntry) && out[7]<lastCameraEntry) resetClock();
        if (out[7]==lastCameraEntry) return false;
        lastCameraEntry=out[7];
        return true;
    }
    private void resetClock() { offset=Double.NaN; halfRtt=Double.POSITIVE_INFINITY; syncedAt=Double.NaN; }
    /** Conservative 50 ppm drift allowance in addition to transport asymmetry uncertainty. */
    public double uncertaintyMs(double nowRobotMs) {
        return synchronizedAt(nowRobotMs) ? halfRtt + Math.abs(nowRobotMs-syncedAt)*50e-6 : Double.POSITIVE_INFINITY;
    }
    /** Estimated exposure time in bridge app-relative monotonic domain. Empty until synchronized.
     * dispatchAllowanceMs is an explicitly chosen, experimentally unverified margin;
     * uncertainty is NOT a guaranteed sensor timestamp accuracy bound. */
    public double[] captureTime(double[] poseOut, double captureLatencyMs,
                                double nowRobotMs, double dispatchAllowanceMs) {
        if (poseOut==null || poseOut.length<8 || poseOut[0]<0 || !synchronizedAt(nowRobotMs)
            || !Double.isFinite(captureLatencyMs) || captureLatencyMs<0 || captureLatencyMs>250
            || !Double.isFinite(dispatchAllowanceMs) || dispatchAllowanceMs<0) return new double[0];
        for (double v:poseOut) if (!Double.isFinite(v)) return new double[0];
        return new double[]{poseOut[7] - captureLatencyMs + offset,
                            uncertaintyMs(nowRobotMs) + dispatchAllowanceMs};
    }
}
