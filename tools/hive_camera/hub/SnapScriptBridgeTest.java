public final class SnapScriptBridgeTest {
    public static void main(String[] args) {
        SnapScriptBridge b=new SnapScriptBridge();
        double[] probe=b.syncProbe(1000);
        double[] reply={-1,probe[2],1000,502,503,1,502,1};
        assert b.accept(reply,1007);
        assert !b.accept(reply,1008); // duplicate cannot change offset
        double[] pose={5,.2,.3,.4,0,0,0,600};
        assert b.accept(pose,1105);
        assert !b.accept(pose,1106);
        double[] stamp=b.captureTime(pose,40,1105,2);
        assert Math.abs(stamp[0]-1061)<1e-9;
        assert stamp[1]>=5;
        assert b.captureTime(pose,40,20000,2).length==0;
        double[] stale=b.orientationInput(0,0,0,1000,20000,40,true);
        assert stale[11]==0;
        // Camera clock reset invalidates the mapping.
        assert b.accept(new double[]{0,0,0,0,0,0,0,10},1107);
        assert b.captureTime(pose,40,1107,2).length==0;
        probe=b.syncProbe(1200);
        assert b.accept(new double[]{-1,probe[2],1200,20,21,1,20,1},1207);
        assert b.accept(new double[]{1,0,0,0,0,0,0,22},1208);
        assert b.captureTime(new double[]{1,0,0,0,0,0,0,22},40,1208,2).length==2;
        SnapScriptBridge padded=new SnapScriptBridge();
        double[] req=padded.syncProbe(1000);
        double[] sdkOutput=java.util.Arrays.copyOf(new double[]{-1,req[2],req[3],502,503,1,502,1},32);
        assert padded.accept(sdkOutput,1007); // SDK 12 pads Python output to 32 elements
        System.out.println("Clock sync, duplicate, expiry, reboot and capture conversion checks passed");
    }
}
