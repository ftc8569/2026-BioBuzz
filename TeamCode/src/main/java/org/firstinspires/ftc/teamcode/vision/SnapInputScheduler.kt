package org.firstinspires.ftc.teamcode.vision

/** Sync input recovery is independent of pose freshness, including frozen/malformed replies. */
internal class SnapInputScheduler(private val clock: SnapScriptBridge) {
    private var probeWaiting=false
    private var acknowledgementPending=false
    private var deadline=0.0
    private var nextProbe=0.0
    val waiting: Boolean get() = probeWaiting || acknowledgementPending

    inline fun update(output: DoubleArray, now: Double, normal: () -> DoubleArray, send: (DoubleArray)->Boolean) {
        if (output.size>=8 && output[0]==-1.0 && clock.accept(output,now)) acknowledgementPending=true
        if (probeWaiting && now>=deadline) acknowledgementPending=true
        if (acknowledgementPending) {
            if (send(normal())) { acknowledgementPending=false; probeWaiting=false }
            return
        }
        if (!probeWaiting && now>=nextProbe) {
            nextProbe=now+1000
            if (send(clock.syncProbe(now))) { probeWaiting=true; deadline=now+350 }
            else acknowledgementPending=true // A failed HTTP response need not mean input was unapplied.
        }
    }
}
