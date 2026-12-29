package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import dev.frozenmilk.sinister.loading.Pinned

/** Panels > Configurables > ShooterLqrTuning. Initial model is ESTIMATED, not characterized. */
@Configurable
@Pinned
class ShooterLqrTuning {
    @Pinned
    companion object {
        // Seed steady-speed voltage from the previous 12 V normalized feedforward.
        const val DEFAULT_KV = 0.00240
        // Estimated acceleration coefficient. Replace with the fitted kA when available.
        const val DEFAULT_KA = 0.00015
        const val DEFAULT_RPM_TOLERANCE = 10.0
        const val DEFAULT_VOLTAGE_TOLERANCE = 3.0
        internal const val NOMINAL_PERIOD_SECONDS = 0.020

        @JvmField @Volatile var kV = DEFAULT_KV
        @JvmField @Volatile var kA = DEFAULT_KA
        // These choose LQR cost weights, not the feed-readiness threshold (still 1%).
        @JvmField @Volatile var rpmTolerance = DEFAULT_RPM_TOLERANCE
        @JvmField @Volatile var voltageTolerance = DEFAULT_VOLTAGE_TOLERANCE
    }
}

// Construct the model on the caller’s side of Sloth’s class loader boundary.
internal fun readFlywheelLqrConfig(previous: FlywheelLqrConfig? = null): FlywheelLqrConfig {
    val modelKV = ShooterLqrTuning.kV
    val modelKA = ShooterLqrTuning.kA
    val modelRpmTolerance = ShooterLqrTuning.rpmTolerance
    val modelVoltageTolerance = ShooterLqrTuning.voltageTolerance
    if (previous != null &&
        previous.kV.toBits() == modelKV.toBits() &&
        previous.kA.toBits() == modelKA.toBits() &&
        previous.rpmTolerance.toBits() == modelRpmTolerance.toBits() &&
        previous.voltageTolerance.toBits() == modelVoltageTolerance.toBits()
    ) return previous
    return FlywheelLqrConfig(modelKV, modelKA, modelRpmTolerance, modelVoltageTolerance)
}

internal data class FlywheelLqrConfig(
    val kV: Double, // V / RPM
    val kA: Double, // V / (RPM/s)
    val rpmTolerance: Double,
    val voltageTolerance: Double
) {
    // The model is immutable. Validate once per live edit or frozen diagnostic trial.
    val valid = kV.isFinite() && kV > 0.0 && kA.isFinite() && kA > 0.0 &&
        rpmTolerance.isFinite() && rpmTolerance > 0.0 &&
        voltageTolerance.isFinite() && voltageTolerance > 0.0
    val decayRate = kV / kA
}
