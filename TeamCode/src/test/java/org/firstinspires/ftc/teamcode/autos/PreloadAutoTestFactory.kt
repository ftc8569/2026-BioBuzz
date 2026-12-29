package org.firstinspires.ftc.teamcode.autos

import java.util.function.LongSupplier

internal object PreloadAutoTestFactory {
    fun redFar(nanoTime: LongSupplier) = RedPreloadParkFar(nanoTime)
    fun redClose(nanoTime: LongSupplier) = RedPreloadParkClose(nanoTime)
    fun blueFar(nanoTime: LongSupplier) = BluePreloadParkFar(nanoTime)
    fun blueClose(nanoTime: LongSupplier) = BluePreloadParkClose(nanoTime)
}
