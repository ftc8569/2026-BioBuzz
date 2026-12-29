package org.firstinspires.ftc.teamcode.bench

/** Standalone desktop runner. No JUnit fixture, simulator, logging or Gradle worker in the timed region. */
object Bench {
    @Volatile private var sink = 0.0
    // The Android compile classpath lacks the host JDK's management classes.
    private val bean = Class.forName("java.lang.management.ManagementFactory")
        .getMethod("getThreadMXBean").invoke(null)
    private val allocated = Class.forName("com.sun.management.ThreadMXBean")
        .getMethod("getThreadAllocatedBytes", Long::class.javaPrimitiveType)
    private fun bytes() = allocated.invoke(bean, Thread.currentThread().id) as Long

    @JvmStatic fun main(args: Array<String>) {
        val (name, size, warm, samples) = args
        val n = size.toInt()
        val replay: (Int) -> Double = when (name) {
            "control" -> ::controlBench
            "auto" -> ::autoBench
            "dog" -> ::dogBench
            "hive" -> ::hiveBench
            "mech" -> ::mechBench
            "solver" -> ::solverBench
            else -> error(name)
        }
        val reference = DoubleArray(n) { replay(it + 1) }
        println("trace " + reference.joinToString(" "))
        repeat(warm.toInt()) { sink = replay(n) }
        val times = LongArray(samples.toInt())
        val before = bytes()
        for (i in times.indices) {
            val start = System.nanoTime()
            val value = replay(n)
            times[i] = System.nanoTime() - start
            sink = value
            check(value == reference.last())
        }
        println("bytes " + if (before < 0) -1.0 else (bytes() - before) / (times.size.toDouble() * n))
        println("ns " + times.joinToString(" "))
    }
}
