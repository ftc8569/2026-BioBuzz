package org.firstinspires.ftc.teamcode.sim

import org.firstinspires.ftc.teamcode.autos.CenteredAutoShots
import org.junit.ClassRule
import org.junit.BeforeClass
import org.junit.Test
import java.io.File
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicInteger

/**
 * The stress run. It is a test only so that Gradle can start it, and it does nothing unless SIM_STRESS_RUNS is
 * set, which tools/sim/stress.sh does. Settings, all in the environment: SIM_STRESS_RUNS (runs per auto),
 * SIM_STRESS_SEED (default 1228), SIM_STRESS_DATE, SIM_STRESS_THREADS (1 or 2), SIM_STRESS_ONLY (an auto's id),
 * SIM_STRESS_JSON (where the summary goes; default src/test/resources/sim/stress.json).
 */
class SimStressRunner {
    companion object {
        @ClassRule @JvmField val centeredTurret = CenteredAutoShots()
        @BeforeClass @JvmStatic fun loadOpenCv() = nu.pattern.OpenCV.loadLocally()
    }

    private class Job(val auto: StressAuto, val slot: Int, val work: () -> StressResult)

    @Test fun stress() {
        val runs = System.getenv("SIM_STRESS_RUNS")?.toIntOrNull() ?: return
        val master = System.getenv("SIM_STRESS_SEED")?.toLongOrNull() ?: 1228L
        val date = System.getenv("SIM_STRESS_DATE") ?: "unknown"
        val threads = (System.getenv("SIM_STRESS_THREADS")?.toIntOrNull() ?: 1).coerceIn(1, 2)
        val only = System.getenv("SIM_STRESS_ONLY")
        val json = File(System.getenv("SIM_STRESS_JSON") ?: "src/test/resources/sim/stress.json")
        val autos = StressAutos.red.filter { only == null || it.id == only }
        val started = System.nanoTime()
        val n = StressTable.unknowns.size

        val random = autos.associateWith { arrayOfNulls<StressResult>(runs) }
        val oat = autos.associateWith { Array(n) { arrayOfNulls<StressResult>(2) } }
        val nominal = autos.associateWith { arrayOfNulls<StressResult>(1) }
        val twins = autos.mapNotNull { a -> StressAutos.blueTwins[a.id]?.let { a to it } }
        val twinRed = twins.associate { it.first to arrayOfNulls<StressResult>(BLUE_RUNS) }
        val twinBlue = twins.associate { it.first to arrayOfNulls<StressResult>(BLUE_RUNS) }

        val jobs = ArrayList<Job>()
        for (a in autos) {
            for (i in 0 until runs) jobs += Job(a, i) { StressRun.random(a, master, i).also { random.getValue(a)[i] = it } }
            jobs += Job(a, -1) { StressRun.oneAtATime(a, master, -1, false).also { nominal.getValue(a)[0] = it } }
            for (k in 0 until n) for (side in 0..1) jobs += Job(a, -1) { StressRun.oneAtATime(a, master, k, side == 1).also { oat.getValue(a)[k][side] = it } }
        }
        for ((red, blue) in twins) for (i in 0 until BLUE_RUNS) {
            jobs += Job(red, -1) { StressRun.random(red, master, i).also { twinRed.getValue(red)[i] = it } }
            jobs += Job(blue, -1) { StressRun.random(blue, master, i).also { twinBlue.getValue(red)[i] = it } }
        }

        val progress = File("build/sim/stress-progress.txt").also { it.absoluteFile.parentFile.mkdirs() }
        val done = AtomicInteger()
        val pool = Executors.newFixedThreadPool(threads)
        try {
            pool.invokeAll(jobs.map { job ->
                Callable {
                    job.work()
                    val finished = done.incrementAndGet()
                    // Native image memory is only freed when the Mats are finalized, which a small Java heap does rarely.
                    if (finished % 10 == 0) { System.gc(); System.runFinalization() }
                    if (finished % 25 == 0 || finished == jobs.size) {
                        val s = (System.nanoTime() - started) / 1_000_000_000
                        val rt = Runtime.getRuntime()
                        progress.writeText("$finished of ${jobs.size} runs, $s s, heap ${(rt.totalMemory() - rt.freeMemory()) shr 20} MB, ${Thread.activeCount()} threads\n")
                    }
                }
            }).forEach { it.get() }
        } finally {
            pool.shutdown()
        }

        File("build/sim/stress-runs.csv").bufferedWriter().use { out ->
            out.appendLine(StressCsv.header())
            for (a in autos) {
                random.getValue(a).forEach { out.appendLine(StressCsv.row(it!!)) }
                out.appendLine(StressCsv.row(nominal.getValue(a)[0]!!))
                oat.getValue(a).forEach { pair -> pair.forEach { out.appendLine(StressCsv.row(it!!)) } }
            }
            for ((red, blue) in twins) for (i in 0 until BLUE_RUNS) {
                out.appendLine(StressCsv.row(twinRed.getValue(red)[i]!!)); out.appendLine(StressCsv.row(twinBlue.getValue(red)[i]!!))
            }
        }

        val summaries = autos.map { a ->
            StressReport.auto(a, master, random.getValue(a).map { it!! }, Array(n) { k -> Array(2) { s -> oat.getValue(a)[k][s]!! } }, nominal.getValue(a)[0]!!)
        }
        val blue = twins.map { (red, twin) ->
            val pairs = (0 until BLUE_RUNS).map { twinRed.getValue(red)[it]!! to twinBlue.getValue(red)[it]!! }
            fun same(f: (StressResult) -> Any?) = pairs.count { f(it.first) == f(it.second) }
            linkedMapOf("red" to red.id, "blue" to twin.id, "runs" to BLUE_RUNS, "sameOk" to same { it.ok }, "sameTip" to same { it.tipped },
                "sameParked" to same { it.parked }, "sameFinished" to same { it.finished }, "sameShots" to same { it.shots })
        }
        val seconds = (System.nanoTime() - started) / 1_000_000_000
        json.absoluteFile.parentFile.mkdirs()
        json.writeText(SimTrace.json(StressReport.summary(date, runs, master, summaries, blue, seconds)) + "\n")
        println("Stress: ${jobs.size} runs in $seconds s, summary in ${json.path}")
    }
}

/** How many seeds are compared between each red auto and its blue twin. */
const val BLUE_RUNS = 10
