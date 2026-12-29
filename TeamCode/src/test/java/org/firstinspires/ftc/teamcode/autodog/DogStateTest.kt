package org.firstinspires.ftc.teamcode.autodog

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

/** Regression checks for state shared within one frame and isolated between updates. */
class DogStateTest {
    @Test fun `forecast is an independent copy and matches a later advance`() {
        val r = doubleArrayOf(0.02, -0.003, -0.003, 0.01)
        val tr = BallTrack(1, 0.6, 1.3, r, 0.0, 1.0)
        tr.predict(0.03, 3.0)
        tr.update(0.61, 1.28, r)
        val (forecast, covariance) = tr.predicted(0.1, 3.0)
        assertEquals(0.03, tr.t, 0.0)
        tr.predict(0.1, 3.0)
        assertArrayEquals(forecast, tr.x, 1e-12)
        assertArrayEquals(covariance, tr.p, 1e-12)
        val saved = forecast.copyOf()
        val savedCovariance = covariance.copyOf()
        tr.update(0.67, 1.25, r)
        tr.predict(0.09, 3.0)
        assertEquals(0.1, tr.t, 0.0)
        assertArrayEquals(saved, forecast, 0.0)
        assertArrayEquals(savedCovariance, covariance, 0.0)
    }

    @Test fun `each projection owns the covariance even after heading and camera position change`() {
        val camera = Projector(CameraIntrinsics.GLOBAL_SHUTTER_720P, CameraMount(), 0.03556, 4.0)
        fun project() = checkNotNull(camera.project(613.0, 383.0, 1.5, 0.5, 0.005, 0.01))
        val initial = project()
        val expected = initial.cov.copyOf()
        camera.setPose(0.8, 0.1, 0.7)
        val turned = project()
        assertArrayEquals(expected, initial.cov, 0.0)
        val fresh = Projector(CameraIntrinsics.GLOBAL_SHUTTER_720P, CameraMount(), 0.03556, 4.0)
        fresh.setPose(0.8, 0.1, 0.7)
        assertArrayEquals(fresh.project(613.0, 383.0, 1.5, 0.5, 0.005, 0.01)!!.cov, turned.cov, 0.0)
    }

    @Test fun `one chase session starts a new pickup count without a pending ball from the last run`() {
        val session = ChaseSession(ChaseLimits(ChaseArea.ownHalf(blue = false), maxBalls = 2))
        val ball = MapBall(1, 1, 0.5, 0.65, 0.0, 0.0, 'Y', 0.0)
        session.start(0.0)
        session.step(0.0, 0.5, 0.5, true, listOf(ball))
        session.step(0.1, 0.5, 0.5, false, emptyList())
        session.step(0.2, 0.5, 0.5, true, listOf(ball))
        assertEquals(1, session.pickups.collected)
        session.start(2.0)
        assertEquals(ChaseEnd.RUNNING, session.step(2.0, 0.5, 0.5, false, emptyList()))
        assertEquals(0, session.pickups.collected)
    }

    @Test fun `changing camera range takes effect without retaining the previous projector`() {
        val cfg = TrackerConfig.biobuzz().apply { confirmHits = 1 }
        val tracker = BallTracker(CameraIntrinsics.GLOBAL_SHUTTER_720P, CameraMount(), cfg)
        val pose = TrackerPose(0.8, 0.5, 0.0)
        val d = PixelDetection(650.0, 374.0, 'Y')
        assertNotNull(tracker.tick(0.0, listOf(d), pose).target)
        cfg.maxRange = 0.1
        val rejected = tracker.tick(0.01, listOf(d), pose)
        assertEquals(1, rejected.rejected[Rejection.PROJECTION.ordinal])
        assertNull(tracker.target(0.01, pose, 'B'))
    }
}
