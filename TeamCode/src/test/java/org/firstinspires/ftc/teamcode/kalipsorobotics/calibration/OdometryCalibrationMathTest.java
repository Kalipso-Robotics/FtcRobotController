package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Fit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Move;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Sample;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Step;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters.HeadingSelector;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** OdometryCalibrationMath on made-up moves with a known answer. */
public class OdometryCalibrationMathTest {

    private static final int LOOPS = 100, LOOP_MS = 10;
    private final Random random = new Random(1);
    private long seq;

    /** Sine-shaped speed, so the move starts and ends at rest. */
    private static double done(double loop) {
        double f = Math.max(0, Math.min(1, loop / LOOPS));
        return (1 - Math.cos(Math.PI * f)) / 2;
    }

    /**
     * @param gapDeg    how far the OctoQuad ends up from the pods
     * @param loopNoise noise of the OctoQuad's heading in each loop, deg
     * @param hubLateMs the hub reports the heading of this long ago
     */
    private Move move(Step step, double turnDeg, double forwardMm, double gapDeg, double loopNoise, double hubLateMs) {
        List<Sample> samples = new ArrayList<>();
        double noise = 0;
        for (int i = 0; i <= LOOPS + 10; i++) {
            seq++;
            double turn = Math.toRadians(turnDeg) * done(i), mm = forwardMm * done(i);
            double side = turn * OctoConfig.TRACK_WIDTH_MM / 2;
            RawSensors.PodCounts pods = new RawSensors.PodCounts(seq, seq * LOOP_MS * 1_000_000L, true,
                    (int) Math.round((mm - side) * OctoConfig.COUNTS_PER_MM_X), 0,
                    (int) Math.round((mm + side) * OctoConfig.COUNTS_PER_MM_X2));
            noise += Math.toRadians(loopNoise) * random.nextGaussian();
            double octo = turn + Math.toRadians(gapDeg) * done(i) + noise;
            double yaw = -Math.toRadians(turnDeg) * done(i - hubLateMs / LOOP_MS) * OdometryComparer.HUB_IMU_HEADING_SCALAR;
            samples.add(new Sample(pods, RawSensors.HubImu.of(seq, pods.tNanos, yaw, 0), octo));
        }
        return new Move(step, samples);
    }

    private List<Move> session(double bDeg, double cDeg, double turnErrorDeg, double driveErrorDeg) {
        return session(20, bDeg, cDeg, turnErrorDeg, driveErrorDeg);
    }

    /** count of each move. bDeg: spread of a 180 deg turn's gap; cDeg: of a 1 m straight's. */
    private List<Move> session(int count, double bDeg, double cDeg, double turnErrorDeg, double driveErrorDeg) {
        List<Move> moves = new ArrayList<>();
        moves.add(move(Step.PARKED, 0, 0, 0, 0.001, 0));
        for (int i = 0; i < count; i++) {
            int way = i % 2 == 0 ? 1 : -1;
            for (Step step : new Step[]{Step.SLOW_TURN, Step.FAST_TURN}) {
                moves.add(move(step, 180 * way, 0, turnErrorDeg * way + bDeg * random.nextGaussian(), 0, 20));
            }
            moves.add(move(Step.STRAIGHT, 0, 1000 * way, driveErrorDeg * way + cDeg * random.nextGaussian(), 0, 0));
        }
        return moves;
    }

    @Test
    public void spread_ignoresRareSpikes() {
        double[] v = new double[1000];
        for (int i = 0; i < v.length; i++) v[i] = 2 + 0.1 * random.nextGaussian();
        v[3] = v[500] = 50;
        assertEquals(0.1, OdometryCalibrationMath.spread(v), 0.01);
    }

    @Test
    public void fit_findsABAndC() {
        Fit f = OdometryCalibrationMath.fit(session(400, 1.8, 0.5, 0, 0), false); // many: 20 moves alone are +-40 %
        assertTrue(f.isComplete());
        assertEquals(0.1, Math.toDegrees(f.noise.a), 1e-9); // the floor
        assertEquals(0.01, f.noise.b, 0.0015);
        assertEquals(0.0005, Math.toDegrees(f.noise.c), 0.00008);
        assertFalse(f.turnError.isReal());
        assertFalse(f.driveError.isReal());
    }

    @Test
    public void fit_aIsTheWidestStep_standstillDoesNotCount() {
        List<Move> moves = session(0, 0, 0, 0);
        for (int i = 0; i < 4; i++) moves.add(move(Step.FAST_TURN, 180, 0, 0, 0.4, 0));
        double[] gaps = OdometryCalibrationMath.loopGaps(moves.subList(moves.size() - 4, moves.size()), Step.FAST_TURN, false);
        assertTrue("the 10 still loops are left out", gaps.length <= 4 * LOOPS);
        assertEquals(0.4, Math.toDegrees(OdometryCalibrationMath.spread(gaps)), 0.05);
    }

    @Test
    public void fit_spreadBelowA_givesZero() {
        Fit f = OdometryCalibrationMath.fit(session(0.01, 0.01, 0, 0), false);
        assertEquals(0, f.noise.b, 0);
        assertEquals(0, f.noise.c, 0);
    }

    @Test
    public void fit_tooFewMoves_isNotComplete() {
        assertFalse(OdometryCalibrationMath.fit(session(1, 1, 0, 0).subList(0, 4), false).isComplete());
    }

    @Test
    public void calibrationError_isFoundAndTheFixRemovesIt() {
        Fit f = OdometryCalibrationMath.fit(session(0.05, 0.05, 1.8, 1.0), false);
        assertTrue(f.turnError.isReal());
        assertTrue(f.driveError.isReal());
        // A 180 deg turn on the same counts must come out 1.8 deg larger with the new track width.
        assertEquals(181.8, 180 * OctoConfig.TRACK_WIDTH_MM / f.correctedTrackWidthMm(), 0.05);
        // 1 m forward on the same counts must show 1 deg more clockwise turn: a longer left side.
        double left = 1000 * OctoConfig.COUNTS_PER_MM_X2 / f.correctedCountsPerMmX2();
        assertEquals(1.0, Math.toDegrees((left - 1000) / OctoConfig.TRACK_WIDTH_MM), 0.05);
    }

    @Test
    public void hubDelay_isFound() {
        assertEquals(20, OdometryCalibrationMath.hubDelayMs(session(0, 0, 0, 0)), 2);
    }

    @Test
    public void hubDelay_noHub_isNaN() {
        assertTrue(Double.isNaN(OdometryCalibrationMath.hubDelayMs(new ArrayList<Move>())));
    }

    @Test
    public void fakeSpikes_suddenAreCaught_slow3DegIsMissed() {
        HeadingSelector.Noise n = HeadingSelector.Noise.ofDegrees(0.1, 0.01, 0.0005);
        HeadingSelector.Limits limits = new HeadingSelector.Limits(5, n, n, false);
        List<Sample> drive = move(Step.MIXED, 400, 1500, 0, 0.02, 0).samples;
        assertEquals(0, OdometryCalibrationMath.replay(drive, limits).outOfRange);
        for (double deg : new double[]{3, 6, 12}) {
            OdometryCalibrationMath.SpikeTest t = OdometryCalibrationMath.testSpike(drive, limits, deg, 0);
            assertTrue(t.tried > 20);
            assertEquals(deg + " deg", t.tried, t.caught);
        }
        assertEquals(0, OdometryCalibrationMath.testSpike(drive, limits, 3, 100).caught);
        OdometryCalibrationMath.SpikeTest slow12 = OdometryCalibrationMath.testSpike(drive, limits, 12, 100);
        assertEquals(slow12.tried, slow12.caught);
    }
}
