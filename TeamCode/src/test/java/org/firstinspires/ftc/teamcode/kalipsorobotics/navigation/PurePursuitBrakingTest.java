package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.sim.KinematicWorld;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.HashMap;
import java.util.Map;

/**
 * PurePursuitBraking at the desk: the shape of the speed cap, what the wheel powers ask the drivetrain to do, and a
 * closed loop against the sim drivetrain (sim/KinematicWorld, driven standalone as in WorldParityTest) that drives
 * 1500 mm and has to stop on the target.
 *
 * Pattern source: test/KfSweepTest.java (desk test of pure logic) and test/shooter/MotorPowerRPSDataCollectorTest.java
 * (saves and restores the config statics it changes).
 */
public class PurePursuitBrakingTest {

    private static final String[] MOTORS = {"fLeft", "fRight", "bLeft", "bRight"}; // DriveTrain.setPower order
    private static final long LOOP_NANOS = 10_000_000L;
    private static final double LOOP_S = LOOP_NANOS / 1e9;
    private static final double RUN_MM = 1500;
    private static final double RUN_S = 4;
    // The first runs measured 16.2 mm forward and on both strafes (config defaults plus matchConfigToSim).
    private static final double MAX_OVERSHOOT_MM = 20;

    private final Map<Field, Object> savedConfig = new HashMap<>();

    @Before
    public void saveConfig() throws IllegalAccessException {
        for (Field f : PurePursuitConfig.class.getFields()) {
            if (Modifier.isStatic(f.getModifiers()) && !Modifier.isFinal(f.getModifiers())) {
                savedConfig.put(f, f.get(null));
            }
        }
    }

    @After
    public void restoreConfig() throws IllegalAccessException {
        for (Map.Entry<Field, Object> saved : savedConfig.entrySet()) {
            saved.getKey().set(null, saved.getValue());
        }
    }

    @Test
    public void speedCap_isZeroAtAndBehindTheTarget() {
        assertEquals(0, PurePursuitBraking.speedCap(0, 4, 2250), 0);
        assertEquals(0, PurePursuitBraking.speedCap(-20, 4, 2250), 0);
    }

    @Test
    public void speedCap_isKpTimesDistanceCloseIn_andJoinsTheSqrtWithoutAJumpOrAKink() {
        double kP = 4, accel = 2250;
        double joint = accel / (kP * kP);
        double h = 1e-4;
        assertEquals(kP * 50, PurePursuitBraking.speedCap(50, kP, accel), 1e-9);
        assertEquals(PurePursuitBraking.speedCap(joint - h, kP, accel), PurePursuitBraking.speedCap(joint + h, kP, accel), 1e-2);
        double slopeBelow = (PurePursuitBraking.speedCap(joint, kP, accel) - PurePursuitBraking.speedCap(joint - h, kP, accel)) / h;
        double slopeAbove = (PurePursuitBraking.speedCap(joint + h, kP, accel) - PurePursuitBraking.speedCap(joint, kP, accel)) / h;
        assertEquals(kP, slopeBelow, 1e-3);
        assertEquals(kP, slopeAbove, 1e-3);
    }

    @Test
    public void speedCap_risesWithDistance_neverExceedsWhatCanStop_andApproachesSqrt2ad() {
        double kP = 4, accel = 2250;
        double previous = 0;
        for (double d = 1; d <= 5000; d++) {
            double cap = PurePursuitBraking.speedCap(d, kP, accel);
            assertTrue("rises at " + d, cap > previous);
            assertTrue("can stop from " + d, cap <= Math.sqrt(2 * accel * d));
            previous = cap;
        }
        double far = 1e6;
        assertEquals(1, PurePursuitBraking.speedCap(far, kP, accel) / Math.sqrt(2 * accel * far), 1e-3);
    }

    @Test
    public void wheelPowers_robotStillMovingAtTheStop_isDrivenAgainstItsMotion() {
        useKnownGains();
        double[] p = PurePursuitBraking.wheelPowers(1, 0, 0, 0, 800, 300, 0, 0, false);
        assertTrue("forward " + forward(p), forward(p) < 0);
        assertTrue("sideways " + sideways(p), sideways(p) < 0);

        // Facing field +y, field +x motion is toward robot -y, so the brake pushes robot +y.
        double[] facingY = PurePursuitBraking.wheelPowers(1, 0, 0, 0, 800, 0, Math.PI / 2, 0, false);
        assertTrue("sideways " + sideways(facingY), sideways(facingY) > 0);
        assertEquals(0, forward(facingY), 1e-9);
    }

    @Test
    public void wheelPowers_fasterThanTheTarget_asksForLessPowerThanOnTarget() {
        useKnownGains();
        double onTarget = forward(PurePursuitBraking.wheelPowers(1, 0, 1000, 0, 1000, 0, 0, 0, false));
        double tooFast = forward(PurePursuitBraking.wheelPowers(1, 0, 1000, 0, 1500, 0, 0, 0, false));
        assertTrue(tooFast + " vs " + onTarget, tooFast < onTarget);
    }

    @Test
    public void wheelPowers_sidewaysDrift_getsACorrectingStrafe() {
        useKnownGains();
        double[] p = PurePursuitBraking.wheelPowers(1, 0, 1000, 0, 1000, 300, 0, 0, false);
        assertTrue("sideways " + sideways(p), sideways(p) < 0);
        assertEquals(1000 * PurePursuitConfig.K_V, forward(p), 1e-9);
    }

    @Test
    public void wheelPowers_saturated_keepsTheWheelRatios() {
        useKnownGains();
        double[] small = PurePursuitBraking.wheelPowers(0.6, 0.8, 1000, 0, 0, 0, 0.3, 0.1, false);
        double[] big = PurePursuitBraking.wheelPowers(0.6, 0.8, 10000, 0, 0, 0, 0.3, 1.0, false);
        double smallMax = MathFunctions.maxAbsValueDouble(small[0], small[1], small[2], small[3]);
        assertTrue("small command is not saturated: " + smallMax, smallMax < 1);
        assertEquals(1, MathFunctions.maxAbsValueDouble(big[0], big[1], big[2], big[3]), 1e-12);
        for (int i = 0; i < 4; i++) {
            assertEquals("wheel " + i, small[i] / smallMax, big[i], 1e-12);
        }
    }

    @Test
    public void wheelPowers_staticPower_onlyWhenAsked_andPerAxis() {
        useKnownGains();
        double[] off = PurePursuitBraking.wheelPowers(1, 0, 0, 0, 0, 0, 0, 0, false);
        for (double wheel : off) {
            assertEquals(0, wheel, 0);
        }
        double[] forwardStatic = PurePursuitBraking.wheelPowers(1, 0, 0, 0, 0, 0, 0, 0, true);
        assertEquals(PurePursuitConfig.K_S_FORWARD, forward(forwardStatic), 1e-12);
        assertEquals(0, sideways(forwardStatic), 1e-12);
        double[] strafeStatic = PurePursuitBraking.wheelPowers(0, 1, 0, 0, 0, 0, 0, 0, true);
        assertEquals(PurePursuitConfig.K_S_STRAFE, sideways(strafeStatic), 1e-12);
        assertEquals(0, forward(strafeStatic), 1e-12);
    }

    @Test
    public void wheelPowers_strafeGain_scalesTheSidewaysVelocityCommand() {
        useKnownGains();
        double ahead = forward(PurePursuitBraking.wheelPowers(1, 0, 800, 0, 0, 0, 0, 0, false));
        double aside = sideways(PurePursuitBraking.wheelPowers(0, 1, 800, 0, 0, 0, 0, 0, false));
        assertEquals(PurePursuitConfig.STRAFE_GAIN * ahead, aside, 1e-12);
    }

    @Test
    public void wheelPowers_turnPower_goesToTheTurnOnly() {
        useKnownGains();
        double[] p = PurePursuitBraking.wheelPowers(0, 0, 0, 0, 0, 0, 0, 0.2, false);
        assertEquals(0.2, turn(p), 1e-12);
        assertEquals(0, forward(p), 1e-12);
        assertEquals(0, sideways(p), 1e-12);
    }

    @Test
    public void closedLoop_forward1500mm_stopsOnTheTarget() {
        matchConfigToSim();
        assertArrivesWithoutOvershoot("forward", driveTo(0, RUN_MM, 0));
    }

    @Test
    public void closedLoop_strafe1500mm_stopsOnTheTarget() {
        matchConfigToSim();
        assertArrivesWithoutOvershoot("strafe +y", driveTo(0, 0, RUN_MM));
    }

    @Test
    public void closedLoop_strafe1500mmWhileFacingFieldY_stopsOnTheTarget() {
        matchConfigToSim();
        assertArrivesWithoutOvershoot("strafe facing +y", driveTo(Math.PI / 2, RUN_MM, 0));
    }

    @Test
    public void closedLoop_kPPosAtFourTimesOneOverTau_overshootsMore() {
        matchConfigToSim();
        Run tuned = driveTo(0, RUN_MM, 0);
        PurePursuitConfig.K_P_POS *= 4;
        Run tooHigh = driveTo(0, RUN_MM, 0);
        System.out.printf("SIM ppBrake kP_pos sweep: 1/tau overshoot=%.2f mm arrival=%.2f s, 4/tau overshoot=%.2f mm arrival=%.2f s%n",
                tuned.overshootMm, tuned.arrivalS, tooHigh.overshootMm, tooHigh.arrivalS);
        assertTrue(tooHigh.overshootMm + " vs " + tuned.overshootMm, tooHigh.overshootMm > tuned.overshootMm);
    }

    private static void assertArrivesWithoutOvershoot(String name, Run run) {
        System.out.printf("SIM ppBrake %s: overshoot=%.2f mm finalError=%.2f mm finalSpeed=%.1f mm/s arrival=%.2f s%n",
                name, run.overshootMm, run.finalErrorMm, run.finalSpeedMmPerS, run.arrivalS);
        assertTrue(name + " arrived, error " + run.finalErrorMm, run.finalErrorMm < PurePursuitConfig.FINAL_POSITION_TOLERANCE_MM);
        assertTrue(name + " stopped, speed " + run.finalSpeedMmPerS, run.finalSpeedMmPerS < PurePursuitConfig.FINISH_MAX_VELOCITY_MM_PER_S);
        assertTrue(name + " overshoot " + run.overshootMm, run.overshootMm < MAX_OVERSHOOT_MM);
    }

    /** Sets the constants the robot's tuners would measure to what the sim drivetrain does. */
    private static void matchConfigToSim() {
        double[] kVAndTau = measureSimStep();
        PurePursuitConfig.K_V = kVAndTau[0];
        PurePursuitConfig.K_P_POS = 1 / kVAndTau[1];
        PurePursuitConfig.K_S_FORWARD = 0; // the sim has no static friction
        PurePursuitConfig.K_S_STRAFE = 0;
        PurePursuitConfig.K_S_TURN = 0;
        PurePursuitConfig.STRAFE_GAIN = 1; // the sim strafes exactly as well as it drives forward
    }

    /** Steps the sim from rest to 0.5 power on every wheel: K_V = power / plateau speed, tau = time to 63% of it. */
    private static double[] measureSimStep() {
        double power = 0.5;
        double[] speed = new double[1000];
        try (KinematicWorld world = new KinematicWorld()) {
            for (String motor : MOTORS) {
                world.setMotorPower(motor, power);
            }
            double lastX = 0;
            for (int ms = 0; ms < speed.length; ms++) {
                world.advanceTo((ms + 1) * 1_000_000L);
                speed[ms] = (world.getX() - lastX) / 0.001;
                lastX = world.getX();
            }
        }
        double plateau = speed[speed.length - 1];
        int rise = 0;
        while (speed[rise] < (1 - Math.exp(-1)) * plateau) {
            rise++;
        }
        double tauS = (rise + 0.5) * 0.001;
        System.out.printf("SIM ppBrake step: plateau=%.1f mm/s at power %.1f -> K_V=%.6f, tau=%.3f s%n",
                plateau, power, power / plateau, tauS);
        return new double[]{power / plateau, tauS};
    }

    private static final class Run {
        double overshootMm;
        double finalErrorMm;
        double finalSpeedMmPerS;
        double arrivalS = Double.NaN;
    }

    /**
     * Drives the sim robot from (0, 0, theta) to (targetX, targetY) the way AdaptivePurePursuitAction drives its last
     * leg on the USE_VECTOR_BRAKING branch: speed = min(PATH_MAX_VELOCITY, speedCap(straight-line distance)), no
     * acceleration feedforward, no turn. The controller sees the pose from one loop ago, and the velocity between the
     * two poses before that, as it would through odometry.
     * overshootMm is how far the robot got past the target along the approach. arrivalS is the first time it was inside
     * FINAL_POSITION_TOLERANCE_MM and slower than FINISH_MAX_VELOCITY_MM_PER_S.
     */
    private static Run driveTo(double theta, double targetX, double targetY) {
        double approachX = targetX / Math.hypot(targetX, targetY);
        double approachY = targetY / Math.hypot(targetX, targetY);
        Run run = new Run();
        try (KinematicWorld world = new KinematicWorld()) {
            world.setPose(0, 0, theta);
            double[] seen = {0, 0, theta};
            double[] seenBefore = {0, 0, theta};
            double[] now = {0, 0, theta};
            for (long t = LOOP_NANOS; t <= RUN_S * 1e9; t += LOOP_NANOS) {
                double dx = targetX - seen[0];
                double dy = targetY - seen[1];
                double distance = Math.hypot(dx, dy);
                double velX = (seen[0] - seenBefore[0]) / LOOP_S;
                double velY = (seen[1] - seenBefore[1]) / LOOP_S;
                double speed = Math.min(PurePursuitConfig.PATH_MAX_VELOCITY,
                        PurePursuitBraking.speedCap(distance, PurePursuitConfig.K_P_POS, PurePursuitConfig.stoppingAccel()));
                double[] p = PurePursuitBraking.wheelPowers(
                        distance > 1e-6 ? dx / distance : 0, distance > 1e-6 ? dy / distance : 0, speed, 0,
                        velX, velY, seen[2], 0, distance > PurePursuitConfig.STATIC_DEADBAND_MM);
                for (int i = 0; i < 4; i++) {
                    world.setMotorPower(MOTORS[i], p[i]);
                }

                world.advanceTo(t);
                double[] next = {world.getX(), world.getY(), world.getTheta()};
                double trueSpeed = Math.hypot(next[0] - now[0], next[1] - now[1]) / LOOP_S;
                double trueError = Math.hypot(targetX - next[0], targetY - next[1]);
                double past = (next[0] - targetX) * approachX + (next[1] - targetY) * approachY;
                run.overshootMm = Math.max(run.overshootMm, past);
                if (Double.isNaN(run.arrivalS) && trueError < PurePursuitConfig.FINAL_POSITION_TOLERANCE_MM
                        && trueSpeed < PurePursuitConfig.FINISH_MAX_VELOCITY_MM_PER_S) {
                    run.arrivalS = t / 1e9;
                }
                run.finalErrorMm = trueError;
                run.finalSpeedMmPerS = trueSpeed;

                seenBefore = seen;
                seen = now;
                now = next;
            }
        }
        return run;
    }

    private static void useKnownGains() {
        PurePursuitConfig.K_V = 0.0003;
        PurePursuitConfig.K_P = 0.0001;
        PurePursuitConfig.K_A = 0.00001;
        PurePursuitConfig.K_S_FORWARD = 0.05;
        PurePursuitConfig.K_S_STRAFE = 0.1;
        PurePursuitConfig.STRAFE_GAIN = 1.2;
    }

    /** The mecanum mix run backwards, for powers in DriveTrain.setPower order. + = robot forward. */
    private static double forward(double[] p) {
        return (p[0] + p[1] + p[2] + p[3]) / 4;
    }

    /** + = robot +y, the axis AdaptivePurePursuitAction rotates field y into. */
    private static double sideways(double[] p) {
        return (p[0] - p[1] - p[2] + p[3]) / 4;
    }

    /** + = left wheels forward, right wheels back: heading increases. */
    private static double turn(double[] p) {
        return (p[0] + p[2] - p[1] - p[3]) / 4;
    }
}
