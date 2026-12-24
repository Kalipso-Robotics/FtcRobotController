package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.List;

/**
 * Turret aim check from two sightings (three if you want a sure answer).
 *  1. Place the robot at START_POSE (heading 0), INIT, START.
 *  2. Aim the turret BY HAND exactly at the center of the target (dpad L/R -/+1 deg, bumper held -/+0.1, up/down -/+10),
 *     press A. That saves sighting A.
 *  3. Turn the robot 180 degrees by hand (the drive motors are not powered). Aim at the same center again, press B.
 *  4. Optional, makes the answer certain: turn the robot to another heading (90 is good), aim again, press X.
 * The telemetry ends with PROBLEM (what is wrong) and FIX (what to change). Everything is also in logcat under the tag
 * "TurretAim" (event=sightingA / sightingB / sightingC / result).
 * Y snaps the turret to where the code aims, to see the error. Back clears all sightings. B does not count with Start held.
 */
@Disabled
@TeleOp(name = "TurretAimCalibration", group = "Test")
public class TurretAimCalibration extends KOpMode {
    public static final String TAG = "TurretAim";

    /** Where the robot is placed before START, same as TwoTipSoloAuto.ROBOT_START_POS. Odometry begins here. */
    private static final Position START_POSE = new Position(803.28, 3416, Math.toRadians(0));
    private static final double STEP_DEG = 1.0;
    private static final double FINE_STEP_DEG = 0.1;
    private static final double COARSE_STEP_DEG = 10;
    /** Under this, the aim error is the same at both headings, so it is just the zero. Above it, something depends on the heading. */
    private static final double SAME_ERROR_DEG = 0.7;
    /** A cause counts as fitting the three sightings when it leaves under this RMS (hand aiming is good to about this). */
    private static final double GOOD_FIT_RMS_DEG = 0.6;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        Turret turret = Turret.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        sleep(1000);
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, START_POSE);

        double manualDeg = 0;
        turret.setAngleDeg(manualDeg);
        TurretAimFit.Sample sightingA = null;
        TurretAimFit.Sample sightingB = null;
        TurretAimFit.Sample sightingC = null;
        TurretAimFit.TwoPoint two = null;
        TurretAimFit.ScaleFit scale3 = null;
        TurretAimFit.PivotFit pivot3 = null;
        waitForStart();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            Position pose = new Position(SharedData.getOdometryWheelIMUPosition());
            Point target = SharedData.getTargetPoint(); // the same point the TeleOp aims at
            double computedDeg = Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(target, pose, 0));

            // ---- turret by hand ----
            double step = (gamepad2.left_bumper || gamepad2.right_bumper) ? FINE_STEP_DEG : STEP_DEG;
            boolean moved = true;
            if (kGamePad2.isDpadRightFirstPressed()) {
                manualDeg += step;
            } else if (kGamePad2.isDpadLeftFirstPressed()) {
                manualDeg -= step;
            } else if (kGamePad2.isDpadUpFirstPressed()) {
                manualDeg += COARSE_STEP_DEG;
            } else if (kGamePad2.isDpadDownFirstPressed()) {
                manualDeg -= COARSE_STEP_DEG;
            } else if (kGamePad2.isButtonYFirstPressed()) {
                manualDeg = Turret.reachableDegFor(turret.getAngleDeg(), computedDeg);
            } else {
                moved = false;
            }
            if (moved) {
                turret.setAngleDeg(manualDeg);
                manualDeg = turret.getAngleDeg(); // after the clamp
            }

            // ---- sightings ----
            boolean pressedA = kGamePad2.isButtonAFirstPressed();
            boolean pressedB = kGamePad2.isButtonBFirstPressed() && !kGamePad2.isStartButtonPressed(); // Start+B pairs a controller
            boolean pressedC = kGamePad2.isButtonXFirstPressed();
            if (pressedA || pressedB || pressedC) {
                double aimedDeg = turret.getAngleDeg();
                TurretAimFit.Sample s = new TurretAimFit.Sample(pose.getX(), pose.getY(), pose.getTheta(), target.getX(), target.getY(), computedDeg, aimedDeg);
                if (pressedA) {
                    sightingA = s;
                } else if (pressedB) {
                    sightingB = s;
                } else {
                    sightingC = s;
                }
                logSighting(pressedA ? "sightingA" : pressedB ? "sightingB" : "sightingC", s);
                two = null;
                scale3 = null;
                pivot3 = null;
                if (sightingA != null && sightingB != null) {
                    two = TurretAimFit.fitTwoPoints(sightingA, sightingB);
                    if (sightingC != null) {
                        List<TurretAimFit.Sample> all = new ArrayList<>();
                        all.add(sightingA);
                        all.add(sightingB);
                        all.add(sightingC);
                        scale3 = TurretAimFit.fitScale(all);
                        pivot3 = TurretAimFit.fitAxisPivot(all);
                    }
                    logResult(two, scale3, pivot3, sightingB);
                }
            }
            if (kGamePad2.isBackButtonFirstPressed()) {
                sightingA = null;
                sightingB = null;
                sightingC = null;
                two = null;
                scale3 = null;
                pivot3 = null;
            }

            // ---- telemetry ----
            telemetry.addLine("Aim at the center (dpad), A at heading 0, turn robot 180, aim again, B.  X: optional 3rd heading (90)  Y: snap to code's aim  Back: clear");
            telemetry.addData("pose", "x %.0f  y %.0f  heading %.1f deg", pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()));
            telemetry.addData("target", "(%.0f, %.0f)  distance %.0f mm", target.getX(), target.getY(), Math.hypot(target.getX() - pose.getX(), target.getY() - pose.getY()));
            telemetry.addData("code aims at", "%.2f deg", computedDeg);
            telemetry.addData("turret is at", "%.2f deg   servoPos %.4f", turret.getAngleDeg(), Turret.servoPosFromTurretDeg(turret.getAngleDeg()));
            telemetry.addData("difference now", "%.2f deg", TurretAimFit.wrapDeg(turret.getAngleDeg() - computedDeg));
            telemetry.addData("sighting A (heading 0)", describe(sightingA));
            telemetry.addData("sighting B (heading 180)", describe(sightingB));
            telemetry.addData("sighting X (3rd, optional)", describe(sightingC));
            if (two != null) {
                telemetry.addData("error A / B", "%.2f / %.2f deg   changed by %.2f deg", two.errA, two.errB, two.deltaErrDeg);
            }
            String[] answer = problemAndFix(sightingA, sightingB, sightingC, two, scale3, pivot3);
            telemetry.addData("PROBLEM", answer[0]);
            telemetry.addData("FIX", answer[1]); // last line
            telemetry.update();
        }
        cleanupRobot();
    }

    /** What is wrong, in words, and what to change. [0] = problem, [1] = fix. */
    static String[] problemAndFix(TurretAimFit.Sample a, TurretAimFit.Sample b, TurretAimFit.Sample c,
                                  TurretAimFit.TwoPoint two, TurretAimFit.ScaleFit scale3, TurretAimFit.PivotFit pivot3) {
        if (a == null && b == null) {
            return new String[]{"not measured yet", "press A at heading 0, then turn the robot 180 and press B"};
        }
        if (b == null) {
            return new String[]{"not measured yet", "A saved. Turn the robot 180 degrees, aim at the center again, press B"};
        }
        if (a == null) {
            return new String[]{"not measured yet", "B saved. Press A for the heading 0 sighting"};
        }
        if (Math.abs(two.deltaErrDeg) <= SAME_ERROR_DEG) {
            return new String[]{
                    String.format("the servo ZERO is off: the code aims %.2f deg away from the center at both headings", two.meanErrDeg),
                    String.format("TurretConfig.TUNER_ZERO = %.4f", zeroFor(two.meanErrDeg))};
        }
        String changed = String.format("the aim error changes by %.2f deg when the robot turns 180 deg (A %.2f, B %.2f)", two.deltaErrDeg, two.errA, two.errB);
        if (scale3 == null || pivot3 == null || !scale3.valid) {
            return new String[]{
                    changed + ", so it is more than the zero: either the servo RANGE (scale) or the turret PIVOT position. Press X at a third heading (90) to find out which",
                    String.format("if SCALE: SERVO_RANGE_DEG %.1f, TUNER_ZERO %.4f   if PIVOT: ROBOT_REL_TURRET_POINT (%.1f, 0), TUNER_ZERO %.4f",
                            two.scaleValid ? TurretConfig.SERVO_RANGE_DEG / two.scaleSlope : Double.NaN, zeroFor(two.scaleOffsetDeg),
                            two.pivotX, zeroFor(two.pivotOffsetDeg))};
        }
        boolean scaleFits = scale3.rmsDeg <= GOOD_FIT_RMS_DEG;
        boolean pivotFits = pivot3.rmsDeg <= GOOD_FIT_RMS_DEG;
        if (scaleFits && !pivotFits) {
            return new String[]{
                    String.format("the servo RANGE is wrong: the turret really turns %.1f%% of what the config says, so SERVO_RANGE_DEG is %.1f, not %.0f",
                            100 * scale3.slope, TurretConfig.SERVO_RANGE_DEG / scale3.slope, TurretConfig.SERVO_RANGE_DEG),
                    String.format("TurretConfig.SERVO_RANGE_DEG = %.1f and TUNER_ZERO = %.4f", TurretConfig.SERVO_RANGE_DEG / scale3.slope, zeroFor(scale3.offsetDeg))};
        }
        if (pivotFits && !scaleFits) {
            return new String[]{
                    String.format("the turret PIVOT is in the wrong place: it is %.1f mm ahead of the odometry point, the config says %.1f mm",
                            pivot3.pivotX, TurretConfig.ROBOT_REL_TURRET_POINT.getX()),
                    String.format("TurretConfig.ROBOT_REL_TURRET_POINT = (%.1f, 0) and TUNER_ZERO = %.4f", pivot3.pivotX, zeroFor(pivot3.offsetDeg))};
        }
        if (scaleFits) {
            return new String[]{
                    changed + "; scale and pivot fit all 3 sightings equally well, so this heading could not tell them apart. Use a heading near 90 or -90 for X",
                    String.format("if SCALE: SERVO_RANGE_DEG %.1f   if PIVOT: ROBOT_REL_TURRET_POINT (%.1f, 0)", TurretConfig.SERVO_RANGE_DEG / scale3.slope, pivot3.pivotX)};
        }
        return new String[]{
                changed + ", but neither a wrong servo range nor a wrong pivot along the robot's axis fits the 3 sightings (RMS scale "
                        + String.format("%.2f, pivot %.2f", scale3.rmsDeg, pivot3.rmsDeg) + " deg)",
                "re-aim carefully at the exact same spot, or the pivot is off sideways, or odometry moved when you turned the robot (check pose x, y)"};
    }

    private static String describe(TurretAimFit.Sample s) {
        if (s == null) {
            return "not saved";
        }
        return String.format("heading %.1f  code %.2f  aimed %.2f  diff %.2f deg", Math.toDegrees(s.thetaRad), s.computedDeg, s.manualDeg,
                TurretAimFit.wrapDeg(s.manualDeg - s.computedDeg));
    }

    private static void logSighting(String event, TurretAimFit.Sample s) {
        double distance = Math.hypot(s.targetX - s.x, s.targetY - s.y);
        double err = TurretAimFit.wrapDeg(s.manualDeg - s.computedDeg);
        Point pivot = Turret.launcherPoint(new Position(s.x, s.y, s.thetaRad));
        KLog.d(TAG, () -> String.format("event=%s poseX=%.1f poseY=%.1f headingDeg=%.2f pivotX=%.1f pivotY=%.1f targetX=%.1f targetY=%.1f"
                        + " distMm=%.0f computedDeg=%.2f manualDeg=%.2f errDeg=%.2f missMmAtTarget=%.0f servoPos=%.4f"
                        + " zeroPos=%.4f rangeDeg=%.1f ratio=%.4f direction=%d pivotCfgX=%.1f pivotCfgY=%.1f volts=%.2f",
                event, s.x, s.y, Math.toDegrees(s.thetaRad), pivot.getX(), pivot.getY(), s.targetX, s.targetY,
                distance, s.computedDeg, s.manualDeg, err, distance * Math.tan(Math.toRadians(err)), Turret.servoPosFromTurretDeg(s.manualDeg),
                TurretConfig.SERVO_ZERO_POS, TurretConfig.SERVO_RANGE_DEG, TurretConfig.TURRET_DEG_PER_SERVO_DEG, TurretConfig.SERVO_DIRECTION,
                TurretConfig.ROBOT_REL_TURRET_POINT.getX(), TurretConfig.ROBOT_REL_TURRET_POINT.getY(), SharedData.getVoltage()));
    }

    private static void logResult(TurretAimFit.TwoPoint r, TurretAimFit.ScaleFit scale3, TurretAimFit.PivotFit pivot3, TurretAimFit.Sample b) {
        double dist = Math.hypot(b.targetX - b.x, b.targetY - b.y);
        KLog.d(TAG, () -> String.format("event=result errA=%.2f errB=%.2f deltaErrDeg=%.2f distMm=%.0f"
                        + " scaleValid=%b scaleSlope=%.4f scaleOffsetDeg=%.2f suggestedRangeDeg=%.1f suggestedZeroIfScale=%.4f"
                        + " pivotX=%.2f pivotOffsetDeg=%.2f pivotResidualDeg=%.3f suggestedZeroIfPivot=%.4f"
                        + " threeScaleRms=%s threePivotRms=%s",
                r.errA, r.errB, r.deltaErrDeg, dist, r.scaleValid, r.scaleSlope, r.scaleOffsetDeg,
                r.scaleValid ? TurretConfig.SERVO_RANGE_DEG / r.scaleSlope : Double.NaN, zeroFor(r.scaleOffsetDeg),
                r.pivotX, r.pivotOffsetDeg, r.pivotResidualDeg, zeroFor(r.pivotOffsetDeg),
                scale3 == null ? "n/a" : String.format("%.2f", scale3.rmsDeg), pivot3 == null ? "n/a" : String.format("%.2f", pivot3.rmsDeg)));
    }

    /** TUNER_ZERO that removes a constant turret error of offsetDeg (the code needed to aim offsetDeg further than it did). */
    private static double zeroFor(double offsetDeg) {
        return TurretConfig.tunerZeroFor(TurretConfig.SERVO_ZERO_POS
                + TurretConfig.SERVO_DIRECTION * offsetDeg / (TurretConfig.TURRET_DEG_PER_SERVO_DEG * TurretConfig.SERVO_RANGE_DEG));
    }
}
