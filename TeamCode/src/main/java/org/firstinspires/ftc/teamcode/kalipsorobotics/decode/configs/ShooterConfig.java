package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;

import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer;

@Config
public class ShooterConfig {

    public static final double OUT_OF_RANGE_THRESHOLD = 20 * 12 * 25.4;
    // Hive Cell aim points (raised Cell, mid-height of the opening; z 1512.2). Official BIOBUZZ CAD, 2026-11-26.
    // SharedData.getTargetPoint() picks one by robot y. (Was x 1485 from an on-field tune on 2026-11-25.)
    // Pivot is 323.6 mm toward red from the field center; raised aim point is 400.7 mm along y from the pivot.
    public static final Point TARGET_POINT_1 = new Point(FieldConfig.FIELD_MM / 2 - 323.6, FieldConfig.FIELD_MM / 2 + 400.7); // Cell A (high y)
    public static final Point TARGET_POINT_2 = new Point(FieldConfig.FIELD_MM / 2 - 323.6, FieldConfig.FIELD_MM / 2 - 400.7); // Cell B (low y)
    /** Old DECODE goal, fixed. Only the decode/ OpModes use it; BioBuzz aims at SharedData.getTargetPoint(). */
    public static final Point TARGET_POINT = TARGET_POINT_1;

    // ---- Hive Cell aim slide (TurretAutoAlign.hiveAimPoint) ----
    // Static aim only; SOTM keeps aiming at the Cell center. The aim x slides from the Cell center (robot straight out of
    // the opening) to center + DX (robot at the corner bearing), linear in bearing, held past the corner. - = toward low x.
    // Offsets, not absolute x, so they follow FIELD_MM. 2026-11-28: from aim x 1474.8 / 1449.8 at center x 1479.8.
    public static double AIM_A_LOW_DX_MM = -5;   // robot on the low-x side, full slide at AIM_CORNER_LOW_DEG
    public static double AIM_A_HIGH_DX_MM = -30; // robot on the high-x side, full slide at AIM_CORNER_HIGH_DEG
    public static double AIM_B_LOW_DX_MM = -5;
    public static double AIM_B_HIGH_DX_MM = -30;
    /** Bearing from the Cell center to each corner: 0 = straight out of the opening, - = robot on the low-x side. */
    public static final double AIM_CORNER_LOW_DEG = -44.7;
    public static final double AIM_CORNER_HIGH_DEG = 56.6;
    /** Cap on any slide: the ball center stays one ball radius inside the 20 in (508 mm) wide opening. */
    public static final double AIM_MAX_DX_MM = 254 - RobotFootprint.BALL_RADIUS_MM;

    /** A Cell's aim point: TARGET_POINT_1 for Cell A, TARGET_POINT_2 for Cell B. */
    public static Point targetPoint(HiveTagLocalizer.Cell cell) {
        return cell == HiveTagLocalizer.Cell.A ? TARGET_POINT_1 : TARGET_POINT_2;
    }

    // ---- Hive Cell target switch (SharedData.getTargetPoint) ----
    /** Robot y above this aims at TARGET_POINT_1 (Cell A), below it at TARGET_POINT_2 (Cell B). */
    public static double TARGET_SWITCH_Y_MM = FieldConfig.FIELD_MM / 2; // Hive pivot y = field center
    /** Inside this band around TARGET_SWITCH_Y_MM the last Cell is kept, so the target does not flicker. TODO-measure */
    public static double TARGET_SWITCH_DEADBAND_MM = 150;
    /** The target is re-checked once every this many odometry updates, not every loop. */
    public static int TARGET_CHECK_EVERY_N_LOOPS = 4;
    public static double timeToStabilize = 50; // TODO-measure
    public static double kp_rampDown = 0.085; // 0.003
    public static double ki = 0;
    public static double kd = 0;
    // kf = steady power / steady RPS at about 0.8 power on a full battery, measured with MotorPowerRPSDataCollector.
    public static double kf = 0.0158; // 2026-11-27 logs: 0.01828 held every target +0.65 RPS fast (steady power/RPS = 0.0152-0.0160), so ShooterReady missed tolerance and timed out

    public static double kp = 0.14250; //TODO tune until going from depot to near is fast enough

    public static double kA = 0;
    public static boolean shouldBangBangCompensate = false;

    public static double accelBoostDeltaRPSThreshold = 3; // TODO-measure
    public static double decelBoostDeltaRPSThreshold = -3; // TODO-measure
    // Accel power when bang-bang compensation is on: full past NEAR_DISTANCE, lower when near.
    public static double BANG_POWER_FAR = 1; // TODO-measure
    public static double BANG_POWER_NEAR = 0.7; // TODO-measure
    public static boolean hoodFlipDirection = true;
    // Hood mechanical hard limits (raw servo pos). Every hood command is clamped to these in KServo.
    // Measure with HoodServoToZero (A = down, Y = up). 0..1 = no limit until measured.
    public static final double HOOD_DOWN_POS = 0; // TODO-measure
    public static final double HOOD_UP_POS = 1; // TODO-measure
    /** Flywheel motor direction; Shooter and MotorPowerRPSDataCollector both use it. */
    public static DcMotorSimple.Direction SHOOTER_MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD; // TODO-measure

    public static double SHOOTER_READY_TIMEOUT_MS = 1000; // TODO-measure
    // TeleOp never fires on timeout: RPS or turret not ready by then aborts the shot (flywheel keeps spinning).
    public static double SHOOT_ALL_ACTION_TIMEOUT_MS = 3000; // TODO-measure
    /** TeleOp's auto-rezero toggle (GP2 right-stick click) starts here: true = re-zero x/y to the Limelight after each shot. Autos never rezero. */
    public static boolean TELEOP_AUTO_REZERO_DEFAULT = false;

    // Weak pass shot, GP1 Y. Placeholders below the shortest distance-table shot.
    public static double PASS_RPS = 25; // TODO-measure
    public static double PASS_HOOD = 0.2; // TODO-measure

    // KMotor.goToRPS scales shooter power by (DEFAULT_VOLTAGE / battery voltage) ^ this. 0 = off, 1 = full.
    // Measure: ShooterDataCollector kF samples at one power on two batteries, ln(RPS1/RPS2) / ln(V1/V2). Re-measure kf after.
    public static double VOLTAGE_COMP_EXPONENT = 1; // TODO-measure
}