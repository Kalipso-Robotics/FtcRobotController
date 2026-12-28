package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;

@Config
public class ShooterConfig {

    public static final double OUT_OF_RANGE_THRESHOLD = 20 * 12 * 25.4;
    // Hive Cell aim points (raised Cell, mid-height of the opening; z 1512.2). Official BIOBUZZ CAD, 2026-11-26.
    // SharedData.getTargetPoint() picks one by robot y. (Was x 1485 from an on-field tune on 2026-11-25.)
    // Pivot is 323.6 mm toward red from the field center; raised aim point is 400.7 mm along y from the pivot.
    public static final Point TARGET_POINT_1 = new Point(1456.92,2086.99+27.94); // Cell A (high y), FROM SIM after 16million shots its at (1480,1473) old value: FieldConfig.FIELD_MM / 2 - 323.6, FieldConfig.FIELD_MM / 2 + 350
    public static final Point TARGET_POINT_2 = new Point(1456.92,1476.613+27.94); // Cell B (low y), FROM SIM after 16million shots its at (1480,2134) old value: FieldConfig.FIELD_MM / 2 - 323.6, FieldConfig.FIELD_MM / 2 - 350
    /** Old DECODE goal, fixed. Only the decode/ OpModes use it; BioBuzz aims at SharedData.getTargetPoint(). */
    public static final Point TARGET_POINT = TARGET_POINT_1;

    /** A Cell's aim point: TARGET_POINT_1 for Cell A, TARGET_POINT_2 for Cell B. */
    public static Point targetPoint(HiveStateDetectionAction.Cell cell) {
        return cell == HiveStateDetectionAction.Cell.A ? TARGET_POINT_1 : TARGET_POINT_2;
    }

    // ---- Hive Cell target switch (SharedData.getTargetPoint) ----
    /** Robot y above this aims at TARGET_POINT_1 (Cell A), below it at TARGET_POINT_2 (Cell B). */
    public static double TARGET_SWITCH_Y_MM = FieldConfig.FIELD_MM / 2; // Hive pivot y = field center
    /** Inside this band around TARGET_SWITCH_Y_MM the last Cell is kept, so the target does not flicker. TODO-measure */
    public static double TARGET_SWITCH_DEADBAND_MM = 150;
    /** The target is re-checked once every this many odometry updates, not every loop. */
    public static int TARGET_CHECK_EVERY_N_LOOPS = 4;
    public static double timeToStabilize = 120; // TODO-measure
    public static double kp_rampDown = 0.085; // 0.003
    public static double ki = 0;
    public static double kd = 0;
    // TODO-measure: ks, kV, kp and kA below were measured with ONE flywheel motor. With two, less power holds an RPS and the
    // same kP pushes about twice as hard. Run FlywheelTuner as a new flywheel (A alone, not fine tune) and paste its 4 lines.
    // kV = steady power / steady RPS at about 0.8 power on a full battery, measured with MotorPowerRPSDataCollector.
    public static double kV = 0.013431; // 2026-11-27 logs: 0.01828 held every target +0.65 RPS fast (steady power/RPS = 0.0152-0.0160), so ShooterReady missed tolerance and timed out

    /**
     * Power that overcomes friction, added whenever the target is above 0. Set it together with kV, from FlywheelTuner: with
     * ks above 0, kV no longer means power / RPS, so do not mix it with a kV from KfSweep or MotorPowerRPSDataCollector.
     */
    public static double ks = 0.196855;

    public static double kp = 1; // 2026-12-26: simulated on the measured wheel. 1 and up wobbles and settles low, and a ball dip recovers no faster. Was 0.288487

    /** Extra power per RPS/s while the target RPS is changing (driving). 0 = off. FlywheelTuner says if it helps. */
    public static double kA = 0.026551;
    /** Target changes faster than this (RPS per second) are jumps, such as switching goals: kA ignores them. */
    public static double KA_MAX_RATE = 40; // TODO-measure
    /**
     * RPS added to the target from when the stopper starts opening until it closes, so the motor is already at full power when
     * the first ball arrives. 0 = off. It makes every ball a little faster: check the distance table after changing it.
     */
    public static double FEED_BOOST_RPS = 0; // TODO-measure, try 2
    public static boolean shouldBangBangCompensate = false;

    public static double accelBoostDeltaRPSThreshold = 3; // TODO-measure
    public static double decelBoostDeltaRPSThreshold = -3; // TODO-measure
    // Accel power when bang-bang compensation is on: full past NEAR_DISTANCE, lower when near.
    public static double BANG_POWER_FAR = 1; // TODO-measure
    public static double BANG_POWER_NEAR = 0.7; // TODO-measure
    public static boolean hoodFlipDirection = true;
    // The only hood limits (raw servo pos): the table, the OpModes and the servo itself (KServo) all clamp to these.
    public final static double MIN_HOOD = 0.28; // TODO-measure //0.72 old hood
    public final static double MAX_HOOD = 0.6; // slot ends at 0.4
    /** Direction of the first flywheel motor, "shooter". Shooter, MotorPowerRPSDataCollector and SpeedController use both directions. */
    public static DcMotorSimple.Direction SHOOTER_MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD; // TODO-measure
    /**
     * The second flywheel motor, "shooter2". Must turn the shaft the same way as the first motor, or the two fight and overheat. FlywheelTuner checks this first,
     * with one motor at a time. Opposite is a guess: right if the motors face each other, wrong if they face the same way.
     */
    public static DcMotorSimple.Direction SHOOTER_MOTOR_2_DIRECTION = DcMotorSimple.Direction.REVERSE; // TODO-measure

    public static double SHOOTER_READY_TIMEOUT_MS = 1000; // TODO-measure
    // TeleOp never fires on timeout: RPS or turret not ready by then aborts the shot (flywheel keeps spinning).
    public static double SHOOT_ALL_ACTION_TIMEOUT_MS = 3000; // TODO-measure
    /** TeleOp's auto-rezero toggle (GP2 right-stick click) starts here: true = re-zero x/y to the Limelight after each shot. Autos never rezero. */
    public static boolean TELEOP_AUTO_REZERO_DEFAULT = false;

    // Weak pass shot, GP1 Y. Placeholders below the shortest distance-table shot.
    public static double PASS_RPS = 25; // TODO-measure
    public static double PASS_HOOD = 0.2832; // TODO-measure

    // KMotor.goToRPS scales shooter power by (DEFAULT_VOLTAGE / battery voltage) ^ this. 0 = off, 1 = full.
    // Measure: the power that holds one RPS on a full and a weaker battery (FlywheelTuner shows it): ln(P2/P1) / ln(V1/V2).
    // Not ln(RPS1/RPS2): with ks above 0 that reads about 25% too high. Then rerun FlywheelTuner. Does nothing at full power.
    public static double VOLTAGE_COMP_EXPONENT = 1.1; // TODO-measure

    /** Log every flywheel loop to RobotLogs/ShooterLog_<date>.csv and report each ball dip (modules/shooter/ShooterLog). */
    public static boolean SHOT_LOG = false;
}
