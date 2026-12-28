/*
 * =====================================================================================================================
 *  RPS PREDICTION DATA COLLECTOR  -  CONTROLS CHEAT SHEET  (everything on GP1 unless it says GP2)
 * =====================================================================================================================
 *  SETUP
 *    RB                     rezero: robot pushed into the loading-zone corner, facing +x
 *    Back                   rezero: robot at the TwoTipSoloAuto start, facing its start heading (also where INIT starts)
 *    X                      shooter on / off (must be on before LB)
 *    R-stick click          LUT mode on / off (STARTS ON: RPS + hood = table at the live distance + your trim)
 *    sticks                 field-centric drive; the turret auto-aims at the Hive Cell the whole time
 *    RT (hold)              intake (both sides) at SETUP.INTAKE_POWER
 *
 *  SPAM LOOP  (per spot:  LB -> watch -> mark -> LB -> ...)
 *    LB                     SHOOT (waits for shooter + turret ready). LB during a shot = cancel.
 *                           Pressing LB for the next shot AUTO-SAVES the previous one (with its marks). Stop saves the last.
 *    LT + RB / LT + Back    last shot: balls MADE +1 / -1   (first press: RB = 1, Back = 0; unmarked saves as -1)
 *    LT + dpad up           last shot: one more ball too HIGH
 *    LT + dpad down         last shot: one more ball too LOW (short)       -> CSV columns MissHigh / MissShort
 *    GP2 dpad L/R/up/down   last shot: one more ball missed left / right / high / low;  GP2 B = clear miss marks
 *    Y                      save the last shot now (optional; marking after Y saves it again, the later row wins)
 *
 *  TUNING  (LUT mode on)                               |  (LUT mode off = manual)
 *    dpad up / down     RPS trim +/- STEPS.LUT_RPS     |    target RPS +/- STEPS.MANUAL_RPS
 *    A / B              RPS trim +/- LUT_RPS_FINE      |    target RPS +/- MANUAL_RPS_FINE
 *    dpad right / left  hood trim +/- LUT_HOOD         |    hood +/- MANUAL_HOOD
 *    LT + A / LT + B    hood trim +/- LUT_HOOD_FINE    |    hood +/- MANUAL_HOOD_FINE
 *    L-stick click      trims back to 0 (pure LUT)     |
 *    Type an exact RPS / hood for this distance: Dashboard TYPED_RPS / TYPED_HOOD (0 = off). Works in both modes, the
 *    buttons above then step the typed value, L-stick or R-stick click clears it. RpsTrim / HoodTrim in the CSV = typed - LUT.
 *    The trim stays when you drive to a new spot: reset it (L-stick click) when you move.
 *
 *  AIM
 *    LT + dpad left / right   turret offset -/+ STEPS.TURRET_DEG (+ = right). Distance / RPS / hood stay on center.
 *    LT + R-stick click       offset back to 0 (= what TeleOp / auto aim at)
 *    or type it               Dashboard: RPSPredictionDataCollector.TURRET_OFFSET_DEG, before init or live. Kept between
 *                             runs until the app restarts; TeleOp / auto never see it.
 *    per-bearing table        Dashboard: TurretAimingOffsetConfig (ENABLED + bearingOffsetData), added on top
 *
 *  SETTINGS   Dashboard, this class: the live values (LUT_MODE, trims, MANUAL_*, TYPED_*, TURRET_*) are the same ones the
 *             buttons change and the loop refreshes the boxes. STEPS = step per button press, SETUP = start values + intake.
 *             RPS is rounded to 0.01 and hood to 0.0001 before use.
 *             Shooter "ready" tolerances: Dashboard ShooterRun group.
 *
 *  GRAPH   FtcDashboard (http://192.168.43.1:8080/dash) Graph view: currentRPS, targetRPS, nextTargetRPS, power, ...
 *
 *  SCREEN     same text on the Driver Station and in FtcDashboard's Telemetry view
 *    GP1 Start / GP2 Y        show / hide the detail rows (table, feed, balls, Cell, pose)
 *    GP2 X                    hide / show the button list
 *
 *  OTHER
 *    LT + Y / LT + X          shot feed motor power +/- STEPS.FEED_POWER (SHOT.FEED_POWER, 1 = full; never an RPS;
 *                             copy into IntakeConfig.SHOT_FEED_POWER by hand)
 *    shoot time + waits,      Dashboard: SHOT (SHOOTER_KP, VOLTAGE_EXPONENT, DEFAULT_VOLTAGE, ...; copy good ones into ShooterConfig by hand;
 *    shooter kP, volt. exp.   back to the robot's own values at Stop)
 *    shoot on the move        Dashboard: SOTM_ON (off by default; tune the lead with SOTMConfig.K). Distance = the led distance while on
 *    LT + L-stick click       flower down / up (hold RT first);  GP2 left stick: flower like TeleOp
 *
 *  OUTPUT (adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/)
 *    RPSPredictionData_*.csv  one row per shot: RPS/hood/trims, distance, RobotX/Y/Heading, PivotX/Y, BearingDeg,
 *                             aim columns, velocity, BallsLoaded, Made, MissLeft/Right/High/Short (Short = too low)
 *    LUTRows_*.csv            paste-ready shooterData rows (distance, rps, hood, tof) // made n/loaded
 *    ShotLog_*.csv            every shot + every mark change as it happens (crash-safe backup; last line per n wins)
 *    RPSPredictionEvents_*.csv  TimeMs,Event: every line this OpMode sends to KLog, incl. the periodic shooter / turret ones
 *    KLog tag Test_Shooter    event=shotDone / shotMarked / saved / lutRow / turretOffsetSet / targetSet / turret / shooter
 * =====================================================================================================================
 */
package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.PID.PIDFController;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.FieldOrientedDriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretAimingOffsetConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToPos;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.IShooterPredictor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterInterpolationDataLookup;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;

import java.util.Locale;

/**
 * Shot-table rows: the flywheel runs through ShooterRun in SHOOT_USING_TARGET_RPS_HOOD at the set target RPS and hood
 * (the same loop TeleOp uses: goToRPS = kF * target + kP * error, voltage compensated, plus bang-bang and hood
 * compensation), so ShooterConfig.kV and SHOT.SHOOTER_KP / VOLTAGE_EXPONENT / DEFAULT_VOLTAGE are live. Dashboard edits apply next loop.
 * Output: RobotLogs/RPSPredictionData_*.csv with CurrentRPS,CurrentPower,CurrentVoltage,HoodPosition,DistanceToTargetMM,
 * TargetX,TargetY (the Hive Cell center), TurretOffsetDeg (your trim), AimX,AimY (the spot the turret actually aimed at:
 * the Cell center swung around the pivot by TurretOffsetDeg + TableOffsetDeg), BearingDeg (pivot vs the Cell's outward centerline, + = robot at higher x),
 * FeedRPS (always 0: the feed ran at a fixed power, SHOT.FEED_POWER, see event=shotSettings), TargetRPS,
 * FeedRpsComp (always 0), TransferTimedOut (stays 0 at a fixed power: there is no feed speed to wait for).
 * CurrentPower is the power the PIDF put out.
 * Distance is from the turret pivot (odometry) to the Hive Cell on the robot's end (SharedData.getTargetPoint).
 * Pattern source: this file's earlier LinearOpMode version, ported to KOpMode + startOdometry.
 *
 * Turret aims at the Hive target the whole time (TurretAutoAlign, ticked by updateActions()).
 * Intake: both sides run while RT is held (not while PushBall is feeding).
 * Shots: LB runs ShootAllAction (TeleOp's shot: ShooterReady + TurretReady, abort after TELEOP_READY_TIMEOUT_MS).
 * Once the shooter (ShooterRun's tolerance + ShooterConfig.timeToStabilize) and the turret are ready, the stopper opens,
 * then the transfer runs at motor power SHOT.FEED_POWER for SHOT.SHOOT_TIME_MS.
 * No Limelight re-zero (odometry stays yours).
 * The row is read when PushBall starts, i.e. the RPS the first ball leaves at. A shot aborted on the timeout records nothing.
 *
 * Controls: see the cheat sheet at the top of this file.
 * Aim columns (read when the stopper opens): Cell, PivotX/Y (turret pivot), AimDistMM, FieldAngleToCenterDeg /
 * FieldAngleToAimDeg (pivot to Cell center / to aim spot), AimAngleOffsetDeg (aim - center), LateralAimMm (aim spot's
 * offset from the pivot-to-center line, + = driver's right), TurretWantDeg / TurretDeltaDeg / TurretClamped /
 * TurretAligned / TurretMoving (TurretAutoAlign at release), VelX/VelY/VelTheta (SharedData odometry+IMU velocity, its
 * units), HiveUpCell (last camera sighting, "unknown" without one), TableOffsetDeg (TurretAimingOffsetConfig's part of the aim, turret
 * degrees, 0 when disabled), Kf / Kp / VoltageExp (ShooterConfig at release), SotmK (SOTMConfig.K, 0 = shot without SOTM). Marks: BallsLoaded, Made, MissLeft/Right/High/Short.
 *
 *
 * LUT tune mode (right stick click toggles, starts ON): target RPS and hood follow the live table
 * (Shooter.getPrediction at the current pivot-to-Cell distance, i.e. ShooterInterpolationConfig.shooterData interpolated,
 * offsets included) plus a trim you set (tuning buttons: cheat sheet at the top).
 * The trim stays when you drive to a new distance (reset it with left stick click). Leaving the mode keeps the
 * last LUT + trim values as the manual target, so nothing jumps. A shot uses the RPS / hood from the moment LB is pressed.
 * Extra CSV columns (after TransferTimedOut): LutMode,LutRPS,LutHood,RpsTrim,HoodTrim,BallsLoaded,Made
 * (BallsLoaded = Intake.getBallCount() at LB; Made = your mark, -1 if you saved without marking).
 * Each save also writes RobotLogs/LUTRows_*.csv and logs event=lutRow: a row ready to paste into shooterData
 * (distance, rps, hood, tof) with rpsOffset / hoodOffset / HOOD_INIT_OFFSET taken back out (adjustShooterRPS assumed 0).
 *
 * Turret debug: KLog tag Test_Shooter, "event=turret" every TURRET_LOG_MS: pose, target, field aim, turret deg,
 * servo position. Positive turretDeg must swing the turret to the robot's RIGHT (clockwise from above).
 * Shooter debug: same tag, "event=shooter" every SHOOTER_LOG_MS: RPS, target RPS, power, voltage, hood, distance, shot state.
 */
@Config
@TeleOp(name = "RPS Prediction Data Collector", group = "Tune")
public class RPSPredictionDataCollector extends KOpMode {
    public static final String TAG = "Test_Shooter";

    // ===== DASHBOARD (sorted by name there). Live values: the buttons and these boxes change the same number. =====
    /** Turret offset, degrees, + = right. Type it here or step it with LT + dpad left / right. */
    public static double TURRET_OFFSET_DEG = 0;
    public static boolean TURRET_MOVES = true; // true = auto-aims at the Hive; false = turret holds still and counts as aligned
    public static double TURRET_TOLERANCE_DEG = 2;
    /** Shoot on the move: turret and table distance lead by the robot's speed. Replaces SOTMConfig.aimTurret / adjustShooterRPS while this runs. */
    public static boolean SOTM_ON = false;
    // Typed target: used at the distance you are standing at, live, in either mode. 0 = off (table / manual).
    // The normal RPS / hood buttons step it while it is set; L-stick click or R-stick click clears both back to 0.
    public static double TYPED_RPS = 0;
    public static double TYPED_HOOD = 0;
    // Set from SETUP / 0 at init
    public static boolean LUT_MODE = true; // same as the R-stick click
    public static double RPS_TRIM = 0; // LUT mode: added to the table
    public static double HOOD_TRIM = 0;
    public static double MANUAL_RPS = 38; // manual mode's target; in LUT mode it follows the current target, so switching holds it
    public static double MANUAL_HOOD = ShooterConfig.MIN_HOOD;
    public static Steps STEPS = new Steps();
    public static Setup SETUP = new Setup();
    public static Shot SHOT = new Shot();
    // ShooterConfig's values when SHOT last copied them: a tuner that changed them since then wins over the old SHOT values
    private static double lastConfigKp = ShooterConfig.kp, lastConfigVoltageExponent = ShooterConfig.VOLTAGE_COMP_EXPONENT,
            lastConfigDefaultVoltage = ShooterInterpolationConfig.DEFAULT_VOLTAGE;

    /** What one button press changes. One collapsible group on Dashboard. */
    public static class Steps {
        public double LUT_RPS = 0.5;
        public double LUT_RPS_FINE = 0.1;
        public double LUT_HOOD = 0.002;
        public double LUT_HOOD_FINE = 0.0005;
        public double MANUAL_RPS = 2;
        public double MANUAL_RPS_FINE = 0.5;
        public double MANUAL_HOOD = 0.005;
        public double MANUAL_HOOD_FINE = 0.001;
        // Degrees, not mm along the Cell: a mm shift is seen edge-on from a corner, so it ran out of turret there.
        public double TURRET_DEG = 0.5;
        public double FEED_POWER = 0.1;
    }

    /**
     * Shot timing, feed and flywheel tuning, live. While this OpMode runs these replace the IntakeConfig / ShooterConfig values named
     * below (edits to those boxes are overwritten); Stop puts those back, so TeleOp and autos never see them. Typed values
     * stay here until the app restarts: copy good ones into the config by hand. One collapsible group on Dashboard.
     */
    public static class Shot {
        public double SHOOT_TIME_MS = IntakeConfig.shootTimeMS; // how long the intake feeds once the stopper is open; from the next LB on
        public double FEED_POWER = IntakeConfig.SHOT_FEED_POWER; // feed motor power, 1 = full, LT + Y / X; kept in 0.05..1
        public double SHOOTER_STABLE_MS = ShooterConfig.timeToStabilize; // flywheel must hold its RPS this long first
        public double SHOOTER_WAIT_MAX_MS = ShooterConfig.SHOOTER_READY_TIMEOUT_MS; // shoots anyway if it isn't ready by then
        public double SHOOTER_KP = ShooterConfig.kp; // flywheel power per RPS of error
        public double VOLTAGE_EXPONENT = ShooterConfig.VOLTAGE_COMP_EXPONENT; // power *= (DEFAULT_VOLTAGE / battery) ^ this; 0 = off
        public double DEFAULT_VOLTAGE = ShooterInterpolationConfig.DEFAULT_VOLTAGE; // the battery voltage kS, kV and kP are for; higher = more power. Kept in 8..16

        private void apply() {
            IntakeConfig.shootTimeMS = Math.max(0, SHOOT_TIME_MS);
            FEED_POWER = MathFunctions.clamp(FEED_POWER, 0.05, 1); // 0 would switch shots back to RPS control
            IntakeConfig.SHOT_FEED_POWER = FEED_POWER;
            ShooterConfig.timeToStabilize = SHOOTER_STABLE_MS;
            ShooterConfig.SHOOTER_READY_TIMEOUT_MS = SHOOTER_WAIT_MAX_MS;
            ShooterConfig.kp = SHOOTER_KP;
            ShooterConfig.VOLTAGE_COMP_EXPONENT = VOLTAGE_EXPONENT;
            DEFAULT_VOLTAGE = MathFunctions.clamp(DEFAULT_VOLTAGE, 8, 16); // 0 would turn the flywheel off
            ShooterInterpolationConfig.DEFAULT_VOLTAGE = DEFAULT_VOLTAGE;
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "shootTimeMs=%.0f feedPower=%.2f shooterStableMs=%.0f shooterWaitMaxMs=%.0f kp=%.6f voltageExp=%.3f defaultVoltage=%.2f",
                    SHOOT_TIME_MS, FEED_POWER, SHOOTER_STABLE_MS, SHOOTER_WAIT_MAX_MS,
                    SHOOTER_KP, VOLTAGE_EXPONENT, DEFAULT_VOLTAGE);
        }
    }

    /** Set before a run. START_* are read at init, the intake ones live. One collapsible group on Dashboard. */
    public static class Setup {
        public boolean START_LUT_MODE = true; // manual 0.25 hood shot low into the HIVE bottom everywhere (2026-11-28)
        public double START_RPS = 38;
        public double START_HOOD = ShooterConfig.MIN_HOOD; // LUT mode / dpad take over after PLAY, clamped to MIN_HOOD..MAX_HOOD
        public double INTAKE_POWER = 1.0; // RT motor power
    }

    // Not on Dashboard
    private static final int MAX_MADE = 4; // made-count ceiling (intake holds 4)
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double FLOWER_STICK_DEADBAND = 0.05; // same as TeleOp
    private static final long TURRET_LOG_MS = 250;
    private static final long SHOOTER_LOG_MS = 100; // faster than the turret: shows the RPS dip during a feed
    private static final long CONFIG_PUSH_MS = 1000; // how often the loop refreshes the Dashboard boxes; each push sends every @Config value
    static final int SCREEN_WIDTH = 44; // monospace columns, same as CompareOdometryTest
    // static: the choice survives a restart of the OpMode
    private static boolean showControls = true; // GP2 X toggles
    private static boolean showDetails = false; // GP1 Start / GP2 Y toggles

    /** Columns of one shot, shared by RPSPredictionData and ShotLog. */
    private static final String SHOT_COLUMNS = "CurrentRPS,CurrentPower,CurrentVoltage,HoodPosition,DistanceToTargetMM,TargetX,TargetY,"
            + "TurretOffsetDeg,AimX,AimY,BearingDeg,FeedRPS,TargetRPS,FeedRpsComp,TransferTimedOut,"
            + "LutMode,LutRPS,LutHood,RpsTrim,HoodTrim,RobotX,RobotY,HeadingDeg,TurretDeg,"
            + "Cell,PivotX,PivotY,AimDistMM,FieldAngleToCenterDeg,FieldAngleToAimDeg,AimAngleOffsetDeg,LateralAimMm,"
            + "TurretWantDeg,TurretDeltaDeg,TurretClamped,TurretAligned,TurretMoving,VelX,VelY,VelTheta,HiveUpCell,"
            + "TableOffsetDeg,Kf,Kp,VoltageExp,SotmK,BallsLoaded,Made,MissLeft,MissRight,MissHigh,MissShort";

    private KFileWriter eventWriter;
    private TelemetryPacket packet; // this loop's Dashboard packet

    /** One row on the Driver Station and in Dashboard's Telemetry view, cut to the screen width so it never wraps. */
    private void line(String text) {
        String row = text.length() > SCREEN_WIDTH ? text.substring(0, SCREEN_WIDTH) : text;
        telemetry.addLine(row);
        packet.addLine("<code>" + row.replace(' ', '\u00A0') + "</code>"); // Dashboard shows HTML, which would collapse the padding
    }

    /** A row whose label always takes the same 9 columns. */
    private void data(String label, String format, Object... args) {
        line(String.format(Locale.US, "%-9s", label) + String.format(Locale.US, format, args));
    }

    /** A Dashboard graph number. Dashboard prints these too, so the decimals are fixed; the graph reads the text fine. */
    private void graph(String key, double value) {
        packet.put(key, String.format(Locale.US, "%.4f", value));
    }

    /**
     * The number in exactly the columns its format reserves ("%6.2f" = 6), so nothing after it moves. NaN / infinite shows
     * as "--", a number too big for its columns as "####".
     */
    static String fixed(String format, double value) {
        int width = String.format(Locale.US, format, 0.0).length();
        String text = Double.isNaN(value) || Double.isInfinite(value) ? "--" : String.format(Locale.US, format, value);
        return text.length() > width ? "##########".substring(0, width) : String.format(Locale.US, "%" + width + "s", text);
    }

    static double round(double value, int decimals) {
        double scale = Math.pow(10, decimals);
        return Math.round(value * scale) / scale;
    }

    /** 0.0005 instead of 5.0E-4. */
    private static String num(double value) {
        return new java.text.DecimalFormat("0.####").format(value);
    }

    /** Button list, built on demand so it shows the current step sizes. Same number of rows in both modes. */
    static String[] controls(boolean lutMode) {
        double rps = lutMode ? STEPS.LUT_RPS : STEPS.MANUAL_RPS, rpsFine = lutMode ? STEPS.LUT_RPS_FINE : STEPS.MANUAL_RPS_FINE;
        double hood = lutMode ? STEPS.LUT_HOOD : STEPS.MANUAL_HOOD, hoodFine = lutMode ? STEPS.LUT_HOOD_FINE : STEPS.MANUAL_HOOD_FINE;
        return new String[]{
                "---------------- CONTROLS ------------------",
                "Shoot    LB shoot/cancel  X shooter on/off",
                "Intake   RT hold",
                "Made     LT+RB +1   LT+Back -1",
                "Missed   LT+dpad U high  D low",
                "         GP2 dpad L/R/U/D  GP2 B clear",
                "Save     next LB, or Y now",
                "RPS      dpad U/D " + num(rps) + "   A/B " + num(rpsFine),
                "Hood     dpad R/L " + num(hood) + "   LT+A/B " + num(hoodFine),
                "Turret   LT+dpad L/R " + num(STEPS.TURRET_DEG) + "   LT+R-stick 0",
                "Mode     R-stick LUT/manual  L-stick reset",
                "Rezero   RB near corner   Back TwoTip start",
                "Feed     LT+Y/X " + num(STEPS.FEED_POWER) + " pwr   LT+L-stick flower",
                "Screen   Start details   GP2 X controls",
        };
    }

    private void showControls(boolean lutMode) {
        for (String row : controls(lutMode)) {
            line(row);
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE); // columns line up on the Driver Station
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        // Before anything that moves a servo (intake pivots, turret), same as the autos: this calibrates the OctoQuad gyro, and
        // calibrating while the robot shakes leaves the heading turning on its own (5.6 deg/min on 2026-12-24).
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule,
                new Position(TwoTipSoloAuto.ROBOT_START_POS)); // always the TwoTip start, same as the Back rezero
        Shooter shooter = new Shooter(opModeUtilities);
        ShooterInterpolationDataLookup tofLut = new ShooterInterpolationDataLookup(); // tof column for the paste-ready row
        PIDFController pidf = shooter.getShooterMotor().getPIDFController();
        Intake intake = new Intake(opModeUtilities); // same as TeleOp: both sides + the flower (flowerPivot) on ModuleConfig.FLOWER_SIDE
        FlowerMech flower = intake.getFlower();
        Stopper stopper = new Stopper(opModeUtilities);
        Turret turret = Turret.getInstance(opModeUtilities);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        turret.setAngleDeg(turret.getAngleDeg()); // both servos hold where the last OpMode left them (0 on a fresh start), even with TURRET_MOVES off
        FieldOrientedDriveAction driveAction = new FieldOrientedDriveAction(driveTrain, imuModule);

        TurretConfig.TURRET_OFFSET_DEG = TURRET_OFFSET_DEG;
        if (ShooterConfig.kp != lastConfigKp) {
            SHOT.SHOOTER_KP = lastConfigKp = ShooterConfig.kp;
        }
        if (ShooterConfig.VOLTAGE_COMP_EXPONENT != lastConfigVoltageExponent) {
            SHOT.VOLTAGE_EXPONENT = lastConfigVoltageExponent = ShooterConfig.VOLTAGE_COMP_EXPONENT;
        }
        if (ShooterInterpolationConfig.DEFAULT_VOLTAGE != lastConfigDefaultVoltage) {
            SHOT.DEFAULT_VOLTAGE = lastConfigDefaultVoltage = ShooterInterpolationConfig.DEFAULT_VOLTAGE;
        }
        boolean sotmAimAtStart = SOTMConfig.aimTurret, sotmRpsAtStart = SOTMConfig.adjustShooterRPS; // put back at Stop
        SOTMConfig.aimTurret = SOTMConfig.adjustShooterRPS = false; // until the loop switches it on
        SOTM sotm = new SOTM(opModeUtilities);
        Shot configAtStart = new Shot(); // the robot's own values, put back at Stop
        double feedPowerAtStart = IntakeConfig.SHOT_FEED_POWER; // apply() clamps, so this one is put back as it was
        SHOT.apply();
        String lastShotSettings = SHOT.toString();
        turretAutoAlignTeleOp = new TurretAutoAlign(opModeUtilities, turret); // follows SharedData.getTargetPoint(); updateActions() ticks it
        turretAutoAlignTeleOp.setTurretRunMode(turretRunMode());
        turretAutoAlignTeleOp.setToleranceDeg(TURRET_TOLERANCE_DEG);
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        flower.getServo().setPosition(FlowerMech.UP_POS); // start up: the interlock only lets it down once its intake side is down
        eventWriter = new KFileWriter("RPSPredictionEvents", opModeUtilities);
        eventWriter.writeLine("TimeMs,Event");
        logEvent(String.format("event=config turretOffsetDeg=%.2f tableOffsetOn=%b turretToleranceDeg=%.2f kf=%.5f kp=%.4f voltageExp=%.3f stabilizeMs=%.0f",
                TURRET_OFFSET_DEG, TurretAimingOffsetConfig.ENABLED, TURRET_TOLERANCE_DEG, ShooterConfig.kV, ShooterConfig.kp, ShooterConfig.VOLTAGE_COMP_EXPONENT,
                (double) ShooterConfig.timeToStabilize));
        logEvent(String.format("event=turretConfig degPerServoDeg=%.4f servoRangeDeg=%.1f zeroPos=%.3f dir=%d limitsDeg=%.1f..%.1f pivot=%s startPose=%s",
                TurretConfig.TURRET_DEG_PER_SERVO_DEG, TurretConfig.SERVO_RANGE_DEG, TurretConfig.SERVO_ZERO_POS,
                TurretConfig.SERVO_DIRECTION, TurretConfig.MIN_TURRET_DEG, TurretConfig.MAX_TURRET_DEG, TurretConfig.ROBOT_REL_TURRET_POINT,
                SharedData.getOdometryWheelIMUPosition()));
        logEvent("event=shotSettings " + lastShotSettings);
        long lastTurretLogMs = 0;
        long lastShooterLogMs = 0;
        long lastConfigPushMs = 0;

        KFileWriter fileWriter = new KFileWriter("RPSPredictionData", opModeUtilities);
        fileWriter.writeLine(SHOT_COLUMNS);
        flush(fileWriter);
        KFileWriter lutRowWriter = new KFileWriter("LUTRows", opModeUtilities);
        lutRowWriter.writeLine("// paste into ShooterInterpolationConfig.shooterData (distanceMM, rps, hood, tofMS); keep sorted by distance. tofMS is the current table value: replace it with the slow-mo measurement");
        flush(lutRowWriter);
        // Every shot, automatically (no Y): one line when it ends, one per LT + RB / Back mark (the last line per n wins).
        // Survives logcat rotation, unlike the KLog lines.
        KFileWriter shotLogWriter = new KFileWriter("ShotLog", opModeUtilities);
        shotLogWriter.writeLine("n,event,ShooterTimedOut," + SHOT_COLUMNS + ",LutRow");
        flush(shotLogWriter);
        boolean lastShooterTimedOut = false;

        double targetRPS = SETUP.START_RPS;
        double hoodPosition = SETUP.START_HOOD;
        shooter.getHood().setPosition(hoodPosition);
        // ShootAllAction needs a ShooterRun; updateActions() ticks it (KOpMode.shooterRun). STOP until X turns it on.
        ShooterRun rpsLoop = new ShooterRun(opModeUtilities, shooter, 0, hoodPosition);
        rpsLoop.stop();
        shooterRun = rpsLoop;
        Point hiveTarget = null;
        String lastShot = null; // complete row, ready for Y
        String pendingShot = null; // row of the shot being fed: TransferTimedOut is added when the shot ends
        boolean lastTransferTimedOut = false;
        boolean flowerDown = false;
        String message = "";
        boolean shooterOn = false;
        ShootAllAction shot = null;
        boolean wasShooting = false;
        // LUT tune mode
        boolean lutMode = SETUP.START_LUT_MODE;
        LUT_MODE = lutMode;
        RPS_TRIM = 0;
        HOOD_TRIM = 0;
        MANUAL_RPS = targetRPS;
        MANUAL_HOOD = hoodPosition;
        dashboard.updateConfig();
        double lastTypedRps = 0, lastTypedHood = 0, lastRpsTrim = 0, lastHoodTrim = 0; // to log Dashboard edits
        // snapshot at LB: what the shot was fired with (the live values keep tracking the LUT during the shot)
        double shotTargetRPS = 0, shotHood = 0, shotLutRPS = 0, shotLutHood = 0, shotRpsTrim = 0, shotHoodTrim = 0;
        boolean shotLutMode = false;
        int shotBallsLoaded = 0; // Intake.getBallCount() at LB (beam breaks; 0 if they aren't publishing)
        String pendingLutCols = null; // LUT columns of the shot being fed
        String lastLutRow = null; // paste-ready shooterData row for lastShot
        int madeCount = -1; // balls of lastShot that went in, set with LT + RB / Back; -1 = not marked
        int missLeft = 0, missRight = 0, missHigh = 0, missShort = 0; // GP2 dpad marks for lastShot (driver's view)
        String pendingAimCols = null; // aim columns of the shot being fed
        int shotNumber = 0; // n= in event=shotDone / shotMarked, ties a mark to its shot
        boolean lastSaved = true; // lastShot is in the CSV; false = saved on the next LB (or Stop)

        packet = new TelemetryPacket();
        line("> Press PLAY to start");
        showControls(lutMode);
        telemetry.update();
        dashboard.sendTelemetryPacket(packet);
        waitForStart();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            hiveTarget = SharedData.getTargetPoint();
            SharedData.setSOTMActiveGoal(hiveTarget == ShooterConfig.TARGET_POINT_1 ? 0 : 1);
            SOTMConfig.aimTurret = SOTMConfig.adjustShooterRPS = SOTM_ON;
            if (SOTMConfig.aimTurret && !sotm.isRunning()) { // same as TeleOp: the thread ends itself when switched off
                OpModeUtilities.runSOTMExecutorService(sotmExecutorService, sotm);
            }
            double distanceMM = ShooterRun.getDistanceToTargetFromCurrentPos(hiveTarget); // turret pivot to Cell, same call that reads the table
            turretAutoAlignTeleOp.setTargetPoint(hiveTarget); // the Cell center: TurretAutoAlign aims at it + trim
            boolean ltHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean rightBumper = kGamePad1.isRightBumperFirstPressed();
            boolean backButton = kGamePad1.isBackButtonFirstPressed();
            // Read each once per loop: FirstPressed clears itself. LT held = the dpad marks high/low (up/down) or trims the
            // turret (left/right), A/B step the hood finely and Y/X step the feed power; their normal jobs are off.
            boolean trimTurret = ltHeld;
            boolean dpadUp = kGamePad1.isDpadUpFirstPressed();
            boolean dpadDown = kGamePad1.isDpadDownFirstPressed();
            boolean dpadLeft = kGamePad1.isDpadLeftFirstPressed();
            boolean dpadRight = kGamePad1.isDpadRightFirstPressed();
            boolean buttonA = kGamePad1.isButtonAFirstPressed();
            boolean buttonB = kGamePad1.isButtonBFirstPressed();
            boolean buttonX = kGamePad1.isButtonXFirstPressed();
            boolean buttonY = kGamePad1.isButtonYFirstPressed();
            boolean rightStickClick = kGamePad1.isRightStickButtonFirstPressed();
            boolean toggleLut = rightStickClick && !ltHeld; // LT + right stick click resets the aim spot instead
            boolean leftStickClick = kGamePad1.isLeftStickButtonFirstPressed();
            boolean resetTrim = leftStickClick && !ltHeld; // LT + left stick click toggles the flower instead
            if (kGamePad1.isStartButtonFirstPressed() | kGamePad2.isButtonYFirstPressed()) { // | not ||: read both, FirstPressed clears itself
                showDetails = !showDetails;
            }
            if (kGamePad2.isButtonXFirstPressed()) {
                showControls = !showControls;
            }
            boolean markChanged = false;
            // LT + RB / Back: mark how many balls of the last shot went in (made). Without LT they rezero.
            if (ltHeld && (rightBumper || backButton)) {
                if (isPending(shot)) {
                    message = "Shot running: mark it after it ends";
                } else if (lastShot == null) {
                    message = "No shot to mark: shoot with LB first";
                } else {
                    if (rightBumper) {
                        madeCount = madeCount < 0 ? 1 : Math.min(MAX_MADE, madeCount + 1);
                    } else {
                        madeCount = madeCount < 0 ? 0 : Math.max(0, madeCount - 1);
                    }
                    message = "Marked " + madeCount + " made";
                    markChanged = true;
                }
            }
            // GP2 dpad: which way the missed balls of the last shot went (driver's view facing the Cell); GP2 B clears.
            // GP1 LT + dpad up / down: same high / low (short) marks, without a second driver.
            boolean m2Left = kGamePad2.isDpadLeftFirstPressed(), m2Right = kGamePad2.isDpadRightFirstPressed();
            boolean m2Up = kGamePad2.isDpadUpFirstPressed() || (ltHeld && dpadUp);
            boolean m2Down = kGamePad2.isDpadDownFirstPressed() || (ltHeld && dpadDown);
            boolean m2Clear = kGamePad2.isButtonBFirstPressed();
            if (m2Left || m2Right || m2Up || m2Down || m2Clear) {
                if (isPending(shot)) {
                    message = "Shot running: mark it after it ends";
                } else if (lastShot == null) {
                    message = "No shot to mark: shoot with LB first";
                } else {
                    if (m2Left) missLeft++;
                    if (m2Right) missRight++;
                    if (m2Up) missHigh++;
                    if (m2Down) missShort++;
                    if (m2Clear) missLeft = missRight = missHigh = missShort = 0;
                    message = m2Clear ? "Misses cleared" : "Miss marked";
                    markChanged = true;
                }
            }
            if (markChanged) {
                lastSaved = false; // marked after a Y save: saved again (the later CSV row of a duplicate wins)
                int n = shotNumber;
                String row = shotRow(lastShot, shotBallsLoaded, madeCount, missLeft, missRight, missHigh, missShort); // the latest shotMarked per n wins
                logEvent("event=shotMarked n=" + n + " row=" + row);
                shotLogWriter.writeLine(n + ",marked," + (lastShooterTimedOut ? 1 : 0) + "," + row + ",\"" + lastLutRow + "\"");
                flush(shotLogWriter);
            }
            if (!ltHeld && rightBumper) {
                setLastZeroAction(new ResetOdometryToPos(new Position(FieldConfig.CORNER_ZERO_POSITION))); // updateActions() applies it
                message = "Rezeroed: near corner";
                logEvent("event=rezero from=" + SharedData.getOdometryWheelIMUPosition() + " to=" + FieldConfig.CORNER_ZERO_POSITION);
            }
            if (!ltHeld && backButton) {
                setLastZeroAction(new ResetOdometryToPos(new Position(TwoTipSoloAuto.ROBOT_START_POS)));
                message = "Rezeroed: TwoTip start";
                logEvent("event=rezero from=" + SharedData.getOdometryWheelIMUPosition() + " to=" + TwoTipSoloAuto.ROBOT_START_POS);
            }
            // Flower: GP1 LT + left stick click toggles down/up; GP2 left stick like TeleOp (up = down, down = up).
            // Interlock (same as TeleOp): down only while the flower's intake side is down (hold RT to lower the intake).
            flowerDown = flower.getServo().getTargetPosition() == FlowerMech.DOWN_POS; // follows an intake raise that lifted it
            double flowerStick = -gamepad2.left_stick_y;
            Boolean flowerWantDown = null;
            if (ltHeld && leftStickClick) {
                flowerWantDown = !flowerDown;
            } else if (flowerStick > FLOWER_STICK_DEADBAND) {
                flowerWantDown = true;
            } else if (flowerStick < -FLOWER_STICK_DEADBAND) {
                flowerWantDown = false;
            }
            if (flowerWantDown != null && flowerWantDown != flowerDown) {
                if (flowerWantDown && !intake.getModule(ModuleConfig.FLOWER_SIDE).isDown()) {
                    if (ltHeld && leftStickClick) {
                        message = "Flower blocked: hold RT to lower intake";
                        logEvent("event=flowerRefused reason=intakeSideNotDown");
                    }
                } else {
                    flowerDown = flowerWantDown;
                    flower.getServo().setTargetPosition(flowerDown ? FlowerMech.DOWN_POS : FlowerMech.UP_POS);
                    logEvent("event=flowerSet down=" + flowerDown + " pos=" + (flowerDown ? FlowerMech.DOWN_POS : FlowerMech.UP_POS));
                }
            }
            IShooterPredictor.ShooterParams lut = shooter.getPrediction(distanceMM); // same table + offsets TeleOp uses
            if (toggleLut || LUT_MODE != lutMode) { // button or a Dashboard edit
                lutMode = !lutMode;
                LUT_MODE = lutMode;
                TYPED_RPS = 0;
                TYPED_HOOD = 0;
                if (lutMode) {
                    RPS_TRIM = 0;
                    HOOD_TRIM = 0;
                    message = "LUT mode: following table, trims 0";
                } else {
                    message = "Manual mode: holding the last target";
                }
                logEvent(String.format("event=lutModeToggle on=%b distanceMm=%.0f lutRps=%.2f lutHood=%.4f",
                        lutMode, distanceMM, lut.shooterRPS, lut.hoodPosition));
            }
            if (trimTurret && dpadLeft) {
                TURRET_OFFSET_DEG -= STEPS.TURRET_DEG;
            }
            if (trimTurret && dpadRight) {
                TURRET_OFFSET_DEG += STEPS.TURRET_DEG;
            }
            if (ltHeld && rightStickClick) {
                TURRET_OFFSET_DEG = 0;
            }
            TURRET_OFFSET_DEG = round(TURRET_OFFSET_DEG, 2);
            if (TurretConfig.TURRET_OFFSET_DEG != TURRET_OFFSET_DEG) { // buttons or a Dashboard edit
                TurretConfig.TURRET_OFFSET_DEG = TURRET_OFFSET_DEG;
                logEvent(String.format("event=turretOffsetSet offsetDeg=%.2f bearingDeg=%.1f", TURRET_OFFSET_DEG,
                        bearingDeg(hiveTarget, SharedData.getOdometryWheelIMUPosition())));
            }
            turretAutoAlignTeleOp.setToleranceDeg(TURRET_TOLERANCE_DEG);
            if (!isPending(shot)) { // a running shot owns the mode
                turretAutoAlignTeleOp.setTurretRunMode(turretRunMode()); // TURRET_MOVES edits apply live
            }
            if (trimTurret && (buttonX || buttonY)) {
                int up = buttonY ? 1 : -1;
                SHOT.FEED_POWER = Math.min(1, Math.max(STEPS.FEED_POWER, round(SHOT.FEED_POWER + up * STEPS.FEED_POWER, 2)));
            }
            SHOT.apply();
            if (!SHOT.toString().equals(lastShotSettings)) { // buttons or a Dashboard edit
                lastShotSettings = SHOT.toString();
                logEvent("event=shotSettings " + lastShotSettings);
            }
            driveAction.move(gamepad1);
            updateActions();

            long nowMs = System.currentTimeMillis();
            if (nowMs - lastTurretLogMs >= TURRET_LOG_MS) {
                lastTurretLogMs = nowMs;
                Position pose = SharedData.getOdometryWheelIMUPosition();
                Point launcher = Turret.launcherPoint(pose);
                Point target = turretAutoAlignTeleOp.getTargetPoint();
                double fieldAimDeg = Math.toDegrees(Math.atan2(target.getY() - launcher.getY(), target.getX() - launcher.getX()));
                logEvent(String.format("event=turret x=%.0f y=%.0f headingDeg=%.1f target=(%.0f,%.0f) fieldAimDeg=%.1f wantDeg=%.1f turretDeg=%.1f servoPos=%.4f clamped=%b moving=%b aligned=%b",
                        pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()), target.getX(), target.getY(), fieldAimDeg,
                        Math.toDegrees(turretAutoAlignTeleOp.getTargetAngleRad()), turret.getAngleDeg(),
                        Turret.servoPosFromTurretDeg(turret.getAngleDeg()), turret.isClamped(), turret.isMoving(),
                        turretAutoAlignTeleOp.isWithinRange()));
                // Raw headings, all + = clockwise, each from its own zero: compare how much each one CHANGES. imu = OctoQuad gyro
                // (what the pose uses), pod = the two parallel wheels, hub = Control Hub IMU. imu moving alone = gyro drift.
                RawSensors.OctoImu octoImu = SharedData.getOctoImu();
                RawSensors.PodCounts pods = SharedData.getPodCounts();
                logEvent(String.format("event=rawHeading poseDeg=%.2f imuDeg=%.2f imuRateDegS=%.3f imuValid=%b podDeg=%.2f podX=%d podX2=%d podY=%d podValid=%b hubDeg=%.2f",
                        Math.toDegrees(pose.getTheta()), -Math.toDegrees(octoImu.headingRad), -Math.toDegrees(octoImu.turnRateRadS), octoImu.valid,
                        OctoConfig.monitorHeadingDeg(pods.x, pods.x2), pods.x, pods.x2, pods.y, pods.valid,
                        -imuModule.getIMU().getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)));
            }

            // Buttons to steps: dpad up/down + A/B = RPS, dpad right/left + LT+A/B = hood
            double rpsStep = 0, hoodStep = 0;
            int fine = (buttonA ? 1 : 0) - (buttonB ? 1 : 0);
            if (trimTurret) {
                hoodStep = fine * (lutMode ? STEPS.LUT_HOOD_FINE : STEPS.MANUAL_HOOD_FINE);
            } else {
                rpsStep = ((dpadUp ? 1 : 0) - (dpadDown ? 1 : 0)) * (lutMode ? STEPS.LUT_RPS : STEPS.MANUAL_RPS)
                        + fine * (lutMode ? STEPS.LUT_RPS_FINE : STEPS.MANUAL_RPS_FINE);
                hoodStep = ((dpadRight ? 1 : 0) - (dpadLeft ? 1 : 0)) * (lutMode ? STEPS.LUT_HOOD : STEPS.MANUAL_HOOD);
            }
            if (resetTrim) {
                RPS_TRIM = 0;
                HOOD_TRIM = 0;
                TYPED_RPS = 0;
                TYPED_HOOD = 0;
            }
            // Typed value wins, else LUT + trim, else the manual target. Rounding removes float drift from the steps.
            if (rpsStep != 0 && TYPED_RPS > 0) {
                TYPED_RPS = Math.max(1, round(TYPED_RPS + rpsStep, 2)); // never steps down to 0 = off
            } else if (rpsStep != 0 && lutMode) {
                RPS_TRIM = round(RPS_TRIM + rpsStep, 2);
            } else if (rpsStep != 0) {
                MANUAL_RPS = round(MANUAL_RPS + rpsStep, 2);
            }
            if (hoodStep != 0 && TYPED_HOOD > 0) {
                TYPED_HOOD = MathFunctions.clamp(round(TYPED_HOOD + hoodStep, 4),
                        ShooterConfig.MIN_HOOD, ShooterConfig.MAX_HOOD);
            } else if (hoodStep != 0 && lutMode) {
                // stops at the hood limits, so the trim never counts past where the hood can go
                HOOD_TRIM = round(MathFunctions.clamp(lut.hoodPosition + HOOD_TRIM + hoodStep,
                        ShooterConfig.MIN_HOOD, ShooterConfig.MAX_HOOD) - lut.hoodPosition, 4);
            } else if (hoodStep != 0) {
                MANUAL_HOOD = round(MANUAL_HOOD + hoodStep, 4);
            }
            // read once: Dashboard writes them from its own thread
            double typedRps = TYPED_RPS, typedHood = TYPED_HOOD, rpsTrim = RPS_TRIM, hoodTrim = HOOD_TRIM;
            double manualRps = MANUAL_RPS, manualHood = MANUAL_HOOD;
            boolean manualEdited = !lutMode && (manualRps != targetRPS || manualHood != hoodPosition); // they match after every loop
            // Rounded like the CSV: the row, the screen and the Dashboard boxes all show exactly what the shooter was told.
            targetRPS = MathFunctions.clamp(round(typedRps > 0 ? typedRps : lutMode ? lut.shooterRPS + rpsTrim : manualRps, 2),
                    0, ShooterInterpolationConfig.MAX_RPS);
            hoodPosition = MathFunctions.clamp(round(typedHood > 0 ? typedHood : lutMode ? lut.hoodPosition + hoodTrim : manualHood, 4),
                    ShooterConfig.MIN_HOOD, ShooterConfig.MAX_HOOD);
            if (manualRps != targetRPS) MANUAL_RPS = targetRPS; // clamped, or following the table / typed value
            if (manualHood != hoodPosition) MANUAL_HOOD = hoodPosition;
            if (rpsStep != 0 || hoodStep != 0 || resetTrim || manualEdited || typedRps != lastTypedRps || typedHood != lastTypedHood
                    || rpsTrim != lastRpsTrim || hoodTrim != lastHoodTrim) {
                lastRpsTrim = rpsTrim;
                lastHoodTrim = hoodTrim;
                lastTypedRps = typedRps;
                lastTypedHood = typedHood;
                logEvent(String.format("event=targetSet distanceMm=%.0f targetRps=%.2f hood=%.4f lutMode=%b typedRps=%.2f typedHood=%.4f lutRps=%.2f rpsTrim=%.2f lutHood=%.4f hoodTrim=%.4f",
                        distanceMM, targetRPS, hoodPosition, lutMode, typedRps, typedHood, lut.shooterRPS, rpsTrim, lut.hoodPosition, hoodTrim));
            }
            if (!trimTurret && buttonX) {
                shooterOn = !shooterOn;
                if (!shooterOn && isPending(shot)) {
                    shot = cancelShot(shot, stopper, intake);
                    message = "Shot cancelled: shooter off";
                }
                logEvent("event=shooterToggle on=" + shooterOn);
            }

            if (!shooterOn) {
                shooter.getHood().setPosition(hoodPosition); // when on, ShooterRun drives the hood (with its RPS compensation)
            }

            boolean shooting = isPending(shot);
            // Record the row the moment the stopper starts opening: shooter and turret were ready.
            if (shooting && pendingShot == null && shot.getOpenStopper().getHasStarted()) {
                shotHood = shooter.getHoodPosition(); // what the servo was really sent, not what was asked for
                if (SOTM.isActive()) { // the target kept following the robot since LB
                    shotTargetRPS = targetRPS;
                    shotLutRPS = lut.shooterRPS;
                    shotLutHood = lut.hoodPosition;
                }
                Position shotPose = SharedData.getOdometryWheelIMUPosition();
                double tableOffsetDeg = TurretAutoAlign.bearingTurretOffsetDeg(hiveTarget, shotPose.toPoint());
                Point aim = TurretAutoAlign.offsetTargetPoint(hiveTarget, shotPose, TurretConfig.TURRET_OFFSET_DEG + tableOffsetDeg);
                pendingShot = String.format("%.2f,%.3f,%.2f,%.4f,%.2f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,0,%.2f,0", // FeedRPS 0 = fixed power; FeedRpsComp 0
                        shooter.getRPS(), shooter.getShooterMotor().getPower(), getBatteryVoltage(), shotHood, distanceMM,
                        hiveTarget.getX(), hiveTarget.getY(), TurretConfig.TURRET_OFFSET_DEG, aim.getX(), aim.getY(),
                        bearingDeg(hiveTarget, shotPose), shotTargetRPS);
                Position pose = SharedData.getOdometryWheelIMUPosition(); // pose + turret: separate odometry drift from turret calibration on aim misses
                pendingLutCols = String.format("%d,%.2f,%.4f,%.2f,%.4f,%.0f,%.0f,%.1f,%.1f", shotLutMode ? 1 : 0, shotLutRPS, shotLutHood, shotRpsTrim, shotHoodTrim,
                        pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()), turretAutoAlignTeleOp.getTurret().getAngleDeg());
                // shooterData row that reproduces this shot: Shooter.getPrediction adds these offsets back on
                lastLutRow = String.format("%.0f, %.2f, %.4f, %.0f,", distanceMM,
                        shotTargetRPS - ShooterInterpolationConfig.rpsOffset,
                        shotHood - ShooterInterpolationConfig.hoodOffset - ShooterInterpolationConfig.HOOD_INIT_OFFSET,
                        tofLut.timeOfFlightMS(distanceMM));
                pendingAimCols = aimColumns(hiveTarget, aim, shotPose, turretAutoAlignTeleOp, turret)
                        + String.format(",%.2f,%.5f,%.4f,%.3f,%.2f", tableOffsetDeg, ShooterConfig.kV, ShooterConfig.kp,
                                ShooterConfig.VOLTAGE_COMP_EXPONENT, SOTM.isActive() ? SOTMConfig.K : 0);
                String s = pendingShot + " lut=" + pendingLutCols + " aim=" + pendingAimCols;
                logEvent("event=shotRecorded row=" + s);
            }
            if (wasShooting && !shooting) {
                if (pendingShot == null) {
                    message = "Not fed: not ready in time, no row";
                    logEvent("event=shotAborted");
                } else {
                    boolean transferTimedOut = shot.intakeTimedOut();
                    lastShot = pendingShot + "," + (transferTimedOut ? 1 : 0) + "," + pendingLutCols + "," + pendingAimCols;
                    lastSaved = false;
                    message = "Shot done: mark it, then LB again";
                    pendingShot = null;
                    pendingLutCols = null;
                    pendingAimCols = null;
                    lastTransferTimedOut = transferTimedOut;
                    shotNumber++;
                    // Every shot goes to KLog, no Y needed: same columns as the CSV, Made=-1 until marked (event=shotMarked)
                    String row = lastShot + "," + shotBallsLoaded + ",-1,0,0,0,0";
                    int n = shotNumber;
                    String lr = lastLutRow;
                    lastShooterTimedOut = shot.getShooterReady().timedOut(); // fired after SHOOTER_READY_TIMEOUT_MS: suspect row
                    boolean sto = lastShooterTimedOut;
                    logEvent("event=shotDone n=" + n + " shooterTimedOut=" + sto + " transferTimedOut=" + transferTimedOut + " row=" + row + " lutRow=" + lr);
                    shotLogWriter.writeLine(n + ",done," + (sto ? 1 : 0) + "," + row + ",\"" + lr + "\"");
                    flush(shotLogWriter);
                }
                turretAutoAlignTeleOp.setTurretRunMode(turretRunMode()); // ShootAllAction stops it once the stopper opens
            }
            wasShooting = shooting;

            if (kGamePad1.isLeftBumperFirstPressed()) {
                if (shooting) {
                    shot = cancelShot(shot, stopper, intake);
                    shooting = false;
                    wasShooting = false;
                    message = "Shot cancelled";
                } else if (!shooterOn) {
                    message = "Shooter is off: press X first";
                } else {
                    if (lastShot != null && !lastSaved) { // spam mode: the previous shot saves itself, no Y needed
                        saveShot(fileWriter, lutRowWriter, shotRow(lastShot, shotBallsLoaded, madeCount, missLeft, missRight, missHigh, missShort),
                                lutLine(lastLutRow, madeCount, shotBallsLoaded));
                    }
                    shot = new ShootAllAction(turret, stopper, intake, shooter, rpsLoop, turretAutoAlignTeleOp, targetRPS, hoodPosition);
                    shot.setEnableLimelightZeroing(false);
                    shot.setName("collectorShot");
                    setLastShooterAction(shot); // updateActions() ticks it; it owns the intake + stopper until done
                    shotTargetRPS = targetRPS;
                    shotHood = hoodPosition;
                    shotLutMode = lutMode;
                    shotLutRPS = lut.shooterRPS;
                    shotLutHood = lut.hoodPosition;
                    shotRpsTrim = typedRps > 0 ? targetRPS - lut.shooterRPS : lutMode ? rpsTrim : 0;
                    shotHoodTrim = typedHood > 0 ? hoodPosition - lut.hoodPosition : lutMode ? hoodTrim : 0;
                    lastShot = null; // this shot's row is complete once it ends
                    lastLutRow = null;
                    madeCount = -1;
                    missLeft = missRight = missHigh = missShort = 0;
                    shotBallsLoaded = intake.getBallCount();
                    pendingShot = null;
                    pendingLutCols = null;
                    pendingAimCols = null;
                    shooting = true;
                    wasShooting = true;
                    message = "";
                }
                logEvent("event=shotButton shooting=" + shooting);
            }

            if (!shooting) {
                stopper.close(); // every loop: only a shot may open it, so the balls stay in
                if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
                    intake.lower();
                    intake.run(SETUP.INTAKE_POWER);
                } else {
                    intake.stop();
                }
            }

            intake.update(); // same as TeleOp: a side that is down rests on its stop with its pivot servo off

            pidf.setKp(ShooterConfig.kp); // every loop: Dashboard edits apply live
            pidf.setKf(ShooterConfig.kV);
            pidf.setKi(ShooterConfig.ki);
            pidf.setKd(ShooterConfig.kd);
            pidf.setKs(ShooterConfig.ks);
            if (!shooterOn) {
                if (rpsLoop.getShooterRunMode() != ShooterRunMode.STOP) {
                    rpsLoop.stop();
                }
            } else if (!shooting) { // a running ShootAllAction sets the mode itself (and leaves CURRENT_POINT when done)
                rpsLoop.setTargetRPS(targetRPS);
                rpsLoop.setTargetHoodPosition(hoodPosition);
                if (rpsLoop.getShooterRunMode() != ShooterRunMode.SHOOT_USING_TARGET_RPS_HOOD) {
                    rpsLoop.setShooterRunMode(ShooterRunMode.SHOOT_USING_TARGET_RPS_HOOD);
                }
            } else if (SOTM.isActive()) { // a moving shot: RPS and hood follow the changing distance until it ends
                rpsLoop.setTargetRPS(targetRPS);
                rpsLoop.setTargetHoodPosition(hoodPosition);
            }

            // FtcDashboard graph: plain numbers only (text can't be plotted). targetRPS = what the flywheel is chasing now:
            // 0 when off, locked at the LB value during a shot (not with SOTM_ON).
            packet = new TelemetryPacket();
            graph("currentRPS", shooter.getRPS());
            graph("targetRPS", rpsLoop.getTargetRPS());
            graph("nextTargetRPS", targetRPS); // your setting: moves with the buttons / TYPED_RPS even while off or shooting
            graph("tableRPS", lut.shooterRPS);
            graph("power", shooter.getShooterMotor().getPower());
            // Where the motor power comes from: powerFromKsKv + kpGot = power. kpAsked can be far above 1; kpGot is the part that
            // fits under full power. voltageAdded is how much of that power is there only because of voltage compensation.
            double kpAsked = 0, kpGot = 0, powerFromKsKv = 0, voltageAdded = 0;
            if (shooterOn) {
                double scale = KMotor.voltageScale(SharedData.getVoltage());
                kpAsked = pidf.getProportionalTerm() * scale;
                powerFromKsKv = Math.min(1, pidf.getFeedforwardTerm() * scale);
                kpGot = shooter.getShooterMotor().getLastPower() - powerFromKsKv; // plus kA while the target moves
                double uncompensated = pidf.getFeedforwardTerm() + pidf.getProportionalTerm() + pidf.getIntegralTerm() + pidf.getDerivativeTerm();
                voltageAdded = KMotor.shapePower(uncompensated, SharedData.getVoltage()) - MathFunctions.clamp(uncompensated, 0, 1);
            }
            graph("errorRPS", shooterOn ? rpsLoop.getTargetRPS() - shooter.getRPS() : 0);
            graph("powerFromKsKv", powerFromKsKv);
            graph("kpAsked", kpAsked);
            graph("kpGot", kpGot);
            graph("voltageAdded", voltageAdded);
            graph("voltage", SharedData.getVoltage());
            graph("hood", shooter.getHoodPosition());
            graph("distanceMM", distanceMM);
            graph("turretOffsetDeg", TURRET_OFFSET_DEG);
            graph("feedPower", SHOT.FEED_POWER);
            graph("feedFrontRPS", intake.getModule(IntakeSide.FRONT).getRPS());
            graph("feedBackRPS", intake.getModule(IntakeSide.BACK).getRPS());
            if (!shooting && nowMs - lastConfigPushMs >= CONFIG_PUSH_MS) { // slow (~90 ms), so never mid-shot; button changes show in the boxes; a box you are typing in is left alone
                lastConfigPushMs = nowMs;
                dashboard.updateConfig();
            }

            if (nowMs - lastShooterLogMs >= SHOOTER_LOG_MS) {
                lastShooterLogMs = nowMs;
                logEvent(String.format("event=shooter rps=%.2f targetRps=%.2f on=%b power=%.3f voltage=%.2f hood=%.4f distanceMm=%.0f shooterInRange=%b aligned=%b shooting=%b rpsA=%.2f rpsB=%.2f balls=%d lutMode=%b lutRps=%.2f lutHood=%.4f rpsTrim=%.2f hoodTrim=%.4f feedPower=%.2f powerA=%.2f powerB=%.2f kf=%.5f kp=%.4f voltageExp=%.3f ffPower=%.3f kpAsked=%.3f kpGot=%.3f voltageAdded=%.3f defaultVoltage=%.2f",
                        shooter.getRPS(), targetRPS, shooterOn, shooter.getShooterMotor().getPower(), SharedData.getVoltage(), shooter.getHoodPosition(), distanceMM,
                        rpsLoop.isWithinRange(), turretAutoAlignTeleOp.isWithinRange(), shooting,
                        intake.getModule(IntakeSide.FRONT).getRPS(), intake.getModule(IntakeSide.BACK).getRPS(), intake.getBallCount(),
                        lutMode, lut.shooterRPS, lut.hoodPosition, rpsTrim, hoodTrim, SHOT.FEED_POWER,
                        intake.getModule(IntakeSide.FRONT).getPower(), intake.getModule(IntakeSide.BACK).getPower(), ShooterConfig.kV, ShooterConfig.kp,
                        ShooterConfig.VOLTAGE_COMP_EXPONENT, powerFromKsKv, kpAsked, kpGot, voltageAdded, ShooterInterpolationConfig.DEFAULT_VOLTAGE));
            }

            if (!trimTurret && buttonY) {
                if (shooting) {
                    message = "Shot running: press Y after it ends";
                    logEvent("event=saveRefused reason=shooting");
                } else if (lastShot != null) {
                    String row = shotRow(lastShot, shotBallsLoaded, madeCount, missLeft, missRight, missHigh, missShort);
                    String lutLine = lutLine(lastLutRow, madeCount, shotBallsLoaded);
                    saveShot(fileWriter, lutRowWriter, row, lutLine);
                    lastSaved = true;
                    message = madeCount < 0 ? "Saved UNMARKED (Made=-1)" : "Saved";
                } else {
                    message = "Nothing to save: shoot with LB first";
                    logEvent("event=saveRefused reason=noShot");
                }
            }

            // Driver Station: only what you act on between shots. Everything else is in event=shooter / event=turret.
            IntakeModule transferA = intake.getModule(IntakeSide.FRONT);
            IntakeModule transferB = intake.getModule(IntakeSide.BACK);
            Position telePose = SharedData.getOdometryWheelIMUPosition();
            line(message.isEmpty() ? "" : "> " + message);
            String shotState = "idle";
            if (shooting && shot.getOpenStopper().getHasStarted()) {
                shotState = "FEEDING";
            } else if (shooting) {
                shotState = "WAIT" + (shot.getShooterReady().getIsDone() ? "" : " shooter")
                        + (turretAutoAlignTeleOp.isWithinRange() ? "" : " turret");
            }
            // Every row is always there and every number keeps its columns, so nothing on the screen moves.
            String turretState = !TURRET_MOVES ? "HELD, not aiming" : turret.isClamped() ? "AT LIMIT"
                    : turretAutoAlignTeleOp.isWithinRange() ? "OK" : "moving";
            boolean hasShot = lastShot != null;
            data("Shot", "%s", shotState);
            data("Mode", "%-6s  shooter %-3s  %s", lutMode ? "LUT" : "MANUAL", shooterOn ? "ON" : "OFF",
                    !SOTM_ON ? "" : SOTM.isActive() ? "SOTM" : "SOTM wait"); // wait = no fresh odometry solution
            data("RPS", "%s / %s  %-3s  %s", fixed("%5.1f", shooter.getRPS()), fixed("%5.2f", targetRPS),
                    rpsLoop.isWithinRange() ? "OK" : "out", typedRps > 0 ? "TYPED" : "");
            data("Power", "%s = kS+kV %s, kP %s", fixed("%4.2f", shooter.getShooterMotor().getPower()), fixed("%4.2f", powerFromKsKv), fixed("%+5.2f", kpGot));
            data("Battery", "%s V  comp added %s", fixed("%5.2f", SharedData.getVoltage()), fixed("%+5.2f", voltageAdded));
            double sentHood = shooter.getHoodPosition(); // read back from the servo, after every limit
            data("Hood", "%s  %-3s  %s", fixed("%6.4f", sentHood), sentHood >= ShooterConfig.MAX_HOOD - 1e-6 ? "MAX"
                    : sentHood <= ShooterConfig.MIN_HOOD + 1e-6 ? "MIN" : "", typedHood > 0 ? "TYPED" : "");
            data("Trim", "%s", lutMode ? "RPS " + fixed("%+6.2f", rpsTrim) + "   hood " + fixed("%+7.4f", hoodTrim) : "off");
            data("Distance", "%s mm", fixed("%5.0f", distanceMM));
            data("Turret", "%s deg  %s", fixed("%6.1f", turret.getAngleDeg()), turretState);
            data("Offset", "%s deg", fixed("%+6.2f", TURRET_OFFSET_DEG));
            // The TurretAimingOffsetConfig.bearingOffsetData row for the aim used now: bearing, then trim + table in the table's sign.
            double aimOffsetDeg = TURRET_OFFSET_DEG + TurretAutoAlign.bearingTurretOffsetDeg(hiveTarget, telePose.toPoint());
            data("Bearing", "%s deg  table value %s", fixed("%+6.1f", bearingDeg(hiveTarget, telePose)),
                    fixed("%+6.2f", -cellFacing(hiveTarget) * aimOffsetDeg + 0.0)); // + 0.0: no "-0.00"
            data("Last", "%s", !hasShot ? "none" : String.format(Locale.US, "#%-3d made %s of %s  %s", shotNumber,
                    madeCount < 0 ? "?" : String.valueOf(madeCount), shotBallsLoaded > 0 ? String.valueOf(shotBallsLoaded) : "?",
                    lastSaved ? "saved" : "saves on next LB"));
            data("Missed", "%s", !hasShot ? "-" : String.format(Locale.US, "left %d  right %d  high %d  low %d", missLeft, missRight, missHigh, missShort));
            data("Suspect", "%s", !hasShot || !(lastShooterTimedOut || lastTransferTimedOut) ? "-"
                    : (lastShooterTimedOut ? "shooter " : "") + (lastTransferTimedOut ? "transfer " : "") + "timed out");

            if (showDetails) {
                line("----------------- DETAILS ------------------");
                data("Table", "%s RPS   hood %s", fixed("%5.2f", lut.shooterRPS), fixed("%6.4f", lut.hoodPosition));
                data("Feed", "%s %s RPS  power %s", fixed("%5.1f", transferA.getRPS()), fixed("%5.1f", transferB.getRPS()),
                        fixed("%4.2f", SHOT.FEED_POWER));
                data("Shot time", "%s ms", fixed("%5.0f", SHOT.SHOOT_TIME_MS));
                data("Balls", "%d   flower %s", intake.getBallCount(), flowerDown ? "DOWN" : "UP");
                data("Cell", "%s", cellFacing(hiveTarget) > 0 ? "A" : "B");
                data("Aim table", " %s deg", fixed("%+6.2f", TurretAutoAlign.bearingTurretOffsetDeg(hiveTarget, telePose.toPoint())));
                data("Pose", "%s, %s, %s deg", fixed("%5.0f", telePose.getX()), fixed("%5.0f", telePose.getY()),
                        fixed("%6.1f", Math.toDegrees(telePose.getTheta())));
            }
            if (showControls) {
                showControls(lutMode);
            }
            telemetry.update();
            dashboard.sendTelemetryPacket(packet); // graph numbers + the same text as the Driver Station
        }

        TurretConfig.TURRET_OFFSET_DEG = 0; // static: don't leak the trim (or the shot settings) into TeleOp
        configAtStart.apply();
        SOTMConfig.aimTurret = sotmAimAtStart;
        SOTMConfig.adjustShooterRPS = sotmRpsAtStart;
        IntakeConfig.SHOT_FEED_POWER = feedPowerAtStart;
        dashboard.updateConfig(); // show the restored values
        if (isPending(shot)) {
            cancelShot(shot, stopper, intake);
        }
        if (lastShot != null && !lastSaved) { // the final shot of the session, as marked when Stop was pressed
            saveShot(fileWriter, lutRowWriter, shotRow(lastShot, shotBallsLoaded, madeCount, missLeft, missRight, missHigh, missShort),
                    lutLine(lastLutRow, madeCount, shotBallsLoaded));
        }
        rpsLoop.stop();
        shooterRun = null;
        shooter.stop();
        intake.stop();
        driveTrain.setPower(0);
        fileWriter.close();
        lutRowWriter.close();
        shotLogWriter.close();
        logEvent("event=done file=RobotLogs/ pull: adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/");
        eventWriter.close();
        cleanupRobot();
    }

    /** One event line to KLog and to RPSPredictionEvents_*.csv. */
    private void logEvent(String line) {
        KLog.d(TAG, line);
        eventWriter.writeLine(System.currentTimeMillis() + ",\"" + line.replace("\"", "\"\"") + "\"");
        // the periodic lines wait for the next real event, so the loop isn't flushing 14 times a second
        if (!line.startsWith("event=shooter ") && !line.startsWith("event=turret ") && !line.startsWith("event=rawHeading ")) {
            flush(eventWriter);
        }
    }

    /** Like TeleOp's stop, plus stopper closed and intake stopped: a cancel can land mid-feed. Returns null. */
    private ShootAllAction cancelShot(ShootAllAction shot, Stopper stopper, Intake intake) {
        shot.setIsDone(true);
        setLastShooterAction(null);
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        intake.stop();
        turretAutoAlignTeleOp.setTurretRunMode(turretRunMode());
        logEvent("event=shotCancelled");
        return null;
    }

    private double getBatteryVoltage() {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) {
                result = Math.min(result, voltage);
            }
        }
        return result;
    }

    private static TurretRunMode turretRunMode() {
        return TURRET_MOVES ? TurretRunMode.RUN_USING_ODOMETRY : TurretRunMode.STOP;
    }

    /** Aim columns for the CSV, read at release (see the class comment for each one). */
    private static String aimColumns(Point cell, Point aimSpot, Position pose, TurretAutoAlign align, Turret turret) {
        Point pivot = Turret.launcherPoint(pose);
        double toCenter = Math.atan2(cell.getY() - pivot.getY(), cell.getX() - pivot.getX());
        double toAim = Math.atan2(aimSpot.getY() - pivot.getY(), aimSpot.getX() - pivot.getX());
        // driver's right while looking from the pivot at the Cell center = (sin, -cos) of the line of fire
        double lateralMm = (aimSpot.getX() - cell.getX()) * Math.sin(toCenter) - (aimSpot.getY() - cell.getY()) * Math.cos(toCenter);
        Velocity v = SharedData.getOdometryWheelIMUVelocity();
        HiveStateDetectionAction.Cell up = SharedData.getHiveUpCell();
        return String.format(Locale.US, "%s,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%d,%d,%d,%.4f,%.4f,%.5f,%s",
                cellFacing(cell) > 0 ? "A" : "B", pivot.getX(), pivot.getY(), pivot.distanceTo(aimSpot),
                Math.toDegrees(toCenter), Math.toDegrees(toAim), Math.toDegrees(MathFunctions.angleWrapRad(toAim - toCenter)), lateralMm,
                Math.toDegrees(align.getTargetAngleRad()), align.getDeltaAngleDeg(), turret.isClamped() ? 1 : 0,
                align.isWithinRange() ? 1 : 0, turret.isMoving() ? 1 : 0, v.getX(), v.getY(), v.getTheta(),
                up == null ? "unknown" : up.name());
    }

    /** Cell A opens toward +y, B toward -y (our alliance's frame). */
    private static int cellFacing(Point cell) {
        return cell.getY() >= FieldConfig.FIELD_MM / 2 ? 1 : -1;
    }

    /** Turret pivot's angle off the Cell's outward centerline, degrees; + = robot at higher x than the Cell. */
    static double bearingDeg(Point cell, Position pose) {
        return TurretAutoAlign.hiveBearingDeg(cell, Turret.launcherPoint(pose));
    }

    /** A CSV row: the shot's columns plus its marks. */
    private static String shotRow(String shot, int balls, int made, int left, int right, int high, int low) {
        return shot + "," + balls + "," + made + "," + left + "," + right + "," + high + "," + low;
    }

    private static String lutLine(String lutRow, int made, int balls) {
        return lutRow + " // made " + (made < 0 ? "?" : String.valueOf(made)) + (balls > 0 ? "/" + balls : "");
    }

    private void saveShot(KFileWriter csv, KFileWriter lutRows, String row, String lutLine) {
        csv.writeLine(row);
        flush(csv);
        lutRows.writeLine(lutLine);
        flush(lutRows);
        logEvent("event=saved row=" + row);
        logEvent("event=lutRow row=" + lutLine);
    }

    private static void flush(KFileWriter writer) {
        try {
            writer.flush();
        } catch (java.io.IOException e) {
            KLog.e(TAG, "event=flushFailed", e);
        }
    }
}
