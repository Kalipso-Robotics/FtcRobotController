/*
 * =====================================================================================================================
 *  RPS PREDICTION DATA COLLECTOR  -  CONTROLS CHEAT SHEET  (everything on GP1 unless it says GP2)
 * =====================================================================================================================
 *  SETUP
 *    RB                     rezero: robot pushed into the loading-zone corner, facing +x
 *    Back                   rezero: robot pushed into the far (high x, low y) corner, facing +x
 *    X                      shooter on / off (must be on before LB)
 *    R-stick click          LUT mode on / off (STARTS ON: RPS + hood = table at the live distance + your trim)
 *    sticks                 field-centric drive; the turret auto-aims at the Hive Cell the whole time
 *    RT (hold)              intake (both sides)
 *
 *  SPAM LOOP  (per spot:  LB -> watch -> mark -> LB -> ...)
 *    LB                     SHOOT (waits for shooter + turret + transfer ready). LB during a shot = cancel.
 *                           Pressing LB for the next shot AUTO-SAVES the previous one (with its marks). Stop saves the last.
 *    LT + RB / LT + Back    last shot: balls MADE +1 / -1   (first press: RB = 1, Back = 0; unmarked saves as -1)
 *    LT + dpad up           last shot: one more ball too HIGH
 *    LT + dpad down         last shot: one more ball too LOW (short)       -> CSV columns MissHigh / MissShort
 *    GP2 dpad L/R/up/down   last shot: one more ball missed left / right / high / low;  GP2 B = clear miss marks
 *    Y                      save the last shot now (optional; marking after Y saves it again, the later row wins)
 *
 *  TUNING  (LUT mode on)                               |  (LUT mode off = manual)
 *    dpad up / down     RPS trim +/- LUT_RPS_STEP      |    target RPS +/- 2
 *    A / B              RPS trim +/- LUT_RPS_STEP_FINE |    target RPS +/- 0.5
 *    dpad right / left  hood trim +/- LUT_HOOD_STEP    |    hood +/- 0.005
 *    LT + A / LT + B    hood trim +/- fine             |    hood +/- 0.001
 *    L-stick click      trims back to 0 (pure LUT)     |
 *    Type an exact RPS / hood for this distance: Dashboard TYPED_RPS / TYPED_HOOD (0 = off). Works in both modes, the
 *    buttons above then step the typed value, L-stick or R-stick click clears it. RpsTrim / HoodTrim in the CSV = typed - LUT.
 *    The trim stays when you drive to a new spot: reset it (L-stick click) when you move.
 *
 *  AIM
 *    LT + dpad left / right   turret offset -/+ AIM_TRIM_STEP_DEG (+ = right). Distance / RPS / hood stay on center.
 *    LT + R-stick click       offset back to 0 (= what TeleOp / auto aim at)
 *    or type it               Dashboard: RPSPredictionDataCollector.TURRET_OFFSET_DEG, before init or live. Kept between
 *                             runs until the app restarts; TeleOp / auto never see it.
 *    per-bearing table        Dashboard: TurretAimingOffsetConfig (ENABLED + bearingOffsetData), added on top
 *
 *  SETTINGS   every step, start value and log rate is a static below, live on Dashboard.
 *
 *  GRAPH   FtcDashboard (http://192.168.43.1:8080/dash) Graph view: currentRPS, targetRPS, nextTargetRPS, power, ...
 *
 *  SCREEN
 *    GP1 Start / GP2 Y        collapse / expand the telemetry (SHOW_DETAILS)
 *    GP2 X                    hide / show the button list (SHOW_CONTROLS)
 *
 *  OTHER
 *    LT + Y / LT + X          transfer RPS +/- 1 (IntakeConfig.FEED_RPS, reset at Stop: copy by hand)
 *    LT + L-stick click       flower down / up (hold RT first);  GP2 left stick: flower like TeleOp
 *    feed RPS comp            Dashboard: IntakeConfig.FEED_RPS_COMP_ON
 *
 *  OUTPUT (adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/)
 *    RPSPredictionData_*.csv  one row per shot: RPS/hood/trims, distance, RobotX/Y/Heading, PivotX/Y, BearingDeg,
 *                             aim columns, velocity, BallsLoaded, Made, MissLeft/Right/High/Short (Short = too low)
 *    LUTRows_*.csv            paste-ready shooterData rows (distance, rps, hood, FEED_RPS, tof) // made n/loaded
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretAimingOffsetConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.ResetOdometryToPos;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.IShooterPredictor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterInterpolationDataLookup;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;

/**
 * Shot-table rows: the flywheel runs through ShooterRun in SHOOT_USING_TARGET_RPS_HOOD at the set target RPS and hood
 * (the same loop TeleOp uses: goToRPS = kF * target + kP * error, voltage compensated, plus bang-bang and hood
 * compensation), so ShooterConfig.kf / kp are live. Dashboard edits apply next loop.
 * Output: RobotLogs/RPSPredictionData_*.csv with CurrentRPS,CurrentPower,CurrentVoltage,HoodPosition,DistanceToTargetMM,
 * TargetX,TargetY (the Hive Cell center), TurretOffsetDeg (your trim), AimX,AimY (the spot the turret actually aimed at:
 * the Cell center swung around the pivot by TurretOffsetDeg + TableOffsetDeg), BearingDeg (pivot vs the Cell's outward centerline, + = robot at higher x),
 * FeedRPS (PushBall's closed-loop transfer target, both sides, IntakeConfig.FEED_RPS), TargetRPS,
 * FeedRpsComp (1 = shooter-RPS compensation on, 0 = the transfer holds FeedRPS), TransferTimedOut (1 = TransferReady gave
 * up after IntakeConfig.FEED_GATE_TIMEOUT_MS and the shot went on with the transfer out of tolerance: suspect row; filled in
 * when the shot ends).
 * CurrentPower is the power the PIDF put out.
 * Distance is from the turret pivot (odometry) to the Hive Cell on the robot's end (SharedData.getTargetPoint).
 * Pattern source: this file's earlier LinearOpMode version, ported to KOpMode + startOdometry.
 *
 * Turret aims at the Hive target the whole time (TurretAutoAlign, ticked by updateActions()).
 * Intake: both sides run while RT is held (not while PushBall is feeding).
 * Shots: LB runs ShootAllAction (TeleOp's shot: ShooterReady + TurretReady, abort after TELEOP_READY_TIMEOUT_MS).
 * PushBall also waits for TransferReady (both transfer sides at IntakeConfig.FEED_RPS within
 * FEED_RPS_TOLERANCE, held against the closed stopper). So the stopper opens only with the shooter (ShooterRun's tolerance
 * + ShooterConfig.timeToStabilize), the turret and the transfer all ready. No Limelight re-zero (odometry stays yours).
 * The row is read when PushBall starts, i.e. the RPS the first ball leaves at. A shot aborted on the timeout records nothing.
 *
 * Controls: see the cheat sheet at the top of this file.
 * Aim columns (read when the stopper opens): Cell, PivotX/Y (turret pivot), AimDistMM, FieldAngleToCenterDeg /
 * FieldAngleToAimDeg (pivot to Cell center / to aim spot), AimAngleOffsetDeg (aim - center), LateralAimMm (aim spot's
 * offset from the pivot-to-center line, + = driver's right), TurretWantDeg / TurretDeltaDeg / TurretClamped /
 * TurretAligned / TurretMoving (TurretAutoAlign at release), VelX/VelY/VelTheta (SharedData odometry+IMU velocity, its
 * units), HiveUpCell (last camera sighting, "unknown" without one), TableOffsetDeg (TurretAimingOffsetConfig's part of the aim, turret
 * degrees, 0 when disabled), Kf / Kp (ShooterConfig at release). Marks: BallsLoaded, Made, MissLeft/Right/High/Short.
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
 * (distance, rps, hood, FEED_RPS) with rpsOffset / hoodOffset / HOOD_INIT_OFFSET taken back out (adjustShooterRPS assumed 0).
 *
 * Turret debug: KLog tag Test_Shooter, "event=turret" every TURRET_LOG_MS: pose, target, field aim, turret deg,
 * servo position. Positive turretDeg must swing the turret to the robot's RIGHT (clockwise from above).
 * Shooter debug: same tag, "event=shooter" every SHOOTER_LOG_MS: RPS, target RPS, power, voltage, hood, distance, shot state.
 */
@Config
@TeleOp(name = "RPS Prediction Data Collector", group = "Tune")
public class RPSPredictionDataCollector extends KOpMode {
    public static final String TAG = "Test_Shooter";

    // ===== SETTINGS (all live on Dashboard; START_* are read at init) =====
    // Aim
    /** Turret offset, degrees, + = right. Type it here or step it with LT + dpad left / right. */
    public static double TURRET_OFFSET_DEG = 0;
    public static boolean TURRET_MOVES = false; // false = turret holds still and counts as aligned; true = auto-aims at the Hive
    // Degrees, not mm along the Cell: a mm shift is seen edge-on from a corner, so it ran out of turret there.
    public static double AIM_TRIM_STEP_DEG = 0.5;
    public static double TURRET_TOLERANCE_DEG = 2;
    // Typed target: used exactly as typed at the distance you are standing at, live, in either mode. 0 = off (table / manual).
    // The normal RPS / hood buttons step it while it is set; L-stick click or R-stick click clears both back to 0.
    public static double TYPED_RPS = 0;
    public static double TYPED_HOOD = 0;
    // Start values
    public static boolean START_LUT_MODE = true; // manual 0.25 hood shot low into the HIVE bottom everywhere (2026-11-28)
    public static double START_TARGET_RPS = 38;
    public static double START_HOOD = ShooterInterpolationConfig.MIN_HOOD; // LUT mode / dpad take over after PLAY, clamped to MIN_HOOD..MAX_HOOD
    // Manual mode steps
    public static double RPS_STEP_BIG = 2;
    public static double RPS_STEP_SMALL = 0.5;
    public static double HOOD_STEP = 0.005;
    public static double HOOD_STEP_FINE = 0.001;
    // LUT tune mode steps
    public static double LUT_RPS_STEP = 0.5;
    public static double LUT_RPS_STEP_FINE = 0.1;
    public static double LUT_HOOD_STEP = 0.002;
    public static double LUT_HOOD_STEP_FINE = 0.0005;
    // Intake / transfer / flower
    public static double TRANSFER_RPS_STEP = 1; // ~4% of the transfer's ~27 RPS free speed
    public static boolean INTAKE_CLOSED_LOOP = false; // true = RT runs the intake at IntakeConfig.FEED_RPS
    public static double INTAKE_POWER = 1.0; // RT power when INTAKE_CLOSED_LOOP is false
    public static int MAX_MADE = 4; // made-count ceiling (intake holds 4)
    public static double TRIGGER_THRESHOLD = 0.1;
    public static double FLOWER_STICK_DEADBAND = 0.05; // same as TeleOp
    // Logging / display
    public static long TURRET_LOG_MS = 250;
    public static long SHOOTER_LOG_MS = 100; // faster than the turret: shows the RPS dip during a feed
    public static boolean SHOW_CONTROLS = true; // button list on the Driver Station while running (GP2 X toggles)
    public static boolean SHOW_DETAILS = true; // false = collapsed telemetry (GP1 Start / GP2 Y toggles)

    /** Columns of one shot, shared by RPSPredictionData and ShotLog. */
    private static final String SHOT_COLUMNS = "CurrentRPS,CurrentPower,CurrentVoltage,HoodPosition,DistanceToTargetMM,TargetX,TargetY,"
            + "TurretOffsetDeg,AimX,AimY,BearingDeg,FeedRPS,TargetRPS,FeedRpsComp,TransferTimedOut,"
            + "LutMode,LutRPS,LutHood,RpsTrim,HoodTrim,RobotX,RobotY,HeadingDeg,TurretDeg,"
            + "Cell,PivotX,PivotY,AimDistMM,FieldAngleToCenterDeg,FieldAngleToAimDeg,AimAngleOffsetDeg,LateralAimMm,"
            + "TurretWantDeg,TurretDeltaDeg,TurretClamped,TurretAligned,TurretMoving,VelX,VelY,VelTheta,HiveUpCell,"
            + "TableOffsetDeg,Kf,Kp,BallsLoaded,Made,MissLeft,MissRight,MissHigh,MissShort";

    private KFileWriter eventWriter;

    /** Button list, built on demand so it shows the current step sizes. */
    private void showControls(boolean lutMode) {
        double rpsBig = lutMode ? LUT_RPS_STEP : RPS_STEP_BIG, rpsFine = lutMode ? LUT_RPS_STEP_FINE : RPS_STEP_SMALL;
        double hoodBig = lutMode ? LUT_HOOD_STEP : HOOD_STEP, hoodFine = lutMode ? LUT_HOOD_STEP_FINE : HOOD_STEP_FINE;
        String what = lutMode ? "trim" : "target";
        telemetry.addLine("SHOOT: X shooter on/off, LB shoot/cancel, RT intake");
        telemetry.addLine("MARK (after the shot ends):");
        telemetry.addLine("  made: LT+RB = +1, LT+Back = -1 (0 if unmarked)");
        telemetry.addLine("  missed: LT+dpad Up = high, Down = low");
        telemetry.addLine("  missed: GP2 dpad L/R/Up/Down, GP2 B = clear");
        telemetry.addLine("  save: next LB, or Y now");
        telemetry.addLine("RPS " + what + ": dpad U/D " + rpsBig + ", A/B " + rpsFine);
        telemetry.addLine("Hood " + what + ": dpad R/L " + hoodBig + ", LT+A/B " + hoodFine);
        telemetry.addLine("Turret offset: LT+dpad L/R " + AIM_TRIM_STEP_DEG + " deg, LT+R-stick = 0");
        telemetry.addLine("R-stick: LUT/manual, L-stick: trims + typed to 0");
        telemetry.addLine("Rezero: RB near corner, Back far corner");
        telemetry.addLine("LT+Y/X: transfer RPS +/-" + TRANSFER_RPS_STEP + ", LT+L-stick: flower");
        telemetry.addLine("Screen: Start or GP2 Y = collapse, GP2 X = controls");
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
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
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, null); // keeps the pose from auto, else the corner

        TurretConfig.TURRET_OFFSET_DEG = TURRET_OFFSET_DEG;
        double feedRpsAtStart = IntakeConfig.FEED_RPS;
        boolean feedCompAtStart = IntakeConfig.FEED_RPS_COMP_ON;
        turretAutoAlignTeleOp = new TurretAutoAlign(opModeUtilities, turret); // follows SharedData.getTargetPoint(); updateActions() ticks it
        turretAutoAlignTeleOp.setTurretRunMode(turretRunMode());
        turretAutoAlignTeleOp.setToleranceDeg(TURRET_TOLERANCE_DEG);
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        flower.getServo().setPosition(FlowerMech.UP_POS); // start up: the interlock only lets it down once its intake side is down
        eventWriter = new KFileWriter("RPSPredictionEvents", opModeUtilities);
        eventWriter.writeLine("TimeMs,Event");
        logEvent(String.format("event=config turretOffsetDeg=%.2f tableOffsetOn=%b turretToleranceDeg=%.2f kf=%.5f kp=%.4f feedRps=%.2f feedRpsTol=%.2f feedRpsComp=%b feedRpsCompGain=%.3f feedGateTimeoutMs=%.0f stabilizeMs=%.0f",
                TURRET_OFFSET_DEG, TurretAimingOffsetConfig.ENABLED, TURRET_TOLERANCE_DEG, ShooterConfig.kf, ShooterConfig.kp,
                IntakeConfig.FEED_RPS, IntakeConfig.FEED_RPS_TOLERANCE, IntakeConfig.FEED_RPS_COMP_ON, IntakeConfig.FEED_RPS_COMP_GAIN,
                (double) IntakeConfig.FEED_GATE_TIMEOUT_MS, (double) ShooterConfig.timeToStabilize));
        logEvent(String.format("event=turretConfig degPerServoDeg=%.4f servoRangeDeg=%.1f zeroPos=%.3f dir=%d limitsDeg=%.1f..%.1f pivot=%s startPose=%s",
                TurretConfig.TURRET_DEG_PER_SERVO_DEG, TurretConfig.SERVO_RANGE_DEG, TurretConfig.SERVO_ZERO_POS,
                TurretConfig.SERVO_DIRECTION, TurretConfig.MIN_TURRET_DEG, TurretConfig.MAX_TURRET_DEG, TurretConfig.ROBOT_REL_TURRET_POINT,
                SharedData.getOdometryWheelIMUPosition()));
        long lastTurretLogMs = 0;
        long lastShooterLogMs = 0;

        KFileWriter fileWriter = new KFileWriter("RPSPredictionData", opModeUtilities);
        fileWriter.writeLine(SHOT_COLUMNS);
        flush(fileWriter);
        KFileWriter lutRowWriter = new KFileWriter("LUTRows", opModeUtilities);
        lutRowWriter.writeLine("// paste into ShooterInterpolationConfig.shooterData (distanceMM, rps, hood, intakeRPS, tofMS); keep sorted by distance. tofMS is the current table value: replace it with the slow-mo measurement");
        flush(lutRowWriter);
        // Every shot, automatically (no Y): one line when it ends, one per LT + RB / Back mark (the last line per n wins).
        // Survives logcat rotation, unlike the KLog lines.
        KFileWriter shotLogWriter = new KFileWriter("ShotLog", opModeUtilities);
        shotLogWriter.writeLine("n,event,ShooterTimedOut," + SHOT_COLUMNS + ",LutRow");
        flush(shotLogWriter);
        boolean lastShooterTimedOut = false;

        double targetRPS = START_TARGET_RPS;
        double hoodPosition = START_HOOD;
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
        boolean lutMode = START_LUT_MODE;
        double rpsTrim = 0;
        double hoodTrim = 0;
        double lastTypedRps = 0, lastTypedHood = 0; // to log Dashboard edits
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

        showControls(lutMode);
        telemetry.addLine("Press PLAY to start");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            hiveTarget = SharedData.getTargetPoint();
            double distanceMM = ShooterRun.getDistanceToTargetFromCurrentPos(hiveTarget); // turret pivot to Cell, same call that reads the table
            turretAutoAlignTeleOp.setTargetPoint(hiveTarget); // the Cell center: TurretAutoAlign aims at it + trim
            boolean ltHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean rightBumper = kGamePad1.isRightBumperFirstPressed();
            boolean backButton = kGamePad1.isBackButtonFirstPressed();
            // Read each once per loop: FirstPressed clears itself. LT held = the dpad marks high/low (up/down) or trims the
            // turret (left/right), A/B step the hood finely and Y/X step the transfer RPS; their normal jobs are off.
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
                SHOW_DETAILS = !SHOW_DETAILS;
                dashboard.updateConfig();
            }
            if (kGamePad2.isButtonXFirstPressed()) {
                SHOW_CONTROLS = !SHOW_CONTROLS;
                dashboard.updateConfig();
            }
            boolean markChanged = false;
            // LT + RB / Back: mark how many balls of the last shot went in (made). Without LT they rezero.
            if (ltHeld && (rightBumper || backButton)) {
                if (isPending(shot)) {
                    message = "Shot still running: mark it after it ends";
                } else if (lastShot == null) {
                    message = "No shot to mark: shoot with LB first";
                } else {
                    if (rightBumper) {
                        madeCount = madeCount < 0 ? 1 : Math.min(MAX_MADE, madeCount + 1);
                    } else {
                        madeCount = madeCount < 0 ? 0 : Math.max(0, madeCount - 1);
                    }
                    message = "Marked last shot: " + madeCount + " made (Y to save)";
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
                    message = "Shot still running: mark misses after it ends";
                } else if (lastShot == null) {
                    message = "No shot to mark: shoot with LB first";
                } else {
                    if (m2Left) missLeft++;
                    if (m2Right) missRight++;
                    if (m2Up) missHigh++;
                    if (m2Down) missShort++;
                    if (m2Clear) missLeft = missRight = missHigh = missShort = 0;
                    message = String.format("Last shot misses: left %d  right %d  HIGH %d  LOW %d", missLeft, missRight, missHigh, missShort);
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
                message = "Rezeroed to corner " + FieldConfig.CORNER_ZERO_POSITION;
                logEvent("event=rezero from=" + SharedData.getOdometryWheelIMUPosition() + " to=" + FieldConfig.CORNER_ZERO_POSITION);
            }
            if (!ltHeld && backButton) {
                setLastZeroAction(new ResetOdometryToPos(new Position(TwoTipSoloAuto.ROBOT_START_POS)));
                message = "Rezeroed to far corner " + TwoTipSoloAuto.ROBOT_START_POS;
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
                        message = "Flower not lowered: intake side " + ModuleConfig.FLOWER_SIDE + " is not down (hold RT first)";
                        logEvent("event=flowerRefused reason=intakeSideNotDown");
                    }
                } else {
                    flowerDown = flowerWantDown;
                    flower.getServo().setTargetPosition(flowerDown ? FlowerMech.DOWN_POS : FlowerMech.UP_POS);
                    logEvent("event=flowerSet down=" + flowerDown + " pos=" + (flowerDown ? FlowerMech.DOWN_POS : FlowerMech.UP_POS));
                }
            }
            IShooterPredictor.ShooterParams lut = shooter.getPrediction(distanceMM); // same table + offsets TeleOp uses
            if (toggleLut) {
                lutMode = !lutMode;
                TYPED_RPS = 0;
                TYPED_HOOD = 0;
                if (lutMode) {
                    rpsTrim = 0;
                    hoodTrim = 0;
                    message = "LUT mode ON: tracking the table, trims 0";
                } else {
                    message = "LUT mode off: manual, holding " + String.format("%.2f RPS / %.4f hood", targetRPS, hoodPosition);
                }
                logEvent(String.format("event=lutModeToggle on=%b distanceMm=%.0f lutRps=%.2f lutHood=%.4f",
                        lutMode, distanceMM, lut.shooterRPS, lut.hoodPosition));
            }
            if (trimTurret && dpadLeft) {
                TURRET_OFFSET_DEG -= AIM_TRIM_STEP_DEG;
            }
            if (trimTurret && dpadRight) {
                TURRET_OFFSET_DEG += AIM_TRIM_STEP_DEG;
            }
            if (ltHeld && rightStickClick) {
                TURRET_OFFSET_DEG = 0;
            }
            TURRET_OFFSET_DEG = Math.round(TURRET_OFFSET_DEG * 100) / 100.0;
            if (TurretConfig.TURRET_OFFSET_DEG != TURRET_OFFSET_DEG) { // buttons or a Dashboard edit
                TurretConfig.TURRET_OFFSET_DEG = TURRET_OFFSET_DEG;
                dashboard.updateConfig(); // show the button change in the Dashboard box
                logEvent(String.format("event=turretOffsetSet offsetDeg=%.2f bearingDeg=%.1f", TURRET_OFFSET_DEG,
                        bearingDeg(hiveTarget, SharedData.getOdometryWheelIMUPosition())));
            }
            turretAutoAlignTeleOp.setToleranceDeg(TURRET_TOLERANCE_DEG);
            if (trimTurret && (buttonX || buttonY)) {
                // floor at one step: <= 0 would drop PushBall back to open loop
                IntakeConfig.FEED_RPS = Math.max(TRANSFER_RPS_STEP,
                        IntakeConfig.FEED_RPS + (buttonY ? TRANSFER_RPS_STEP : -TRANSFER_RPS_STEP));
                dashboard.updateConfig(); // show the button change in the Dashboard box
                logEvent("event=transferRpsSet rps=" + IntakeConfig.FEED_RPS);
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
            }

            // Buttons to steps: dpad up/down + A/B = RPS, dpad right/left + LT+A/B = hood
            double rpsStep = 0, hoodStep = 0;
            int fine = (buttonA ? 1 : 0) - (buttonB ? 1 : 0);
            if (trimTurret) {
                hoodStep = fine * (lutMode ? LUT_HOOD_STEP_FINE : HOOD_STEP_FINE);
            } else {
                rpsStep = ((dpadUp ? 1 : 0) - (dpadDown ? 1 : 0)) * (lutMode ? LUT_RPS_STEP : RPS_STEP_BIG)
                        + fine * (lutMode ? LUT_RPS_STEP_FINE : RPS_STEP_SMALL);
                hoodStep = ((dpadRight ? 1 : 0) - (dpadLeft ? 1 : 0)) * (lutMode ? LUT_HOOD_STEP : HOOD_STEP);
            }
            if (resetTrim) {
                rpsTrim = 0;
                hoodTrim = 0;
                TYPED_RPS = 0;
                TYPED_HOOD = 0;
            }
            // Typed value wins, else LUT + trim, else the manual target. Rounding removes float drift from the steps.
            if (rpsStep != 0 && TYPED_RPS > 0) {
                TYPED_RPS = Math.max(1, Math.round((TYPED_RPS + rpsStep) * 100) / 100.0); // never steps down to 0 = off
            } else if (lutMode) {
                rpsTrim = Math.round((rpsTrim + rpsStep) * 100) / 100.0;
            } else {
                targetRPS += rpsStep;
            }
            if (hoodStep != 0 && TYPED_HOOD > 0) {
                TYPED_HOOD = MathFunctions.clamp(Math.round((TYPED_HOOD + hoodStep) * 10000) / 10000.0,
                        ShooterInterpolationConfig.MIN_HOOD, ShooterInterpolationConfig.MAX_HOOD);
            } else if (lutMode) {
                hoodTrim = Math.round((hoodTrim + hoodStep) * 10000) / 10000.0;
            } else {
                hoodPosition += hoodStep;
            }
            double typedRps = TYPED_RPS, typedHood = TYPED_HOOD; // read once: Dashboard writes them from its own thread
            targetRPS = MathFunctions.clamp(typedRps > 0 ? typedRps : lutMode ? lut.shooterRPS + rpsTrim : targetRPS,
                    0, ShooterInterpolationConfig.MAX_RPS);
            hoodPosition = MathFunctions.clamp(typedHood > 0 ? typedHood : lutMode ? lut.hoodPosition + hoodTrim : hoodPosition,
                    ShooterInterpolationConfig.MIN_HOOD, ShooterInterpolationConfig.MAX_HOOD);
            if (rpsStep != 0 || hoodStep != 0 || resetTrim || typedRps != lastTypedRps || typedHood != lastTypedHood) {
                lastTypedRps = typedRps;
                lastTypedHood = typedHood;
                dashboard.updateConfig(); // show the button change in the Dashboard box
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
            // Record the row the moment the stopper starts opening: shooter, turret and transfer were all ready.
            if (shooting && pendingShot == null && shot.getOpenStopper().getHasStarted()) {
                Position shotPose = SharedData.getOdometryWheelIMUPosition();
                double tableOffsetDeg = TurretAutoAlign.bearingTurretOffsetDeg(hiveTarget, shotPose.toPoint());
                Point aim = TurretAutoAlign.offsetTargetPoint(hiveTarget, shotPose, TurretConfig.TURRET_OFFSET_DEG + tableOffsetDeg);
                pendingShot = String.format("%.2f,%.3f,%.2f,%.4f,%.2f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%d",
                        shooter.getRPS(), shooter.getShooterMotor().getPower(), getBatteryVoltage(), shotHood, distanceMM,
                        hiveTarget.getX(), hiveTarget.getY(), TurretConfig.TURRET_OFFSET_DEG, aim.getX(), aim.getY(),
                        bearingDeg(hiveTarget, shotPose), IntakeConfig.FEED_RPS, shotTargetRPS,
                        IntakeConfig.FEED_RPS_COMP_ON ? 1 : 0);
                Position pose = SharedData.getOdometryWheelIMUPosition(); // pose + turret: separate odometry drift from turret calibration on aim misses
                pendingLutCols = String.format("%d,%.2f,%.4f,%.2f,%.4f,%.0f,%.0f,%.1f,%.1f", shotLutMode ? 1 : 0, shotLutRPS, shotLutHood, shotRpsTrim, shotHoodTrim,
                        pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()), turretAutoAlignTeleOp.getTurret().getAngleDeg());
                // shooterData row that reproduces this shot: Shooter.getPrediction adds these offsets back on
                lastLutRow = String.format("%.0f, %.2f, %.4f, FEED_RPS, %.0f,", distanceMM,
                        shotTargetRPS - ShooterInterpolationConfig.rpsOffset,
                        shotHood - ShooterInterpolationConfig.hoodOffset - ShooterInterpolationConfig.HOOD_INIT_OFFSET,
                        tofLut.timeOfFlightMS(distanceMM));
                pendingAimCols = aimColumns(hiveTarget, aim, shotPose, turretAutoAlignTeleOp, turret)
                        + String.format(",%.2f,%.5f,%.4f", tableOffsetDeg, ShooterConfig.kf, ShooterConfig.kp);
                String s = pendingShot + " lut=" + pendingLutCols + " aim=" + pendingAimCols;
                logEvent("event=shotRecorded row=" + s);
            }
            if (wasShooting && !shooting) {
                if (pendingShot == null) {
                    message = "Not fed: shooter or turret not ready in time (ShootAllAction abort), nothing recorded";
                    logEvent("event=shotAborted");
                } else {
                    boolean transferTimedOut = shot.intakeTimedOut();
                    lastShot = pendingShot + "," + (transferTimedOut ? 1 : 0) + "," + pendingLutCols + "," + pendingAimCols;
                    lastSaved = false;
                    message = "Shot done: mark it (LT+RB made, LT+dpad up/down high/low), then just LB again";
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
                    if (INTAKE_CLOSED_LOOP) {
                        // same closed loop and target as PushBall's feed, so LT + Y/X changes this too
                        intake.getModule(IntakeSide.FRONT).runRPS(IntakeConfig.FEED_RPS);
                        intake.getModule(IntakeSide.BACK).runRPS(IntakeConfig.FEED_RPS);
                    } else {
                        intake.run(INTAKE_POWER);
                    }
                } else {
                    intake.stop();
                }
            }

            pidf.setKp(ShooterConfig.kp); // every loop: Dashboard edits apply live
            pidf.setKf(ShooterConfig.kf);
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
            }

            // FtcDashboard graph: plain numbers only (text can't be plotted). targetRPS = what the flywheel is chasing now:
            // 0 when off, locked at the LB value during a shot.
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("currentRPS", shooter.getRPS());
            packet.put("targetRPS", rpsLoop.getTargetRPS());
            packet.put("nextTargetRPS", targetRPS); // your setting: moves with the buttons / TYPED_RPS even while off or shooting
            packet.put("tableRPS", lut.shooterRPS);
            packet.put("power", shooter.getShooterMotor().getPower());
            packet.put("voltage", SharedData.getVoltage());
            packet.put("hood", hoodPosition);
            packet.put("distanceMM", distanceMM);
            packet.put("turretOffsetDeg", TURRET_OFFSET_DEG);
            packet.put("feedTargetRPS", IntakeConfig.FEED_RPS);
            packet.put("feedFrontRPS", intake.getModule(IntakeSide.FRONT).getRPS());
            packet.put("feedBackRPS", intake.getModule(IntakeSide.BACK).getRPS());
            dashboard.sendTelemetryPacket(packet);

            if (nowMs - lastShooterLogMs >= SHOOTER_LOG_MS) {
                lastShooterLogMs = nowMs;
                logEvent(String.format("event=shooter rps=%.2f targetRps=%.2f on=%b power=%.3f voltage=%.2f hood=%.4f distanceMm=%.0f shooterInRange=%b aligned=%b shooting=%b rpsA=%.2f rpsB=%.2f balls=%d lutMode=%b lutRps=%.2f lutHood=%.4f rpsTrim=%.2f hoodTrim=%.4f feedRps=%.2f powerA=%.2f powerB=%.2f kf=%.5f kp=%.4f",
                        shooter.getRPS(), targetRPS, shooterOn, shooter.getShooterMotor().getPower(), SharedData.getVoltage(), hoodPosition, distanceMM,
                        rpsLoop.isWithinRange(), turretAutoAlignTeleOp.isWithinRange(), shooting,
                        intake.getModule(IntakeSide.FRONT).getRPS(), intake.getModule(IntakeSide.BACK).getRPS(), intake.getBallCount(),
                        lutMode, lut.shooterRPS, lut.hoodPosition, rpsTrim, hoodTrim, IntakeConfig.FEED_RPS,
                        intake.getModule(IntakeSide.FRONT).getPower(), intake.getModule(IntakeSide.BACK).getPower(), ShooterConfig.kf, ShooterConfig.kp));
            }

            if (!trimTurret && buttonY) {
                if (shooting) {
                    message = "Shot still running: press Y after it ends";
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
            boolean transferReady = transferA.isAtRPS(IntakeConfig.FEED_RPS, IntakeConfig.FEED_RPS_TOLERANCE)
                    && transferB.isAtRPS(IntakeConfig.FEED_RPS, IntakeConfig.FEED_RPS_TOLERANCE);
            boolean transferMaxed = Math.max(transferA.getPower(), transferB.getPower()) >= 0.99;
            Position telePose = SharedData.getOdometryWheelIMUPosition();
            if (!message.isEmpty()) {
                telemetry.addLine(">> " + message);
            }
            String shotState = "idle";
            if (shooting && shot.getOpenStopper().getHasStarted()) {
                shotState = "FEEDING";
            } else if (shooting) {
                shotState = "waiting for" + (shot.getShooterReady().getIsDone() ? "" : " shooter")
                        + (turretAutoAlignTeleOp.isWithinRange() ? "" : " turret") + (shot.getIntakeReady().getIsDone() ? "" : " transfer");
            }
            telemetry.addData("Shot", shotState);
            telemetry.addData("Mode", "%s, shooter %s", lutMode ? "LUT" : "MANUAL", shooterOn ? "ON" : "OFF");

            if (SHOW_DETAILS) {
                telemetry.addLine("--- SHOOTER ---");
                telemetry.addData("RPS", "%.1f / %.2f  %s%s", shooter.getRPS(), targetRPS, rpsLoop.isWithinRange() ? "OK" : "out", typedRps > 0 ? "  TYPED" : "");
                telemetry.addData("Hood", "%.4f%s", hoodPosition, typedHood > 0 ? "  TYPED" : "");
                telemetry.addData("Table here", "%.2f RPS, hood %.4f", lut.shooterRPS, lut.hoodPosition);
                if (lutMode) {
                    telemetry.addData("Trim", "RPS %+.2f, hood %+.4f", rpsTrim, hoodTrim);
                }
                telemetry.addData("Transfer", "%.1f, %.1f / %.1f  %s%s", transferA.getRPS(), transferB.getRPS(), IntakeConfig.FEED_RPS,
                        transferReady ? "OK" : "out", transferMaxed ? "  MAXED" : "");
                telemetry.addData("Balls", "%d, flower %s", intake.getBallCount(), flowerDown ? "DOWN" : "UP");

                telemetry.addLine("--- AIM ---");
                telemetry.addData("Cell", "%s, %.0f mm, bearing %.0f deg", cellFacing(hiveTarget) > 0 ? "A" : "B", distanceMM,
                        bearingDeg(hiveTarget, telePose));
                telemetry.addData("Turret offset", "%+.2f deg, table %+.2f", TURRET_OFFSET_DEG,
                        TurretAutoAlign.bearingTurretOffsetDeg(hiveTarget, telePose.toPoint()));
                telemetry.addData("Turret", "%.1f deg  %s", turret.getAngleDeg(),
                        turret.isClamped() ? "AT LIMIT" : turretAutoAlignTeleOp.isWithinRange() ? "OK" : "moving");
                telemetry.addData("Pose", "%.0f, %.0f, %.1f deg", telePose.getX(), telePose.getY(), Math.toDegrees(telePose.getTheta()));
            } else {
                telemetry.addData("RPS", "%.1f / %.2f  %s", shooter.getRPS(), targetRPS, rpsLoop.isWithinRange() ? "OK" : "out");
                telemetry.addData("Aim", "%.0f mm, offset %+.2f deg%s", distanceMM, TURRET_OFFSET_DEG, turret.isClamped() ? "  AT LIMIT" : "");
            }

            if (lastShot != null) {
                telemetry.addLine("--- LAST SHOT #" + shotNumber + (lastSaved ? " (saved) ---" : " (saves on next LB) ---"));
                telemetry.addData("Made", (madeCount < 0 ? "NOT MARKED" : String.valueOf(madeCount))
                        + (shotBallsLoaded > 0 ? " of " + shotBallsLoaded : ""));
                telemetry.addData("Missed", "left %d, right %d, high %d, low %d", missLeft, missRight, missHigh, missShort);
                if (lastShooterTimedOut || lastTransferTimedOut) {
                    telemetry.addLine("SUSPECT:" + (lastShooterTimedOut ? " shooter" : "") + (lastTransferTimedOut ? " transfer" : "") + " timed out");
                }
            }
            if (SHOW_CONTROLS) {
                telemetry.addLine("--- CONTROLS ---");
                showControls(lutMode);
            }
            telemetry.update();
        }

        TurretConfig.TURRET_OFFSET_DEG = 0; // static: don't leak the trim (or the feed target / comp) into TeleOp
        IntakeConfig.FEED_RPS = feedRpsAtStart;
        IntakeConfig.FEED_RPS_COMP_ON = feedCompAtStart;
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
        if (!line.startsWith("event=shooter ") && !line.startsWith("event=turret ")) {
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
        return String.format(java.util.Locale.US, "%s,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%d,%d,%d,%.4f,%.4f,%.5f,%s",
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
