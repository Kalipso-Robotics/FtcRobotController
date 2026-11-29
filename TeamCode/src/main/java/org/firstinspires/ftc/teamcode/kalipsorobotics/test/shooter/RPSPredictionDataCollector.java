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
 *    The trim stays when you drive to a new spot: reset it (L-stick click) when you move.
 *
 *  AIM
 *    LT + dpad left / right   aim spot -/+ AIM_SHIFT_STEP_MM along the Cell width (driver's view), on top of the
 *                             bearing slide TeleOp / auto use. Only the turret moves; distance / RPS / hood stay on center.
 *    LT + R-stick click       aim spot back to the plain slide point (= what TeleOp / auto aim at)
 *
 *  OTHER
 *    LT + Y / LT + X          transfer RPS +/- 1 (IntakeConfig.FEED_RPS, reset at Stop: copy by hand)
 *    LT + L-stick click       flower down / up (hold RT first);  GP2 left stick: flower like TeleOp
 *    feed RPS comp            Dashboard: IntakeConfig.FEED_RPS_COMP_ON
 *
 *  OUTPUT (adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/)
 *    RPSPredictionData_*.csv  one row per shot: RPS/hood/trims, distance, RobotX/Y/Heading, PivotX/Y, BearingDeg,
 *                             aim columns, velocity, BallsLoaded, Made, MissLeft/Right/High/Short (Short = too low)
 *    LUTRows_*.csv            paste-ready shooterData rows (distance, rps, hood, FEED_RPS) // made n/loaded
 *    ShotLog_*.csv            every shot + every mark change as it happens (crash-safe backup; last line per n wins)
 *    KLog tag Test_Shooter    event=shotDone / shotMarked / saved / lutRow / aimShiftSet / lutTrimSet / turret / shooter
 * =====================================================================================================================
 */
package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.kalipsorobotics.PID.PIDFController;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.FieldOrientedDriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer;

/**
 * Shot-table rows: the flywheel runs through ShooterRun in SHOOT_USING_TARGET_RPS_HOOD at the set target RPS and hood
 * (the same loop TeleOp uses: goToRPS = kF * target + kP * error, voltage compensated, plus bang-bang and hood
 * compensation), so ShooterConfig.kf / kp are live. Dashboard edits apply next loop.
 * Output: RobotLogs/RPSPredictionData_*.csv with CurrentRPS,CurrentPower,CurrentVoltage,HoodPosition,DistanceToTargetMM,
 * TargetX,TargetY (the Hive Cell center), TurretOffsetDeg, AimX,AimY (the spot the turret actually aimed at: the Cell center
 * moved AimShiftMm along the Cell's width, then swung around the pivot by TurretOffsetDeg if the Dashboard set one),
 * AimShiftMm (+ = to the right as the driver faces the Cell), BearingDeg (pivot vs the Cell's outward centerline, + = robot at higher x),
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
 * units), HiveUpCell (last camera sighting, "unknown" without one). Marks: BallsLoaded, Made, MissLeft/Right/High/Short.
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
@TeleOp(name = "RPS Prediction Data Collector", group = "Test")
public class RPSPredictionDataCollector extends KOpMode {
    public static final String TAG = "Test_Shooter";
    public static double TURRET_TOLERANCE_DEG = 2;
    private static final double RPS_STEP_BIG = 2;
    private static final double RPS_STEP_SMALL = 0.5;
    private static final double HOOD_STEP = 0.005;
    private static final double HOOD_STEP_FINE = 0.001;
    public static double AIM_SHIFT_STEP_MM = 10;
    private static final double AIM_SHIFT_MAX_MM = 254; // half the Cell opening's 20 in width
    private static final double TRANSFER_RPS_STEP = 1; // ~4% of the transfer's ~27 RPS free speed
    private static final long TURRET_LOG_MS = 250;
    private static final long SHOOTER_LOG_MS = 100; // faster than the turret: shows the RPS dip during a feed
    // LUT tune mode steps (Dashboard-editable)
    public static double LUT_RPS_STEP = 0.5;
    public static double LUT_RPS_STEP_FINE = 0.1;
    public static double LUT_HOOD_STEP = 0.002;
    public static double LUT_HOOD_STEP_FINE = 0.0005;
    public static int MAX_MADE = 4; // made-count ceiling (intake holds 4)
    private static final double FLOWER_STICK_DEADBAND = 0.05; // same as TeleOp

    private static final String[] LUT_CONTROLS = {
            "LUT MODE (R-stick click: back to manual)   target = LUT(distance) + trim",
            "dpad up/down: RPS trim +/-" + LUT_RPS_STEP + "   A/B: RPS trim +/-" + LUT_RPS_STEP_FINE,
            "dpad right/left: hood trim +/-" + LUT_HOOD_STEP + "   LT hold + A/B: hood trim +/-" + LUT_HOOD_STEP_FINE,
            "L-stick click: trims to 0   X: shooter on/off   RT hold: intake",
            "LB: shoot / cancel (saves the previous shot)   LT hold + RB/Back: made +1/-1   Y: save now (optional)",
            "LT hold + dpad up/down: last shot too HIGH / too LOW   GP2 dpad: miss L/R/high/low, GP2 B clears",
            "RB / Back: rezero   LT hold + dpad L/R: aim spot   LT hold + R-stick click: aim back to slide   LT hold + Y/X: transfer RPS",
            "LT hold + L-stick click: flower down/up (RT first)   GP2 left stick: flower",
    };

    private static final String[] CONTROLS = {
            "sticks: field-centric drive   turret auto-aims at the Hive",
            "dpad up/down: target RPS +/-" + RPS_STEP_BIG + "   A/B: target RPS +/-" + RPS_STEP_SMALL,
            "dpad right/left: hood +/-" + HOOD_STEP + "   LT hold + A/B: hood +/-" + HOOD_STEP_FINE,
            "X: shooter on/off   RT hold: intake",
            "LB: shoot / cancel (waits for shooter + turret + transfer; saves the previous shot)   Y: save now (optional)",
            "LT hold + RB / Back: last shot made +1 / -1   LT hold + dpad up/down: last shot too HIGH / too LOW",
            "RB: rezero odometry (loading-zone corner, facing +x)   Back: far corner, facing +x",
            "LT hold + dpad left/right: aim spot -/+" + AIM_SHIFT_STEP_MM + " mm (driver's view)   LT hold + R-stick click: back to slide",
            "LT hold + Y/X: transfer RPS +/-" + TRANSFER_RPS_STEP + "   feed RPS comp: Dashboard IntakeConfig.FEED_RPS_COMP_ON",
            "R-stick click: LUT tune mode (track the table + fine trim)",
            "LT hold + L-stick click: flower down/up (intake side must be down: RT)   GP2 left stick: flower",
    };

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        Shooter shooter = new Shooter(opModeUtilities);
        PIDFController pidf = shooter.getShooterMotor().getPIDFController();
        Intake intake = new Intake(opModeUtilities); // same as TeleOp: both sides + the flower (flowerPivot) on ModuleConfig.FLOWER_SIDE
        FlowerMech flower = intake.getFlower();
        Stopper stopper = new Stopper(opModeUtilities);
        Turret turret = Turret.getInstance(opModeUtilities);
        FieldOrientedDriveAction driveAction = new FieldOrientedDriveAction(driveTrain, imuModule);
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, null); // keeps the pose from auto, else the corner

        TurretConfig.TURRET_OFFSET_DEG = 0;
        double feedRpsAtStart = IntakeConfig.FEED_RPS;
        boolean feedCompAtStart = IntakeConfig.FEED_RPS_COMP_ON;
        turretAutoAlignTeleOp = new TurretAutoAlign(opModeUtilities, turret); // follows SharedData.getTargetPoint(); updateActions() ticks it
        turretAutoAlignTeleOp.setTurretRunMode(TurretRunMode.RUN_USING_ODOMETRY);
        turretAutoAlignTeleOp.setToleranceDeg(TURRET_TOLERANCE_DEG);
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        flower.getServo().setPosition(FlowerMech.UP_POS); // start up: the interlock only lets it down once its intake side is down
        KLog.d(TAG, () -> String.format("event=turretConfig degPerServoDeg=%.4f servoRangeDeg=%.1f zeroPos=%.3f dir=%d limitsDeg=%.1f..%.1f pivot=%s startPose=%s",
                TurretConfig.TURRET_DEG_PER_SERVO_DEG, TurretConfig.SERVO_RANGE_DEG, TurretConfig.SERVO_ZERO_POS,
                TurretConfig.SERVO_DIRECTION, TurretConfig.MIN_TURRET_DEG, TurretConfig.MAX_TURRET_DEG, TurretConfig.ROBOT_REL_TURRET_POINT,
                SharedData.getOdometryWheelIMUPosition()));
        long lastTurretLogMs = 0;
        long lastShooterLogMs = 0;

        KFileWriter fileWriter = new KFileWriter("RPSPredictionData", opModeUtilities);
        fileWriter.writeLine("CurrentRPS,CurrentPower,CurrentVoltage,HoodPosition,DistanceToTargetMM,TargetX,TargetY,TurretOffsetDeg,AimX,AimY,AimShiftMm,BearingDeg,FeedRPS,TargetRPS,FeedRpsComp,TransferTimedOut,LutMode,LutRPS,LutHood,RpsTrim,HoodTrim,RobotX,RobotY,HeadingDeg,TurretDeg,Cell,PivotX,PivotY,AimDistMM,FieldAngleToCenterDeg,FieldAngleToAimDeg,AimAngleOffsetDeg,LateralAimMm,TurretWantDeg,TurretDeltaDeg,TurretClamped,TurretAligned,TurretMoving,VelX,VelY,VelTheta,HiveUpCell,BallsLoaded,Made,MissLeft,MissRight,MissHigh,MissShort");
        flush(fileWriter);
        KFileWriter lutRowWriter = new KFileWriter("LUTRows", opModeUtilities);
        lutRowWriter.writeLine("// paste into ShooterInterpolationConfig.shooterData (distanceMM, rps, hood, intakeRPS); keep sorted by distance");
        flush(lutRowWriter);
        // Every shot, automatically (no Y): one line when it ends, one per LT + RB / Back mark (the last line per n wins).
        // Survives logcat rotation, unlike the KLog lines.
        KFileWriter shotLogWriter = new KFileWriter("ShotLog", opModeUtilities);
        shotLogWriter.writeLine("n,event,ShooterTimedOut,CurrentRPS,CurrentPower,CurrentVoltage,HoodPosition,DistanceToTargetMM,TargetX,TargetY,TurretOffsetDeg,AimX,AimY,AimShiftMm,BearingDeg,FeedRPS,TargetRPS,FeedRpsComp,TransferTimedOut,LutMode,LutRPS,LutHood,RpsTrim,HoodTrim,RobotX,RobotY,HeadingDeg,TurretDeg,Cell,PivotX,PivotY,AimDistMM,FieldAngleToCenterDeg,FieldAngleToAimDeg,AimAngleOffsetDeg,LateralAimMm,TurretWantDeg,TurretDeltaDeg,TurretClamped,TurretAligned,TurretMoving,VelX,VelY,VelTheta,HiveUpCell,BallsLoaded,Made,MissLeft,MissRight,MissHigh,MissShort,LutRow");
        flush(shotLogWriter);
        boolean lastShooterTimedOut = false;

        double targetRPS = 38;
        double hoodPosition = 0.25;
        shooter.getHood().setPosition(hoodPosition);
        // ShootAllAction needs a ShooterRun; updateActions() ticks it (KOpMode.shooterRun). STOP until X turns it on.
        ShooterRun rpsLoop = new ShooterRun(opModeUtilities, shooter, 0, hoodPosition);
        rpsLoop.stop();
        shooterRun = rpsLoop;
        Point hiveTarget = null;
        double aimShiftMm = 0; // + = right as the driver faces the Cell
        String lastShot = null; // complete row, ready for Y
        String pendingShot = null; // row of the shot being fed: TransferTimedOut is added when the shot ends
        String lastTransferGate = "none yet";
        boolean flowerDown = false;
        String message = "";
        boolean shooterOn = false;
        ShootAllAction shot = null;
        boolean wasShooting = false;
        // LUT tune mode
        boolean lutMode = true; // start on the table; manual 0.25 hood shot low into the HIVE bottom everywhere (2026-11-28)
        double rpsTrim = 0;
        double hoodTrim = 0;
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

        for (String line : CONTROLS) {
            telemetry.addLine(line);
        }
        telemetry.addLine("Press PLAY to start");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            hiveTarget = SharedData.getTargetPoint();
            double distanceMM = ShooterRun.getDistanceToTargetFromCurrentPos(hiveTarget); // turret pivot to Cell, same call that reads the table
            Point aimPoint = aimPoint(hiveTarget, aimShiftMm, SharedData.getOdometryWheelIMUPosition());
            turretAutoAlignTeleOp.setTargetPoint(aimPoint); // turret only: distance / RPS / hood stay on the Cell center
            boolean ltHeld = gamepad1.left_trigger > 0.1;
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
                KLog.d(TAG, () -> "event=shotMarked n=" + n + " row=" + row);
                shotLogWriter.writeLine(n + ",marked," + (lastShooterTimedOut ? 1 : 0) + "," + row + ",\"" + lastLutRow + "\"");
                flush(shotLogWriter);
            }
            if (!ltHeld && rightBumper) {
                setLastZeroAction(new ResetOdometryToPos(new Position(FieldConfig.CORNER_ZERO_POSITION))); // updateActions() applies it
                message = "Rezeroed to corner " + FieldConfig.CORNER_ZERO_POSITION;
                KLog.d(TAG, () -> "event=rezero from=" + SharedData.getOdometryWheelIMUPosition() + " to=" + FieldConfig.CORNER_ZERO_POSITION);
            }
            if (!ltHeld && backButton) {
                setLastZeroAction(new ResetOdometryToPos(new Position(FieldConfig.FAR_CORNER_ZERO_POSITION)));
                message = "Rezeroed to far corner " + FieldConfig.FAR_CORNER_ZERO_POSITION;
                KLog.d(TAG, () -> "event=rezero from=" + SharedData.getOdometryWheelIMUPosition() + " to=" + FieldConfig.FAR_CORNER_ZERO_POSITION);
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
                        KLog.d(TAG, "event=flowerRefused reason=intakeSideNotDown");
                    }
                } else {
                    flowerDown = flowerWantDown;
                    flower.getServo().setTargetPosition(flowerDown ? FlowerMech.DOWN_POS : FlowerMech.UP_POS);
                    boolean d = flowerDown;
                    KLog.d(TAG, () -> "event=flowerSet down=" + d + " pos=" + (d ? FlowerMech.DOWN_POS : FlowerMech.UP_POS));
                }
            }
            IShooterPredictor.ShooterParams lut = shooter.getPrediction(distanceMM); // same table + offsets TeleOp uses
            if (toggleLut) {
                lutMode = !lutMode;
                if (lutMode) {
                    rpsTrim = 0;
                    hoodTrim = 0;
                    message = "LUT mode ON: tracking the table, trims 0";
                } else {
                    message = "LUT mode off: manual, holding " + String.format("%.2f RPS / %.4f hood", targetRPS, hoodPosition);
                }
                boolean on = lutMode;
                KLog.d(TAG, () -> String.format("event=lutModeToggle on=%b distanceMm=%.0f lutRps=%.2f lutHood=%.4f",
                        on, distanceMM, lut.shooterRPS, lut.hoodPosition));
            }
            double shiftBefore = aimShiftMm;
            if (trimTurret && dpadLeft) {
                aimShiftMm -= AIM_SHIFT_STEP_MM;
            }
            if (trimTurret && dpadRight) {
                aimShiftMm += AIM_SHIFT_STEP_MM;
            }
            if (ltHeld && rightStickClick) {
                aimShiftMm = 0;
            }
            aimShiftMm = MathFunctions.clamp(Math.round(aimShiftMm * 10) / 10.0, -AIM_SHIFT_MAX_MM, AIM_SHIFT_MAX_MM);
            if (aimShiftMm != shiftBefore) {
                Position shiftPose = SharedData.getOdometryWheelIMUPosition();
                aimPoint = aimPoint(hiveTarget, aimShiftMm, shiftPose);
                turretAutoAlignTeleOp.setTargetPoint(aimPoint);
                Point a = aimPoint;
                double sh = aimShiftMm;
                double b = bearingDeg(hiveTarget, shiftPose);
                double slide = TurretAutoAlign.hiveAimPoint(hiveTarget, shiftPose.toPoint()).getX() - hiveTarget.getX();
                KLog.d(TAG, () -> String.format("event=aimShiftSet shiftMm=%.1f slideDxMm=%.1f aim=(%.1f,%.1f) bearingDeg=%.1f",
                        sh, slide, a.getX(), a.getY(), b));
            }
            if (trimTurret && (buttonX || buttonY)) {
                // floor at one step: <= 0 would drop PushBall back to open loop
                IntakeConfig.FEED_RPS = Math.max(TRANSFER_RPS_STEP,
                        IntakeConfig.FEED_RPS + (buttonY ? TRANSFER_RPS_STEP : -TRANSFER_RPS_STEP));
                KLog.d(TAG, () -> "event=transferRpsSet rps=" + IntakeConfig.FEED_RPS);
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
                KLog.d(TAG, () -> String.format("event=turret x=%.0f y=%.0f headingDeg=%.1f target=(%.0f,%.0f) fieldAimDeg=%.1f wantDeg=%.1f turretDeg=%.1f servoPos=%.4f clamped=%b moving=%b aligned=%b",
                        pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()), target.getX(), target.getY(), fieldAimDeg,
                        Math.toDegrees(turretAutoAlignTeleOp.getTargetAngleRad()), turret.getAngleDeg(),
                        Turret.servoPosFromTurretDeg(turret.getAngleDeg()), turret.isClamped(), turret.isMoving(),
                        turretAutoAlignTeleOp.isWithinRange()));
            }

            if (lutMode) {
                double rpsTrimBefore = rpsTrim;
                double hoodTrimBefore = hoodTrim;
                if (!trimTurret && dpadUp) {
                    rpsTrim += LUT_RPS_STEP;
                }
                if (!trimTurret && dpadDown) {
                    rpsTrim -= LUT_RPS_STEP;
                }
                if (!trimTurret && buttonA) {
                    rpsTrim += LUT_RPS_STEP_FINE;
                }
                if (!trimTurret && buttonB) {
                    rpsTrim -= LUT_RPS_STEP_FINE;
                }
                if (!trimTurret && dpadRight) {
                    hoodTrim += LUT_HOOD_STEP;
                }
                if (!trimTurret && dpadLeft) {
                    hoodTrim -= LUT_HOOD_STEP;
                }
                if (trimTurret && buttonA) {
                    hoodTrim += LUT_HOOD_STEP_FINE;
                }
                if (trimTurret && buttonB) {
                    hoodTrim -= LUT_HOOD_STEP_FINE;
                }
                if (resetTrim) {
                    rpsTrim = 0;
                    hoodTrim = 0;
                }
                // round away float drift so 0.1 steps read as 0.1 (4 dp for hood steps of 0.0005)
                rpsTrim = Math.round(rpsTrim * 100) / 100.0;
                hoodTrim = Math.round(hoodTrim * 10000) / 10000.0;
                targetRPS = MathFunctions.clamp(lut.shooterRPS + rpsTrim, 0, ShooterInterpolationConfig.MAX_RPS);
                hoodPosition = MathFunctions.clamp(lut.hoodPosition + hoodTrim, ShooterInterpolationConfig.MIN_HOOD, ShooterInterpolationConfig.MAX_HOOD);
                if (rpsTrim != rpsTrimBefore || hoodTrim != hoodTrimBefore) {
                    double rt = rpsTrim, ht = hoodTrim, r = targetRPS, h = hoodPosition;
                    KLog.d(TAG, () -> String.format("event=lutTrimSet distanceMm=%.0f lutRps=%.2f rpsTrim=%.2f targetRps=%.2f lutHood=%.4f hoodTrim=%.4f hood=%.4f",
                            distanceMM, lut.shooterRPS, rt, r, lut.hoodPosition, ht, h));
                }
            } else {
                double rpsBefore = targetRPS;
                if (!trimTurret && dpadUp) {
                    targetRPS += RPS_STEP_BIG;
                }
                if (!trimTurret && dpadDown) {
                    targetRPS -= RPS_STEP_BIG;
                }
                if (!trimTurret && buttonA) {
                    targetRPS += RPS_STEP_SMALL;
                }
                if (!trimTurret && buttonB) {
                    targetRPS -= RPS_STEP_SMALL;
                }
                targetRPS = MathFunctions.clamp(targetRPS, 0, ShooterInterpolationConfig.MAX_RPS);
                if (targetRPS != rpsBefore) {
                    double r = targetRPS;
                    KLog.d(TAG, () -> "event=targetRpsSet targetRps=" + r);
                }
            }
            if (!trimTurret && buttonX) {
                shooterOn = !shooterOn;
                if (!shooterOn && isPending(shot)) {
                    shot = cancelShot(shot, stopper, intake);
                    message = "Shot cancelled: shooter off";
                }
                boolean on = shooterOn;
                KLog.d(TAG, () -> "event=shooterToggle on=" + on);
            }

            if (!lutMode) { // LUT mode set the hood above
                double hoodBefore = hoodPosition;
                if (!trimTurret && dpadRight) {
                    hoodPosition += HOOD_STEP;
                }
                if (!trimTurret && dpadLeft) {
                    hoodPosition -= HOOD_STEP;
                }
                if (trimTurret && buttonA) {
                    hoodPosition += HOOD_STEP_FINE;
                }
                if (trimTurret && buttonB) {
                    hoodPosition -= HOOD_STEP_FINE;
                }
                hoodPosition = MathFunctions.clamp(hoodPosition, ShooterInterpolationConfig.MIN_HOOD, ShooterInterpolationConfig.MAX_HOOD);
                if (hoodPosition != hoodBefore) {
                    double h = hoodPosition;
                    KLog.d(TAG, () -> "event=hoodSet hood=" + h);
                }
            }
            if (!shooterOn) {
                shooter.getHood().setPosition(hoodPosition); // when on, ShooterRun drives the hood (with its RPS compensation)
            }

            boolean shooting = isPending(shot);
            // Record the row the moment the stopper starts opening: shooter, turret and transfer were all ready.
            if (shooting && pendingShot == null && shot.getOpenStopper().getHasStarted()) {
                Position shotPose = SharedData.getOdometryWheelIMUPosition();
                Point aim = TurretAutoAlign.offsetTargetPoint(turretAutoAlignTeleOp.getTargetPoint(), shotPose, TurretConfig.TURRET_OFFSET_DEG);
                pendingShot = String.format("%.2f,%.3f,%.2f,%.4f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%d",
                        shooter.getRPS(), shooter.getShooterMotor().getPower(), getBatteryVoltage(), shotHood, distanceMM,
                        hiveTarget.getX(), hiveTarget.getY(), TurretConfig.TURRET_OFFSET_DEG, aim.getX(), aim.getY(),
                        aimShiftMm, bearingDeg(hiveTarget, shotPose), IntakeConfig.FEED_RPS, shotTargetRPS,
                        IntakeConfig.FEED_RPS_COMP_ON ? 1 : 0);
                Position pose = SharedData.getOdometryWheelIMUPosition(); // pose + turret: separate odometry drift from turret calibration on aim misses
                pendingLutCols = String.format("%d,%.2f,%.4f,%.2f,%.4f,%.0f,%.0f,%.1f,%.1f", shotLutMode ? 1 : 0, shotLutRPS, shotLutHood, shotRpsTrim, shotHoodTrim,
                        pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()), turretAutoAlignTeleOp.getTurret().getAngleDeg());
                // shooterData row that reproduces this shot: Shooter.getPrediction adds these offsets back on
                lastLutRow = String.format("%.0f, %.2f, %.4f, FEED_RPS,", distanceMM,
                        shotTargetRPS - ShooterInterpolationConfig.rpsOffset,
                        shotHood - ShooterInterpolationConfig.hoodOffset - ShooterInterpolationConfig.HOOD_INIT_OFFSET);
                pendingAimCols = aimColumns(hiveTarget, turretAutoAlignTeleOp.getTargetPoint(), shotPose, turretAutoAlignTeleOp, turret);
                String s = pendingShot + " lut=" + pendingLutCols + " aim=" + pendingAimCols;
                KLog.d(TAG, () -> "event=shotRecorded row=" + s);
            }
            if (wasShooting && !shooting) {
                if (pendingShot == null) {
                    message = "Not fed: shooter or turret not ready in time (ShootAllAction abort), nothing recorded";
                    KLog.d(TAG, "event=shotAborted");
                } else {
                    boolean transferTimedOut = shot.intakeTimedOut();
                    lastShot = pendingShot + "," + (transferTimedOut ? 1 : 0) + "," + pendingLutCols + "," + pendingAimCols;
                    lastSaved = false;
                    message = "Shot done: mark it (LT+RB made, LT+dpad up/down high/low), then just LB again";
                    pendingShot = null;
                    pendingLutCols = null;
                    pendingAimCols = null;
                    lastTransferGate = transferTimedOut ? "TIMED OUT: fed with the transfer out of tolerance (suspect row)" : "ok, in tolerance";
                    shotNumber++;
                    // Every shot goes to KLog, no Y needed: same columns as the CSV, Made=-1 until marked (event=shotMarked)
                    String row = lastShot + "," + shotBallsLoaded + ",-1,0,0,0,0";
                    int n = shotNumber;
                    String lr = lastLutRow;
                    lastShooterTimedOut = shot.getShooterReady().timedOut(); // fired after SHOOTER_READY_TIMEOUT_MS: suspect row
                    boolean sto = lastShooterTimedOut;
                    KLog.d(TAG, () -> "event=shotDone n=" + n + " shooterTimedOut=" + sto + " transferTimedOut=" + transferTimedOut + " row=" + row + " lutRow=" + lr);
                    shotLogWriter.writeLine(n + ",done," + (sto ? 1 : 0) + "," + row + ",\"" + lr + "\"");
                    flush(shotLogWriter);
                }
                turretAutoAlignTeleOp.setTurretRunMode(TurretRunMode.RUN_USING_ODOMETRY); // ShootAllAction stops it once the stopper opens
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
                    shotRpsTrim = lutMode ? rpsTrim : 0;
                    shotHoodTrim = lutMode ? hoodTrim : 0;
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
                boolean on = shooting;
                KLog.d(TAG, () -> "event=shotButton shooting=" + on);
            }

            if (!shooting) {
                if (gamepad1.right_trigger > 0.1) {
                    intake.lower();
                    if (false/*IntakeConfig.FEED_RPS > 0*/) {
                        // same closed loop and target as PushBall's feed, so LT + Y/X changes this too
                        intake.getModule(IntakeSide.FRONT).runRPS(IntakeConfig.FEED_RPS);
                        intake.getModule(IntakeSide.BACK).runRPS(IntakeConfig.FEED_RPS);
                    } else {
                        intake.run(1.0); // closed loop off in IntakeConfig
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

            if (nowMs - lastShooterLogMs >= SHOOTER_LOG_MS) {
                lastShooterLogMs = nowMs;
                boolean on = shooterOn;
                boolean shootingNow = shooting;
                double h = hoodPosition;
                double tr = targetRPS;
                boolean lm = lutMode;
                double rt = rpsTrim, ht = hoodTrim;
                KLog.d(TAG, () -> String.format("event=shooter rps=%.2f targetRps=%.2f on=%b power=%.3f voltage=%.2f hood=%.4f distanceMm=%.0f shooterInRange=%b aligned=%b shooting=%b rpsA=%.2f rpsB=%.2f balls=%d lutMode=%b lutRps=%.2f lutHood=%.4f rpsTrim=%.2f hoodTrim=%.4f",
                        shooter.getRPS(), tr, on, shooter.getShooterMotor().getPower(), SharedData.getVoltage(), h, distanceMM,
                        rpsLoop.isWithinRange(), turretAutoAlignTeleOp.isWithinRange(), shootingNow,
                        intake.getModule(IntakeSide.FRONT).getRPS(), intake.getModule(IntakeSide.BACK).getRPS(), intake.getBallCount(),
                        lm, lut.shooterRPS, lut.hoodPosition, rt, ht));
            }

            if (!trimTurret && buttonY) {
                if (shooting) {
                    message = "Shot still running: press Y after it ends";
                    KLog.d(TAG, "event=saveRefused reason=shooting");
                } else if (lastShot != null) {
                    String row = shotRow(lastShot, shotBallsLoaded, madeCount, missLeft, missRight, missHigh, missShort);
                    String lutLine = lutLine(lastLutRow, madeCount, shotBallsLoaded);
                    saveShot(fileWriter, lutRowWriter, row, lutLine);
                    lastSaved = true;
                    message = (madeCount < 0 ? "SAVED UNMARKED (Made=-1): " : "SAVED: ") + row + "\nLUT row: " + lutLine;
                } else {
                    message = "Nothing to save: shoot with LB first";
                    KLog.d(TAG, "event=saveRefused reason=noShot");
                }
            }

            for (String line : lutMode ? LUT_CONTROLS : CONTROLS) {
                telemetry.addLine(line);
            }
            if (!message.isEmpty()) {
                telemetry.addLine(message);
            }
            telemetry.addData("Mode", lutMode ? "LUT TUNE" : "manual");
            telemetry.addData("LUT @ distance", "%.0f mm -> %.2f RPS / %.4f hood", distanceMM, lut.shooterRPS, lut.hoodPosition);
            if (lutMode) {
                telemetry.addData("Trim RPS / hood", "%+.2f / %+.4f", rpsTrim, hoodTrim);
                telemetry.addData("Target (LUT + trim)", "%.2f RPS / %.4f hood", targetRPS, hoodPosition);
            }
            telemetry.addData("Last LUT row (saved on next LB / Y / Stop)", lastLutRow == null ? "none" : lastLutRow);
            telemetry.addData("Last shot misses (LT+dpad up/down = HIGH/LOW, GP2 dpad, GP2 B clears)", "left %d  right %d  HIGH %d  LOW %d",
                    missLeft, missRight, missHigh, missShort);
            telemetry.addData("Last shot made (LT+RB +1 / LT+Back -1)", lastShot == null ? "-" :
                    (madeCount < 0 ? "NOT MARKED" : String.valueOf(madeCount)) + (shotBallsLoaded > 0 ? " of " + shotBallsLoaded + " loaded" : ""));
            if (!shooting) {
                telemetry.addData("Shot", "idle");
            } else if (shot.getOpenStopper().getHasStarted()) {
                telemetry.addData("Shot", "FEEDING");
            } else {
                telemetry.addData("Shot", "waiting: shooter %s  turret %s  transfer %s",
                        shot.getShooterReady().getIsDone() ? "READY" : "no", turretAutoAlignTeleOp.isWithinRange() ? "READY" : "no",
                        shot.getIntakeReady().getIsDone() ? (shot.intakeTimedOut() ? "TIMED OUT" : "READY") : "no");
            }
            telemetry.addData("Shooter in range (ShooterRun)", "%s  error %.2f RPS, tol %.2f, hold %.0f ms",
                    rpsLoop.isWithinRange() ? "IN TOL" : "out", targetRPS - shooter.getRPS(), rpsLoop.calculateRPSTolerance(), ShooterConfig.timeToStabilize);
            telemetry.addData("Shooter on / target RPS / power", "%b / %.1f / %.3f", shooterOn, targetRPS, shooter.getShooterMotor().getPower());
            telemetry.addData("kF / kP", "%.5f / %.4f", ShooterConfig.kf, ShooterConfig.kp);
            telemetry.addData("Transfer set RPS / tol", "%.1f / %.1f   timeout %.0f ms", IntakeConfig.FEED_RPS,
                    IntakeConfig.FEED_RPS_TOLERANCE, IntakeConfig.FEED_GATE_TIMEOUT_MS);
            telemetry.addData("Transfer in tol A / B", "%s / %s",
                    intake.getModule(IntakeSide.FRONT).isAtRPS(IntakeConfig.FEED_RPS, IntakeConfig.FEED_RPS_TOLERANCE) ? "IN TOL" : "out",
                    intake.getModule(IntakeSide.BACK).isAtRPS(IntakeConfig.FEED_RPS, IntakeConfig.FEED_RPS_TOLERANCE) ? "IN TOL" : "out");
            telemetry.addData("Last shot transfer gate", lastTransferGate);
            IntakeModule transferA = intake.getModule(IntakeSide.FRONT);
            IntakeModule transferB = intake.getModule(IntakeSide.BACK);
            telemetry.addData("Transfer actual RPS A / B", "%.2f / %.2f", transferA.getRPS(), transferB.getRPS());
            telemetry.addData("Transfer power A / B", "%.2f / %.2f%s", transferA.getPower(), transferB.getPower(),
                    Math.max(transferA.getPower(), transferB.getPower()) >= 0.99 ? "  MAXED: target above top speed, lower it" : "");
            telemetry.addData("Balls", intake.getBallCount());
            telemetry.addData("Flower", "%s  pos %.3f  (LT + L-stick click / GP2 left stick)", flowerDown ? "DOWN" : "UP",
                    flower.getServo().getPosition());
            telemetry.addData("Hood Position", "%.4f", hoodPosition);
            telemetry.addData("Current RPS", "%.2f", shooter.getRPS());
            telemetry.addData("Feed RPS comp (IntakeConfig)", "%s, %.2f transfer RPS per shooter RPS", IntakeConfig.FEED_RPS_COMP_ON ? "ON" : "off", IntakeConfig.FEED_RPS_COMP_GAIN);
            telemetry.addData("Turret target / delta", "%.1f / %.1f deg",
                    Math.toDegrees(turretAutoAlignTeleOp.getTargetAngleRad()), turretAutoAlignTeleOp.getDeltaAngleDeg());
            Position telePose = SharedData.getOdometryWheelIMUPosition();
            telemetry.addData("Aim spot (LT + dpad L/R)", "%+.0f mm %s on top of slide x%+.1f -> (%.0f, %.0f)   bearing %.1f deg",
                    aimShiftMm, aimShiftMm > 0 ? "right" : aimShiftMm < 0 ? "left" : "(slide only)",
                    TurretAutoAlign.hiveAimPoint(hiveTarget, telePose.toPoint()).getX() - hiveTarget.getX(),
                    aimPoint.getX(), aimPoint.getY(), bearingDeg(hiveTarget, telePose));
            if (TurretConfig.TURRET_OFFSET_DEG != 0) {
                telemetry.addData("Turret offset (Dashboard)", "%.1f deg", TurretConfig.TURRET_OFFSET_DEG);
            }
            telemetry.addData("Turret cmd / servo / clamped", "%.1f deg / %.4f / %b",
                    turret.getAngleDeg(), Turret.servoPosFromTurretDeg(turret.getAngleDeg()), turret.isClamped());
            telemetry.addData("Odometry pose", SharedData.getOdometryWheelIMUPosition());
            telemetry.addData("Target Cell", "%s (%.0f, %.0f)", hiveTarget == ShooterConfig.TARGET_POINT_1 ? "A (high y)" : "B (low y)",
                    hiveTarget.getX(), hiveTarget.getY());
            telemetry.addData("Turret to target (odometry)", "%.0f mm", distanceMM);
            telemetry.addData("Last shot", shooting ? "shooting..." : lastShot == null ? "none" : (lastSaved ? "SAVED " : "saves on next LB: ") + lastShot);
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
        KLog.d(TAG, "event=done file=RobotLogs/ pull: adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/");
        cleanupRobot();
    }

    /** Like TeleOp's stop, plus stopper closed and intake stopped: a cancel can land mid-feed. Returns null. */
    private ShootAllAction cancelShot(ShootAllAction shot, Stopper stopper, Intake intake) {
        shot.setIsDone(true);
        setLastShooterAction(null);
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        intake.stop();
        turretAutoAlignTeleOp.setTurretRunMode(TurretRunMode.RUN_USING_ODOMETRY);
        KLog.d(TAG, "event=shotCancelled");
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

    /** Aim columns for the CSV, read at release (see the class comment for each one). */
    private static String aimColumns(Point cell, Point aimSpot, Position pose, TurretAutoAlign align, Turret turret) {
        Point pivot = Turret.launcherPoint(pose);
        double toCenter = Math.atan2(cell.getY() - pivot.getY(), cell.getX() - pivot.getX());
        double toAim = Math.atan2(aimSpot.getY() - pivot.getY(), aimSpot.getX() - pivot.getX());
        // driver's right while looking from the pivot at the Cell center = (sin, -cos) of the line of fire
        double lateralMm = (aimSpot.getX() - cell.getX()) * Math.sin(toCenter) - (aimSpot.getY() - cell.getY()) * Math.cos(toCenter);
        Velocity v = SharedData.getOdometryWheelIMUVelocity();
        HiveTagLocalizer.Cell up = SharedData.getHiveUpCell();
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

    /**
     * The Cell's bearing-slid aim point (TurretAutoAlign.hiveAimPoint, same as TeleOp / auto) moved a further shiftMm along
     * the Cell's width (x), + = to the driver's right while facing the Cell. Facing Cell B (+y) right is +x; facing Cell A
     * (-y) right is -x. shiftMm = 0 aims exactly where TeleOp / auto would.
     */
    static Point aimPoint(Point cell, double shiftMm, Position robot) {
        Point slid = TurretAutoAlign.hiveAimPoint(cell, robot.toPoint());
        return new Point(slid.getX() - cellFacing(cell) * shiftMm, cell.getY());
    }

    /** Turret pivot's angle off the Cell's outward centerline, degrees; + = robot at higher x than the Cell. */
    static double bearingDeg(Point cell, Position pose) {
        Point launcher = Turret.launcherPoint(pose);
        return Math.toDegrees(Math.atan2(launcher.getX() - cell.getX(), (launcher.getY() - cell.getY()) * cellFacing(cell)));
    }

    /** A CSV row: the shot's columns plus its marks. */
    private static String shotRow(String shot, int balls, int made, int left, int right, int high, int low) {
        return shot + "," + balls + "," + made + "," + left + "," + right + "," + high + "," + low;
    }

    private static String lutLine(String lutRow, int made, int balls) {
        return lutRow + " // made " + (made < 0 ? "?" : String.valueOf(made)) + (balls > 0 ? "/" + balls : "");
    }

    private static void saveShot(KFileWriter csv, KFileWriter lutRows, String row, String lutLine) {
        csv.writeLine(row);
        flush(csv);
        lutRows.writeLine(lutLine);
        flush(lutRows);
        KLog.d(TAG, () -> "event=saved row=" + row);
        KLog.d(TAG, () -> "event=lutRow row=" + lutLine);
    }

    private static void flush(KFileWriter writer) {
        try {
            writer.flush();
        } catch (java.io.IOException e) {
            KLog.e(TAG, "event=flushFailed", e);
        }
    }
}
