package org.firstinspires.ftc.teamcode.kalipsorobotics.decode;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.*;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.AutoToBallsPathingAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.CollisionAvoid;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveController;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.FieldOrientedDriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.WallSquareGuide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FlowerMoveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.AutoFireGate;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.SotmGuard;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry.OctoQuadOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToPos;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.AutoFireConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.CollisionAvoidConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.DrivetrainConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;

import java.util.Locale;
import java.util.function.DoubleUnaryOperator;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.LoopMonitor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = " TeleOp Red")
public class TeleOpRed extends KOpMode {
    // Robot-centric is the default drive mode. Flip to true to drive field-oriented instead.
    private static final boolean USE_FIELD_ORIENTED_DRIVE = true;
    // false = no AprilTag thread, no rezero after shots, GP2 left-stick zero does nothing (use if the Limelight is unplugged).
    private static final boolean USE_LIMELIGHT = true;

    private boolean hasClosedStopperInnit = false;
    private DriveTrain driveTrain;
    private OctoQuadOdo octoQuadOdo;

    private Shooter shooter = null;
    private Intake intake = null;
    private Turret turret = null;
    private Stopper stopper = null;
    private SOTM sotm = null;

    protected ShootAllAction shootAllAction = null;


    AutoToBallsPathingAction flowerAssist = null; // GP1 X: drive to the nearest Flower and pick it up


    KServoAutoAction openStopper = null;
    KServoAutoAction closeStopper = null;


    DriveController driveAction = null;

    ResetOdometryToLimelight resetToLimelight = null;
    ResetOdometryToPos resetOdometryToPos = null;

    // Button state variables
    private boolean drivingSticksActive = false;
    private boolean slowDrivePressed = false;
    private boolean resetDriveForwardPressed = false;
    private boolean shootAllActionPressed = false;
    private boolean intakeRunHeld = false;
    private double intakePowerSent = Double.NaN; // last power handleIntake wrote; NaN = something else drove the motors
    private boolean intakeUpForShot = false;    // a shot raised the intakes: handleIntake lowers them once it is over
    private boolean intakeReversePressed = false;
    private int intakePivotStick = 0; // GP2 left stick: 1 = pushed up, -1 = pushed down, 0 = centered (edge-detected)
    private int intakePivotBand = 0; // debug: last logged GP2 left stick y, in quarter steps
    private boolean flowerDownToggle = false; // GP1 dpad down toggles: true = flower down
    private FlowerMoveAction flowerMove = null; // the current Flower move (made again only when the toggle changes)
    private Boolean flowerMoveIsDown = null;    // which way flowerMove goes (null = none made yet)
    private boolean stopShooterPressed = false;
    private boolean zeroLimelightPressed = false;
    private boolean zeroCornerPressed = false;
    private boolean zeroFarYCornerPressed = false;
    private boolean releaseStopperPressed = false;
    private boolean toggleTurretAlign = false;
    private boolean incrementRPSPressed;
    private boolean decrementRPSPressed;
    private boolean incrementHoodPressed;
    private boolean decrementHoodPressed;
    private boolean kGamepad2IsDpadLeftFirstPressed;
    private boolean kGamepad2IsDpadRightFirstPressed;
    private boolean setTurretOffset0Pressed;
    private boolean flowerAssistPressed;
    private boolean wallSquareEnabled = WallSquareGuide.ENABLED_DEFAULT; // GP1 B toggles
    private boolean toggleWallSquarePressed;
    private String wallSquareText = "on";
    private final CollisionAvoid collisionAvoid = new CollisionAvoid(); // pushes the robot off the Hive feet along field x
    private boolean collisionAvoidEnabled = CollisionAvoidConfig.ENABLED_DEFAULT; // GP1 right-stick click toggles
    private boolean toggleCollisionAvoidPressed;
    private String collisionAvoidText = "";
    // GP2 right-stick click: re-zero x/y to the Limelight after every shot. Manual rezero (GP2 left-stick click) works either way.
    private boolean autoReZeroEnabled = TELEOP_AUTO_REZERO_DEFAULT;
    private boolean toggleAutoReZeroPressed = false;

    // Auto fire (GP1 Y toggles): shoots by itself when AutoFireGate allows it, see updateAutoFire()
    private boolean autoFireEnabled = AutoFireConfig.ENABLED_DEFAULT;
    private boolean toggleAutoFirePressed = false;
    private boolean autoShotRunning = false; // the current shootAllAction was started by auto fire
    private boolean autoFireSpent = false;   // without a ball count: one shot, then the intake must run before the next
    private String autoFireText = "";
    private final ElapsedTime autoFireGoodTimer = new ElapsedTime(); // since the last loop that blocked a start
    // SOTM shot guard, see updateDriverShot()
    private ElapsedTime driverShotWaitTimer = null; // since LB, while its shot waits for a safe start; null = none waiting
    protected String sotmGuardText = "";
    private ElapsedTime shotCancelTimer = null; // since the last cancelled shot; null = none yet

    private Point hiveTarget = null; // the Hive Cell we aim at, see updateHiveTarget()
    private int shootCount = 0;
    // Shot-miss logging (GP2 right stick): flick = how the last shot missed. See logShotMiss().
    private boolean missStickLatched = false;
    private String lastShotSnapshot = "none"; // aim/shooter state when the last shot started
    private int lastShotSnapshotNumber = 0;
    private String lastMissText = "none"; // telemetry
    private String lastCornerZeroText = "none"; // telemetry: how far odometry was off at the last corner zero
    private double lastLoopTime = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    protected void initializeRobotConfig() {
        this.allianceColor = AllianceColor.RED;
        SharedData.setAllianceColor(allianceColor); // TeleOpBlue overrides this, so switching back to RED resets it
    }

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        KLog.d("TeleOp_Init", "Starting initializeRobot()");
        // ============== MODULES =================
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        driveTrain.setZeroPowerBehavior(DrivetrainConfig.TELEOP_ZERO_POWER_BEHAVIOR);
        turret = Turret.getInstance(opModeUtilities);
        intake = new Intake(opModeUtilities);
        AutoToBallsPathingAction.checkFlowerClearance();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);

        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        sleep(1000);
        // =========================================


        // ============== LONG RUNNING ACTIONS =================
        startBallCount(intake, stopper); // does nothing until the beam breaks are in the robot configuration
        ballCountAction.setPausesWhenIdle(true);
        // Keeps the pose from the auto (or the last OpMode). With none, starts where TwoTipSoloAuto does.
        octoQuadOdo = OctoQuadOdo.getInstance(opModeUtilities, new Position(TwoTipSoloAuto.ROBOT_START_POS));
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, null);
//        odometry.setShouldFallbackToWheelTheta(true);
        if (USE_LIMELIGHT) {
            aprilTagDetectionAction = new AprilTagDetectionAction(opModeUtilities, allianceColor);
            hiveStateDetectionAction = new HiveStateDetectionAction(aprilTagDetectionAction, turret, allianceColor);
            OpModeUtilities.runAprilTagExecutorService(aprilTagExecutorService, aprilTagDetectionAction, hiveStateDetectionAction);
        }
        sotm = new SOTM(opModeUtilities);
        driveAction = USE_FIELD_ORIENTED_DRIVE
                ? new FieldOrientedDriveAction(driveTrain, imuModule)
                : new DriveAction(driveTrain);
        // Both aim at the Hive Cell on the robot's end of the Hive; updateHiveTarget() keeps them on it every loop.
        hiveTarget = SharedData.getTargetPoint();
        shooterRun = new ShooterRun(opModeUtilities, shooter, hiveTarget);
        turretAutoAlignTeleOp = new TurretAutoAlign(opModeUtilities, turret);
        turretAutoAlignTeleOp.setTurretRunMode(TurretRunMode.STOP); // handleTurret() turns it on with the align toggle
        turretAutoAlignTeleOp.setTargetPoint(hiveTarget);
        SharedData.setSOTMActiveGoal(hiveTarget == TARGET_POINT_1 ? 0 : 1);
        // Last, once everything it uses is built. From here on only this thread updates the turret and shooter.
        aimOnSotmThread = true;
        OpModeUtilities.runSOTMExecutorService(sotmExecutorService, sotm, turretAutoAlignTeleOp, shooterRun);

        // =========================================

        KLog.d("TeleOp_Init", "Creating intake, shooter, stopper, turret modules");
        KLog.d("TeleOp_Init", () -> "opModeUtilities is: " + (opModeUtilities != null ? "NOT NULL" : "NULL"));

        KLog.d("TeleOp_Init", () -> "Stopper created: " + (stopper != null ? "SUCCESS" : "NULL"));

        KLog.d("TeleOp_Init", "Finished initializeRobot()");
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        KLog.d("teleop", "--------------TELEOP STARTED-------------");
        KLog.d("TeleOp_Run", () -> "Before waitForStart() - stopper is: " + (stopper != null ? "NOT NULL" : "NULL"));
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_OPEN_POS);
        waitForStart();
        telemetry.setMsTransmissionInterval(200);
        sleep(50);
        //Wait for Executor Thread to start

        KLog.d("TeleOp_Run", () -> "After waitForStart() - stopper is: " + (stopper != null ? "NOT NULL" : "NULL"));


        if (stopper == null) {
            KLog.e("TeleOp_Run", "ERROR: Stopper is NULL when trying to create closeStopper action!");
        } else {
            KLog.d("TeleOp_Run", "Creating closeStopper action - stopper is valid");
        }

        KLog.d("TeleOp_Run", "closeStopper created successfully");

        intake.getFlower().getServo().setPosition(FlowerMech.UP_POS);
        intake.getFlower().getServo().hold(); // left up by the auto = the line above is never sent, and the arm is limp
        intake.lower(); // starts down; GP2 left stick up / down raises / lowers both sides
        KLog.d("TeleOp_IntakePivot", "event=init build=pivotDebug1"); // debug: proves this build is on the robot
        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            lastLoopTime = loopTimer.milliseconds();
            loopTimer.reset();
            if (KLog.isDebug()) {
                KLog.d("Loop_Speed", () -> (int) lastLoopTime + "ms");
            }
            if (!hasClosedStopperInnit) {
                stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
                hasClosedStopperInnit = true;
            }
            // ===================Driver 1======================
            drivingSticksActive = kGamePad1.isAnyStickActive();

            flowerAssistPressed = kGamePad1.isButtonXFirstPressed();

            slowDrivePressed = false;
            // Field-oriented: point the robot away from the driver and press A. Not with Start: Start+A pairs GP1.
            resetDriveForwardPressed = kGamePad1.isButtonAFirstPressed() && !kGamePad1.isStartButtonPressed();

            shootAllActionPressed = kGamePad1.isLeftBumperFirstPressed();
            // Not with Start: Start+B pairs a controller.
            toggleWallSquarePressed = kGamePad1.isButtonBFirstPressed() && !kGamePad1.isStartButtonPressed();
            toggleCollisionAvoidPressed = kGamePad1.isRightStickButtonFirstPressed();
            toggleAutoFirePressed = kGamePad1.isButtonYFirstPressed();
            stopShooterPressed = kGamePad1.isLeftTriggerFirstPressed();
            flowerDownToggle = kGamePad1.isToggleDpadDown();
            // Driver marks a bad shot; grep logcat for KLog_BadShot when reviewing shooter tuning.
            if (kGamePad1.isDpadUpFirstPressed()) {
                KLog.d("BadShot", () -> String.format(java.util.Locale.US,
                        "BAD SHOT at %s (match time %.2fs) shot#=%d",
                        new java.text.SimpleDateFormat("HH:mm:ss.SSS", java.util.Locale.US).format(new java.util.Date()),
                        getRuntime(), shootCount));
            }

            //============Driver 2============
            boolean kGamepad2IsDpadUpFirstPressed = kGamePad2.isDpadUpFirstPressed();
            boolean kGamepad2IsDpadDownFirstPressed = kGamePad2.isDpadDownFirstPressed();

            kGamepad2IsDpadLeftFirstPressed = kGamePad2.isDpadLeftFirstPressed();
            kGamepad2IsDpadRightFirstPressed = kGamePad2.isDpadRightFirstPressed();

            setTurretOffset0Pressed = kGamePad2.isAPressed();

            incrementRPSPressed = kGamepad2IsDpadUpFirstPressed;
            decrementRPSPressed = kGamepad2IsDpadDownFirstPressed;

            incrementHoodPressed = kGamepad2IsDpadRightFirstPressed && kGamePad2.isLeftBumperPressed();
            decrementHoodPressed = kGamepad2IsDpadLeftFirstPressed && kGamePad2.isLeftBumperPressed();


            zeroLimelightPressed = kGamePad2.isLeftStickButtonFirstPressed();
            toggleAutoReZeroPressed = kGamePad2.isRightStickButtonFirstPressed();
            // Robot parked in the loading-zone corner, facing +x. Not while Start is held: Start+B pairs a controller.
            zeroCornerPressed = kGamePad2.isButtonBFirstPressed() && !kGamePad2.isStartButtonPressed();
            zeroFarYCornerPressed = kGamePad2.isBackButtonFirstPressed(); // low x, high y corner (FieldConfig.FAR_Y_CORNER_ZERO_POSITION), robot facing +x

            // Right stick flick = how the last shot missed: up overshoot, down undershoot, right / left of the Hive.
            String shotMiss = readShotMissFlick();
            if (shotMiss != null) {
                logShotMiss(shotMiss);
            }

            intakeRunHeld = kGamePad1.isRightTriggerPressed() || kGamePad2.isRightTriggerPressed(); // either driver, hold to run
            intakeReversePressed = (kGamePad2.isRightBumperPressed() && !kGamePad2.isLeftBumperPressed()) || (kGamePad1.isRightBumperPressed());

            releaseStopperPressed = kGamePad2.isYPressed() | kGamePad1.isToggleDpadRight(); // GP2 Y hold, GP1 dpad right toggle (| so the toggle is read every loop)

            toggleTurretAlign = !kGamePad2.isToggleX();
            KLog.d("TeleOp_Button", () -> "toggleTurretAlign: " + toggleTurretAlign);



            // ========== HANDLE DRIVING ==========
            handleDriving();

            // ========== HANDLE ZEROING (LIMELIGHT & CORNER) ==========
            handleZeroing();

            // ========== HANDLE TURRET ==========
            updateHiveTarget();
            turretAutoAlignTeleOp.setToleranceDeg(TurretConfig.TELEOP_TOLERANCE_DEG);
            handleTurret();
            // ========== HANDLE INTAKE (Priority Order: Shoot > Stall > Manual > Idle) ==========
            handleIntake();
            handleIntakePivot();
            handleFlower();
            intake.update(); // finishes a raise that waits for the flower to go up

            // ========== HANDLE STOPPER ==========
            handleStopper();

            // ========== HANDLE SHOOTING ==========
            handleShooting();

            // ========== UPDATE ACTIONS ==========
            updateActions();
            onLoop();
            showTelemetry();
            // Same values as the telemetry above, to LogCat (tag = caption). Lambdas: only built when KLog is on.
            KLog.d("Odometry", () -> SharedData.getOdometryWheelIMUPosition().toCompactString());
            KLog.d("Shot", () -> String.valueOf(shootCount));
            KLog.d("READY", () -> String.valueOf(shooterRun.isWithinRange() && turretAutoAlignTeleOp.isWithinRange()));
            KLog.d("Flower pos", () -> String.format("%.2f", intake.getFlower().getServo().getPosition()));
            KLog.d("Shooter Target Rps", () -> String.format("%.2f Target Hood %.2f", shooterRun.getTargetRPS(), shooterRun.getTargetHoodPosition()));
            KLog.d("Shooter Current RPS", () -> String.format("%.2f", shooterRun.getCurrentRPS()));
            KLog.d("Intake Current Rps A", () -> String.format("%.2f", intake.getRPSSideA()));
            KLog.d("Intake Current Rps B", () -> String.format("%.2f", intake.getRPSSideB()));
            KLog.d("Hive Cell", () -> (hiveTarget == TARGET_POINT_1 ? "A" : "B"));
            KLog.d("Up CELL (seen)", this::upCellText);
            KLog.d("Distance", () -> String.format("%.0f", shooterRun.getDistanceMM()));
            KLog.d("Rps Offset", () -> String.format("%.2f", ShooterInterpolationConfig.rpsOffset));
            KLog.d("Hood Offset", () -> String.format("%.2f", ShooterInterpolationConfig.hoodOffset));
            KLog.d("Turret Offset Deg", () -> String.format("%.1f", TurretConfig.TURRET_OFFSET_DEG));
            KLog.d("Turret Mode", () -> String.valueOf(turretAutoAlignTeleOp.getTurretRunMode()));
            KLog.d("Delta Heading (Turret)", () -> String.valueOf(turretAutoAlignTeleOp.getDeltaAngleDeg()));
            KLog.d("Delta RPS (Shooter)", () -> String.valueOf(shooterRun.getTargetRPS() - shooterRun.getCurrentRPS()));
            telemetry.update();
        }
        cleanupRobot();
    }

    /** Drive power at full stick without RB. Test OpModes override it. */
    protected double fullStickPower() {
        return 1;
    }

    /** Runs once per loop, after the actions and before the telemetry lines, for test OpModes built on this TeleOp. */
    protected void onLoop() {
    }

    /** The driver's screen, once per loop. Test OpModes override it with a shorter one. */
    protected void showTelemetry() {
        telemetry.addData("Wall square ", wallSquareText);
        telemetry.addData("Hive avoid ", collisionAvoidText);
        telemetry.addData("Odometry: ", SharedData.getOdometryWheelIMUPosition().toCompactString());
        telemetry.addData("Shot: ", shootCount);
        telemetry.addData("Last miss (GP2 R-stick)", lastMissText);
        telemetry.addData("Corner zero off", lastCornerZeroText);
        telemetry.addData("AUTO FIRE", autoFireText);
        telemetry.addData("SOTM", SOTM.statusText());
        telemetry.addData("SOTM guard", sotmGuardText);
        telemetry.addData("Threads", LoopMonitor.statusLine());
        telemetry.addData("READY", shooterRun.isWithinRange() && turretAutoAlignTeleOp.isWithinRange());
        telemetry.addData("Intake running", intakeRunHeld);
        telemetry.addData("Balls ", ballCountAction.getTelemetryLine());
        telemetry.addData("Flower pos", "%.2f", intake.getFlower().getServo().getPosition());
        telemetry.addData("Shooter Target Rps ", "%.2f Target Hood %.2f",shooterRun.getTargetRPS(), shooterRun.getTargetHoodPosition());
        telemetry.addData("Shooter Current RPS ", "%.2f", shooterRun.getCurrentRPS());
        telemetry.addData("Shooter Delta RPS ", "%.2f %s", shooterRun.getTargetRPS() - shooterRun.getCurrentRPS(),
                shooterRun.isWithinRange() ? "IN RANGE" : "OUT OF RANGE");
        telemetry.addData("Intake Current Rps A ", "%.2f",intake.getRPSSideA());
        telemetry.addData("Intake Current Rps B ", "%.2f",intake.getRPSSideB());
        telemetry.addData("Hive Cell ", hiveTarget == TARGET_POINT_1 ? "A" : "B");
        telemetry.addData("Up CELL (seen) ", upCellText());
        telemetry.addData("Hive tipping ", SharedData.isHiveTipping());
        telemetry.addData("Auto rezero ", (autoReZeroEnabled ? "ON" : "OFF") + " (GP2 R-stick)  manual: GP2 L-stick");
        telemetry.addData("Limelight fix ", limelightFixText());
        telemetry.addData("Distance ", "%.0f", shooterRun.getDistanceMM());
        telemetry.addData("Rps Offset ", "%.2f", ShooterInterpolationConfig.rpsOffset);
        telemetry.addData("Hood Offset ", "%.2f", ShooterInterpolationConfig.hoodOffset);
        telemetry.addData("Turret Offset Deg ", "%.1f", TurretConfig.TURRET_OFFSET_DEG);
        telemetry.addLine("Turret Mode: " + turretAutoAlignTeleOp.getTurretRunMode());
        telemetry.addData("Delta Heading (Turret)", turretAutoAlignTeleOp.getDeltaAngleDeg());
    }

    private void handleDriving() {
        if (resetDriveForwardPressed && driveAction instanceof FieldOrientedDriveAction) {
            ((FieldOrientedDriveAction) driveAction).setForwardToCurrentHeading();
        }

        if (slowDrivePressed) {
            driveAction.setPowerCoefficient(0.3);
        } else {
            driveAction.setPowerCoefficient(fullStickPower());
        }

        if (toggleWallSquarePressed) {
            wallSquareEnabled = !wallSquareEnabled;
        }
        // Squares to the nearest wall even with idle sticks: drive to a wall, let go, it turns square.
        Position pos = wallSquareEnabled ? SharedData.getOdometryWheelIMUPosition() : null;
        Double squareTarget = wallSquareEnabled && driveAction instanceof FieldOrientedDriveAction && !isPending(flowerAssist)
                ? WallSquareGuide.targetHeading(pos) : null;
        wallSquareText = !wallSquareEnabled ? "OFF (GP1 B)"
                : squareTarget == null ? "on" : String.format("SQUARING -> %.0f deg", Math.toDegrees(squareTarget));

        double avoidX = updateCollisionAvoid();
        if (squareTarget != null || avoidX != 0) { // both are field-oriented only
            DoubleUnaryOperator turn = squareTarget != null ? stick -> WallSquareGuide.turn(stick, pos) : DoubleUnaryOperator.identity();
            ((FieldOrientedDriveAction) driveAction).move(gamepad1, turn, avoidX);
        } else if (drivingSticksActive) {
            driveAction.move(gamepad1);
        }

        if (drivingSticksActive) {
            if (flowerAssist != null) {
                flowerAssist.setIsDone(true); // any stick input cancels the assist (raises the arm, stops the intake)
                endFlowerAssist();
            }
            setLastMoveAction(null);
        } else if (squareTarget == null && !isPending(flowerAssist)) {
            driveTrain.setPower(0);
        }

        if (flowerAssist != null && !isPending(flowerAssist)) {
            endFlowerAssist(); // finished or failed by itself
        }
        if (flowerAssistPressed && !isPending(flowerAssist) && !isPending(shootAllAction)) {
            Point flower = FieldConfig.nearestFlower(new Position(SharedData.getOdometryWheelIMUPosition()).toPoint());
            flowerAssist = new AutoToBallsPathingAction(driveTrain, stopper, intake, FieldConfig.flowerPilePoint(flower), false, flower);
            flowerAssist.setName("FlowerAssist");
            setLastMoveAction(flowerAssist);
            KLog.d("TeleOp_Flower", () -> "event=assist flower=" + flower);
        }

    }

    /** Field x power that keeps the robot off the Hive feet. 0 when off, clear, or the driver is not driving. */
    private double updateCollisionAvoid() {
        if (toggleCollisionAvoidPressed) {
            collisionAvoidEnabled = !collisionAvoidEnabled;
            KLog.d("TeleOp_CollisionAvoid", () -> "event=toggle on=" + collisionAvoidEnabled);
        }
        if (!collisionAvoidEnabled) {
            collisionAvoidText = "OFF (GP1 R-stick click)";
            return 0;
        }
        Position pos = SharedData.getOdometryWheelIMUPosition();
        double vy = SharedData.peekOdometryWheelIMUVelocity().getY(); // mm/ms, field frame
        double power = drivingSticksActive && driveAction instanceof FieldOrientedDriveAction
                ? collisionAvoid.xPower(pos, vy) : 0;
        collisionAvoidText = power == 0 ? "on" : String.format(Locale.US, "PUSHING x %+.2f", power);
        if (power != 0) {
            KLog.d("TeleOp_CollisionAvoid", () -> String.format(Locale.US, "event=push power=%.2f vyMmS=%.0f pose=%s",
                    power, vy * 1000, pos.toCompactString()));
        }
        return power;
    }

    private void endFlowerAssist() {
        intake.lower(); // the assist raises the other side
        flowerAssist = null;
        setLastMoveAction(null);
        KLog.d("TeleOp_Flower", "event=assistEnd");
    }
    private void handleTurret() {
        if (isPending(shootAllAction)) {
            return;
        }

        // A cancelled shot's stopper is still closing: a swing now would spray the last ball
        if (shotCancelTimer != null && shotCancelTimer.milliseconds() < AutoFireConfig.CANCEL_TURRET_HOLD_MS) {
            turretAutoAlignTeleOp.stop();
            return;
        }

        // Auto Align
        if (toggleTurretAlign) {
            KLog.d("TeleOp", "Running with only odometry");
            turnOnTurret();
        } else {
            KLog.d("TeleOp", "Stopping turret");
            turretAutoAlignTeleOp.stop();
        }


        //Manual (LB + dpad is the hood, not the turret offset)
        boolean turretOffsetAllowed = !kGamePad2.isLeftBumperPressed();
        if (turretOffsetAllowed && kGamepad2IsDpadLeftFirstPressed) {
            TurretConfig.TURRET_OFFSET_DEG -= 2;
        } else if (turretOffsetAllowed && kGamepad2IsDpadRightFirstPressed) {
            TurretConfig.TURRET_OFFSET_DEG += 2;
        }

        if (setTurretOffset0Pressed) {
            TurretConfig.TURRET_OFFSET_DEG = 0;
        }


        if (KLog.isDebug()) {
            KLog.d("TeleOp_Turret", () -> "angleDeg=" + turret.getAngleDeg() + " offsetDeg=" + TurretConfig.TURRET_OFFSET_DEG);
        }
    }

    /**
     * Aim at the Hive Cell on the robot's end of the Hive (A at high y, B at low y). Same numbers for both
     * alliances: odometry is in our alliance's own frame (FieldConfig). ShooterRun recomputes RPS and hood
     * from the distance to this point on every update.
     */
    private void updateHiveTarget() {
        Point next = SharedData.getTargetPoint();
        if (next == hiveTarget) {
            return;
        }
        hiveTarget = next;
        turretAutoAlignTeleOp.setTargetPoint(hiveTarget);
        shooterRun.setTargetPoint(hiveTarget);
        SharedData.setSOTMActiveGoal(hiveTarget == TARGET_POINT_1 ? 0 : 1);
        KLog.d("TeleOp_Target", () -> "event=cellSwitch cell=" + (hiveTarget == TARGET_POINT_1 ? "A" : "B")
                + " target=" + hiveTarget + " odometry=" + SharedData.getOdometryWheelIMUPosition());
    }

    private void turnOnTurret() {
        turretAutoAlignTeleOp.setTurretRunMode(TurretRunMode.RUN_USING_ODOMETRY);
    }

    /**
     * Intake sides start down, go up for every shot, and come down when its feed ends and after the flower assist; GP2 left stick can raise them.
     * Priority: shot / flower assist own the motors > GP1 or GP2 RB reverse > GP1 or GP2 RT held = run both > stop.
     */
    private void handleIntake() {
        // Down as soon as the feed is over (or the shot is cancelled): not after the stopper has closed and the rezero is done
        boolean feedOver = !isPending(shootAllAction) || shootAllAction.getFeedTime().getIsDone();
        if (intakeUpForShot && feedOver && !shootAllActionPressed && !isPending(flowerAssist)) {
            intakeUpForShot = false;
            intake.lower();
        }

        if (isPending(shootAllAction) || shootAllActionPressed || isPending(flowerAssist)) {
            intakePowerSent = Double.NaN; // re-command when they let go
            return;  // shoot or the flower assist has control
        }

        double power = intakeReversePressed ? -1 : intakeRunHeld ? IntakeConfig.intakePower : 0;
        if (power != intakePowerSent) { // motor writes only on a change, not every loop
            intake.run(power);
            intakePowerSent = power;
        }
    }

    /**
     * GP2 left stick flick up raises both intake sides, flick down lowers them (one command per flick).
     * Ignored while a shot / flower assist runs: those lower the intake themselves.
     */
    private void handleIntakePivot() {
        double y = kGamePad2.getLeftStickY(); // up is negative
        int band = (int) Math.round(y * 4); // debug: quarter-stick steps, so a push that never reaches 0.8 still shows
        if (band != intakePivotBand) {
            intakePivotBand = band;
            KLog.d("TeleOp_IntakePivot", () -> String.format(java.util.Locale.US, "event=stick y=%.2f", y));
        }
        int stick = y < -0.8 ? 1 : y > 0.8 ? -1 : 0;
        boolean flicked = stick != 0 && stick != intakePivotStick;
        intakePivotStick = stick;
        if (!flicked) {
            return;
        }
        if (isPending(shootAllAction) || shootAllActionPressed || isPending(flowerAssist)) {
            KLog.d("TeleOp_IntakePivot", () -> "event=blocked stick=" + stick + " shot=" + isPending(shootAllAction)
                    + " shootPressed=" + shootAllActionPressed + " flowerAssist=" + isPending(flowerAssist));
            return;
        }
        if (stick == 1) {
            kGamePad1.setToggleDpadDown(false); // flower must come up first, else handleFlower keeps pushing it down
            flowerDownToggle = false;
            intake.raise();
        } else {
            intake.lower();
        }
        KLog.d("TeleOp_Button", () -> "intakePivot " + (stick == 1 ? "raise" : "lower"));
    }

    /**
     * GP1 dpad down toggles the flower down and back up with FlowerMoveAction, the same action the autos use:
     * down = arm DOWN_POS + side A (front) to INTAKE_FLOWER_LIFT_SIDE_FRONT; up = arm UP_POS + side A down.
     * A new FlowerMoveAction is made only when the toggle changes; it is updated every loop until it is done.
     */
    private void handleFlower() {
        if (isPending(flowerAssist)) {
            kGamePad1.setToggleDpadDown(false); // the assist owns the arm, and raises it when it ends
            flowerMove = null;                  // after the assist, start over from the toggle
            flowerMoveIsDown = null;
            return;
        }
        boolean toggleChanged = flowerMoveIsDown == null || flowerMoveIsDown != flowerDownToggle;
        if (toggleChanged) {
            double armPos = flowerDownToggle ? FlowerMech.DOWN_POS : FlowerMech.UP_POS;
            flowerMove = new FlowerMoveAction(intake, 0, armPos);
            flowerMove.setName(flowerDownToggle ? "teleopFlowerDown" : "teleopFlowerUp");
            flowerMoveIsDown = flowerDownToggle;
        }
        flowerMove.updateCheckDone();
    }

    /**
     * Handle stopper with clear priority
     */
    private void handleStopper() {
        // PRIORITY 1: If shooting, don't interfere (shoot action controls intake)
        if (isPending(shootAllAction) || shootAllActionPressed) {
            kGamePad1.setToggleDpadRight(false); // stay closed after the shot
            return;  // Exit early - shoot has control
        }

        // Open on button press
        if (releaseStopperPressed) {
            if (!isPending(openStopper)) {
                openStopper = new KServoAutoAction(stopper.getStopper(), ModuleConfig.STOPPER_SERVO_OPEN_POS);
                openStopper.setName("openStopper");
                closeStopper = null;
                setLastStopperAction(openStopper);
            }
            return;
        }

        // Not shooting and not opened by a driver (both returned above): keep the stopper closed
        if (!isPending(closeStopper)) {
            KLog.d("TeleOp_Stopper", "Close Stopper");
            closeStopper = new KServoAutoAction(stopper.getStopper(), ModuleConfig.STOPPER_SERVO_CLOSED_POS);
            closeStopper.setName("closeStopper");
            openStopper = null;
            setLastStopperAction(closeStopper);
        }
    }

    /**
     * Handle shooting sequence
     */
    private void handleShooting() {


        if (incrementRPSPressed) {
            ShooterInterpolationConfig.rpsOffset += 0.1;
            KLog.d("TeleOp_Shooting_RPS_offset", () -> "Increment Shooter rps offset: " + ShooterInterpolationConfig.rpsOffset);
        } else if (decrementRPSPressed) {
            ShooterInterpolationConfig.rpsOffset -= 0.1;
            KLog.d("TeleOp_Shooting_RPS_offset", () -> "Decrement Shooter rps offset: " + ShooterInterpolationConfig.rpsOffset);
        }

        double hoodPosition;

        if (incrementHoodPressed) {
            ShooterInterpolationConfig.hoodOffset += 0.02;
            hoodPosition = KServo.clampServoPos(shooter.getHoodPosition() + 0.02);
            shooter.getHood().setPosition(hoodPosition);
            KLog.d("TeleOp_Shooting_Hood_Offset", () -> "Increment Shooter hood offset: " + ShooterInterpolationConfig.hoodOffset);
        } else if (decrementHoodPressed) {
            ShooterInterpolationConfig.hoodOffset -= 0.02;
            hoodPosition = KServo.clampServoPos(shooter.getHoodPosition() - 0.02);
            shooter.getHood().setPosition(hoodPosition);
            KLog.d("TeleOp_Shooting_Hood_offset", () -> "Decrement Shooter hood offset: " + ShooterInterpolationConfig.hoodOffset);
        }

        // Priority 1- Stop shooter
        if (stopShooterPressed) {
            cancelShot();
            driverShotWaitTimer = null;
            shooterRun.stop();
            setLastShooterAction(null);

            KLog.d("TeleOp_Shooting", "Shooter stop");
            return;
        }

        boolean autoFireNow = updateAutoFire();
        boolean driverShotNow = updateDriverShot();

        //Shooting Running, or the flower assist owns the intake/stopper --> return;
        if (isPending(shootAllAction) || isPending(flowerAssist)) {
            //KLog.d("TeleOp_Shooting", "shootAllAction Pending -> Return");
            return;
        }

        // Priority 2- Execute shoot sequence
        if (driverShotNow || autoFireNow) {
            if (!isPending(shootAllAction)) {
                if (toggleTurretAlign) {
                    turnOnTurret();
                }

                shootAllAction = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlignTeleOp);
                shootAllAction.setTurretReadyTimeoutMs(TurretConfig.TELEOP_READY_TIMEOUT_MS);
                // Shoot with the intakes up. With the Flower arm down only the back: raising the front would lift the arm too.
                if (flowerDownToggle) shootAllAction.setRaiseIntake(IntakeSide.BACK);
                else shootAllAction.setRaiseIntake(IntakeSide.FRONT, IntakeSide.BACK);
                intakeUpForShot = true;
                autoShotRunning = !driverShotNow;
                if (autoShotRunning) {
                    shootAllAction.setLockTurret();
                } else if (SOTM.isEnabled()) {
                    shootAllAction.setMovingShot();
                }
                shootAllAction.setEnableLimelightZeroing(USE_LIMELIGHT && autoReZeroEnabled);
                setLastShooterAction(shootAllAction);
                setLastStopperAction(null);  // Clear stopper - shoot action controls it
                shootCount++;
                shootAllAction.setName("Shot_" + shootCount);
                lastShotSnapshot = shotDataText(); // eager: the pose/aim at the moment the shot starts
                lastShotSnapshotNumber = shootCount;
                KLog.d("Teleop_Shooting", () -> "Shot_" + shootCount + " -" +
                        " auto=" + autoShotRunning +
                        " Delta RPS: " + (shooter.getRPS() - shootAllAction.getShooterRun().getTargetRPS())  +
                        " Distance: " + shooterRun.getDistanceMM() +
                        " Turret Delta Angle: " + turretAutoAlignTeleOp.getDeltaAngleDeg() +
                        " Odometry: " + SharedData.getOdometryWheelIMUPosition() +
                        " Limelight Pos: " + SharedData.getLimelightGlobalPosition()
                );
            }
        }
    }

    /** Closes the stopper, stops the feed and keeps the turret still until the stopper is shut (handleTurret). */
    private void cancelShot() {
        if (isPending(shootAllAction)) {
            shootAllAction.abortWithTurretStopped();
            shotCancelTimer = new ElapsedTime();
        }
        shootAllAction = null;
        autoShotRunning = false;
    }

    /**
     * True = start the driver's shot (GP1 LB) now. While SOTM aims the turret, SotmGuard decides: LB fires right away unless
     * the turret is swinging, then as soon as it is there. A swing during the feed shuts the stopper. SOTMConfig.stopSpray = false turns it off.
     */
    private boolean updateDriverShot() {
        boolean guarded = SOTM.isEnabled() && SOTMConfig.stopSpray && toggleTurretAlign;
        // Until the feed is over. Then the stopper closes anyway
        boolean driverFeed = isPending(shootAllAction) && !autoShotRunning && !shootAllAction.getFeedTime().getIsDone();
        // The servo cannot be called back from a swing, so while balls feed it does not get one
        turretAutoAlignTeleOp.setMaxJumpDeg(guarded && driverFeed ? SOTMConfig.GUARD_MAX_ERROR_DEG : Double.POSITIVE_INFINITY);
        if (!guarded) {
            driverShotWaitTimer = null;
            sotmGuardText = "off";
            return shootAllActionPressed;
        }

        String risk = sotmSprayRisk();
        if (isPending(shootAllAction)) {
            driverShotWaitTimer = null;
            if (driverFeed && risk != null) {
                sotmGuardText = "CUT OFF: " + risk;
                KLog.d("TeleOp_SotmGuard", () -> "event=cutOff reason=" + risk);
                cancelShot();
            }
            return false;
        }

        if (shootAllActionPressed) {
            driverShotWaitTimer = new ElapsedTime();
        }
        if (driverShotWaitTimer == null) {
            return false; // keeps the last text on the screen
        }
        if (risk == null) {
            driverShotWaitTimer = null;
            sotmGuardText = "ok";
            turretAutoAlignTeleOp.setMaxJumpDeg(SOTMConfig.GUARD_MAX_ERROR_DEG); // before the stopper opens
            return true;
        }
        sotmGuardText = "wait: " + risk;
        if (driverShotWaitTimer.milliseconds() > SOTMConfig.GUARD_MAX_WAIT_MS) {
            driverShotWaitTimer = null;
            sotmGuardText = "NOT FIRED: " + risk;
            KLog.d("TeleOp_SotmGuard", () -> "event=notFired reason=" + risk);
        }
        return false;
    }

    /** SotmGuard on the robot's state now. */
    private String sotmSprayRisk() {
        PositionHistory.Motion m = freshMotion();
        // Odometry stopped: the aim does not move either, so rate 0 and the driver can still shoot
        double rateDegS = m == null ? 0 : SotmGuard.turretRateDegS(new Position(SharedData.getOdometryWheelIMUPosition()), hiveTarget, m.vx, m.vy, m.omega);
        double turretDeg = turret.getAngleDeg(), lagDeg = turret.getLagDeg(), deltaDeg = turretAutoAlignTeleOp.getDeltaAngleDeg();
        KLog.d("TeleOp_SotmGuard", () -> String.format(Locale.US, "turretDeg=%.1f rateDegS=%.0f lagDeg=%.1f deltaDeg=%.1f", turretDeg, rateDegS, lagDeg, deltaDeg));
        return SotmGuard.sprayRisk(turretDeg, rateDegS, lagDeg, deltaDeg, AutoFireConfig.CANCEL_TURRET_HOLD_MS);
    }

    /** Robot velocity, or null without odometry or when it stopped updating. */
    private static PositionHistory.Motion freshMotion() {
        PositionHistory.Motion motion = SharedData.getShotMotion();
        return motion != null && (System.nanoTime() - motion.sampleNanos) / 1e6 < AutoFireConfig.MAX_ODOMETRY_AGE_MS ? motion : null;
    }

    /**
     * True = start a shot now. Also cuts off a running auto shot when the robot moves, turns or leaves the zone.
     * Shots the driver started (GP1 LB) are never cut off here. GP1 LT stops the shooter, so auto fire stays off until the next LB.
     */
    private boolean updateAutoFire() {
        if (toggleAutoFirePressed) {
            autoFireEnabled = !autoFireEnabled;
            autoFireGoodTimer.reset();
            KLog.d("TeleOp_AutoFire", () -> "event=toggle on=" + autoFireEnabled);
        }
        if (intakeRunHeld) {
            autoFireSpent = false; // new balls
        }
        if (autoShotRunning && !isPending(shootAllAction)) {
            autoShotRunning = false;
            autoFireSpent = true; // fed to the end; a cut-off shot may try again
        }

        if (!autoFireEnabled && !autoShotRunning) { // off costs nothing; a running auto shot is still cut off below
            autoFireText = "OFF (GP1 Y)";
            return false;
        }

        Position pose = new Position(SharedData.getOdometryWheelIMUPosition());
        PositionHistory.Motion motion = freshMotion();
        boolean fresh = motion != null; // else NaN, which blocks both gates
        double speedMmS = fresh ? Math.hypot(motion.vx, motion.vy) * 1000 : Double.NaN;
        double spinDegS = fresh ? Math.toDegrees(motion.omega) * 1000 : Double.NaN;

        if (autoShotRunning) {
            // Once the feed is over the stopper closes anyway, and a rezero may then move the pose: not a cut-off
            String block = shootAllAction.getFeedTime().getIsDone() ? null
                    : !autoFireEnabled ? "switched off"
                    : AutoFireGate.continueBlock(pose, hiveTarget, speedMmS, spinDegS, turret.getAngleDeg());
            if (block != null) {
                KLog.d("TeleOp_AutoFire", () -> String.format(Locale.US, "event=cutOff reason=%s speedMmS=%.0f spinDegS=%.0f pose=%s",
                        block, speedMmS, spinDegS, pose.toCompactString()));
                cancelShot();
            }
            autoFireText = block == null ? "FIRING" : "CUT OFF: " + block;
            autoFireGoodTimer.reset();
            return false;
        }

        String block = autoFireBlock(pose, speedMmS, spinDegS);
        if (block != null) {
            autoFireGoodTimer.reset();
        }
        String text = block == null ? "READY" : "wait: " + block;
        if (!text.equals(autoFireText)) {
            KLog.d("TeleOp_AutoFire", () -> "event=state " + text);
        }
        autoFireText = text;
        return block == null && autoFireGoodTimer.milliseconds() >= AutoFireConfig.START_HOLD_MS;
    }

    /** Null = nothing stops an auto shot from starting. */
    private String autoFireBlock(Position pose, double speedMmS, double spinDegS) {
        if (isPending(shootAllAction) || isPending(flowerAssist)) return "busy";
        if (intakeRunHeld || intakeReversePressed || releaseStopperPressed) return "driver using intake";
        if (ballCountAction.isCountReliable() ? ballCountAction.getCount() <= 0 : autoFireSpent) return "no balls";
        if (SharedData.isHiveTipping()) return "Hive tipping";
        // In STOP mode the turret always counts as aligned
        boolean turretAligned = turretAutoAlignTeleOp.getTurretRunMode() == TurretRunMode.RUN_USING_ODOMETRY
                && turretAutoAlignTeleOp.isWithinRange();
        // After GP1 LT the target is 0 and isWithinRange() keeps its last value
        boolean flywheelReady = shooterRun.getTargetRPS() > 0 && shooterRun.isWithinRange();
        return AutoFireGate.startBlock(pose, hiveTarget, speedMmS, spinDegS, turret.getAngleDeg(), turretAligned, flywheelReady);
    }

    /**
     * GP2 right stick, one result per flick: push past 0.6 to log, return under 0.3 to arm the next one. The larger axis wins.
     * FTC sticks report up as negative y.
     */
    private String readShotMissFlick() {
        double x = kGamePad2.getRightStickX();
        double y = kGamePad2.getRightStickY();
        double mag = Math.max(Math.abs(x), Math.abs(y));
        if (mag < 0.3) {
            missStickLatched = false;
            return null;
        }
        if (missStickLatched || mag < 0.6) {
            return null;
        }
        missStickLatched = true;
        if (Math.abs(y) >= Math.abs(x)) {
            return y < 0 ? "OVERSHOOT" : "UNDERSHOOT";
        }
        return x > 0 ? "MISSED_RIGHT" : "MISSED_LEFT"; // as seen from the robot, looking at the Hive
    }

    /** One line per miss: grep logcat for KLog_ShotMiss. Has the state when the shot started and the state now. */
    private void logShotMiss(String result) {
        lastMissText = result + " (shot " + lastShotSnapshotNumber + ")";
        String atStart = lastShotSnapshot;
        String now = shotDataText();
        KLog.d("ShotMiss", () -> "event=shotMiss result=" + result + " shot=" + lastShotSnapshotNumber
                + " matchTimeS=" + String.format(java.util.Locale.US, "%.1f", getRuntime())
                + " | atShotStart: " + atStart + " | atFlick: " + now);
    }

    /** Everything that decides where a ball lands: pose, aim, shooter and turret state, battery. */
    private String shotDataText() {
        Position pose = new Position(SharedData.getOdometryWheelIMUPosition());
        Point pivot = Turret.launcherPoint(pose);
        Point target = turretAutoAlignTeleOp.getTargetPoint();
        Velocity v = SharedData.peekOdometryWheelIMUVelocity();
        double speedMmPerS = Math.hypot(v.getX(), v.getY()) * 1000;
        Position limelight = SharedData.getLimelightGlobalPosition();
        return String.format(java.util.Locale.US,
                "cell=%s targetX=%.1f targetY=%.1f poseX=%.1f poseY=%.1f headingDeg=%.2f pivotX=%.1f pivotY=%.1f"
                        + " distShooterMm=%.0f distPivotMm=%.0f bearingDeg=%.1f speedMmS=%.0f"
                        + " targetRps=%.2f currentRps=%.2f hoodTarget=%.3f hoodPos=%.3f rpsOffset=%.2f hoodOffset=%.3f"
                        + " turretDeg=%.2f turretTargetDeg=%.2f turretDeltaDeg=%.2f turretOffsetDeg=%.1f"
                        + " turretAligned=%b shooterReady=%b sotm=%b volts=%.2f limelight=%s",
                target == TARGET_POINT_1 ? "A" : (target == TARGET_POINT_2 ? "B" : "other"),
                target.getX(), target.getY(), pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()),
                pivot.getX(), pivot.getY(),
                shooterRun.getDistanceMM(), pivot.distanceTo(target),
                TurretAutoAlign.hiveBearingDeg(target, pose.toPoint()), speedMmPerS,
                shooterRun.getTargetRPS(), shooterRun.getCurrentRPS(),
                shooterRun.getTargetHoodPosition(), shooter.getHoodPosition(),
                ShooterInterpolationConfig.rpsOffset, ShooterInterpolationConfig.hoodOffset,
                turret.getAngleDeg(), Math.toDegrees(turretAutoAlignTeleOp.getTargetAngleRad()),
                turretAutoAlignTeleOp.getDeltaAngleDeg(), TurretConfig.TURRET_OFFSET_DEG,
                turretAutoAlignTeleOp.isWithinRange(), shooterRun.isWithinRange(), SOTM.isActive(),
                SharedData.getVoltage(), limelight == null ? "none" : limelight.toCompactString());
    }

    /** Age is +Infinity until a camera has reported the up Cell (never, while USE_LIMELIGHT is false). */
    private String upCellText() {
        double ageMs = SharedData.getHiveUpCellAgeMs();
        if (Double.isInfinite(ageMs)) return "never seen" + (USE_LIMELIGHT ? "" : " (Limelight off)");
        return String.format("%s (%.1fs ago)", SharedData.getHiveUpCell(), ageMs / 1000);
    }

    /** Vision pose minus odometry (what a rezero would move), or why there is none. */
    private String limelightFixText() {
        if (!USE_LIMELIGHT) return "Limelight off";
        if (FieldMap.tryLoad() == null) return "Limelight rezero OFF: " + FieldMap.loadError;
        VisionPose vision = SharedData.getVisionPose();
        if (vision == null || vision.pose == null) return "no tags";
        Position odo = SharedData.getOdometryWheelIMUPosition();
        return String.format(java.util.Locale.US, "vision-odo dx=%.0f dy=%.0f dTheta=%+.1f deg, %d samples", vision.pose.getX() - odo.getX(),
                vision.pose.getY() - odo.getY(), Math.toDegrees(MathFunctions.angleWrapRad(vision.pose.getTheta() - odo.getTheta())), vision.samples);
    }

    private void handleZeroing() {
        if (toggleAutoReZeroPressed) {
            autoReZeroEnabled = !autoReZeroEnabled;
            KLog.d("TeleOp_Zeroing", () -> "event=autoRezeroToggle on=" + autoReZeroEnabled);
        }
        if (zeroLimelightPressed && USE_LIMELIGHT) {
            if (!isPending(resetToLimelight)) {
                // Skips on its own with no detection or a moving turret, so it never snaps odometry to the origin.
                resetToLimelight = new ResetOdometryToLimelight(turret, true, "teleop");
                setLastZeroAction(resetToLimelight);
                KLog.d("TeleOp_Zeroing", () -> "Limelight zero requested - Odometry Position: " + SharedData.getOdometryWheelIMUPosition() +
                        " Limelight Pos: " + SharedData.getLimelightGlobalPosition());
            }
            return;
        }

        if (zeroCornerPressed || zeroFarYCornerPressed) {
            if (!isPending(resetOdometryToPos)) {
                Position zeroPos = zeroFarYCornerPressed ? FieldConfig.FAR_Y_CORNER_ZERO_POSITION : FieldConfig.CORNER_ZERO_POSITION;
                // How far odometry was off: pose just before the reset minus the known corner pose.
                Position before = SharedData.getOdometryWheelIMUPosition();
                double dx = before.getX() - zeroPos.getX();
                double dy = before.getY() - zeroPos.getY();
                double dDeg = Math.toDegrees(MathFunctions.angleWrapRad(before.getTheta() - zeroPos.getTheta()));
                lastCornerZeroText = String.format(Locale.US, "%.0f mm (dx %.0f, dy %.0f, %.1f deg)", Math.hypot(dx, dy), dx, dy, dDeg);
                KLog.d("TeleOp_Zeroing", () -> String.format(Locale.US,
                        "event=cornerZeroDelta corner=%s dx=%.1f dy=%.1f dist=%.1f dDeg=%.2f before=%s",
                        zeroFarYCornerPressed ? "farY" : "near", dx, dy, Math.hypot(dx, dy), dDeg, before));
                resetOdometryToPos = new ResetOdometryToPos(zeroPos);
                setLastZeroAction(resetOdometryToPos);
                KLog.d("TeleOp_Zeroing", () -> "Corner zero started - Position: " + SharedData.getOdometryWheelIMUPosition());
            }
        }
    }
}
