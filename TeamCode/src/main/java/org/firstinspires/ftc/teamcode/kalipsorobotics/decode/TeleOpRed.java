package org.firstinspires.ftc.teamcode.kalipsorobotics.decode;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig.*;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.AutoToBallsPathingAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveController;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.FieldOrientedDriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.WallSquareGuide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FlowerMoveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.OctoQuadOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.ResetOdometryToPos;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.DrivetrainConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;

import java.util.Locale;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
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
    // false = no passing at all: LB always shoots (even if the Hive says our Cell is down) and GP1 Y does nothing. true = LB passes when our Cell is seen down, GP1 Y passes.
    private static final boolean PASSING_ENABLED = true;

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
    ShootAllAction passAction = null; // GP1 Y: weak fixed-RPS shot at the far half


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
    private boolean passButtonPressed;
    // GP2 right-stick click: re-zero x/y to the Limelight after every shot. Manual rezero (GP2 left-stick click) works either way.
    private boolean autoReZeroEnabled = TELEOP_AUTO_REZERO_DEFAULT;
    private boolean toggleAutoReZeroPressed = false;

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
        if (SOTMConfig.aimTurret) OpModeUtilities.runSOTMExecutorService(sotmExecutorService, sotm);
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

        intake.lower(); // starts down; GP2 left stick up / down raises / lowers both sides
        KLog.d("TeleOp_IntakePivot", "event=init build=pivotDebug1"); // debug: proves this build is on the robot
        while (opModeIsActive()) {
            // Dashboard may flip SOTM on mid-match; the thread exits itself when it's turned off.
            if (SOTMConfig.aimTurret && !sotm.isRunning()) OpModeUtilities.runSOTMExecutorService(sotmExecutorService, sotm);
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
            passButtonPressed = kGamePad1.isButtonYFirstPressed();

            slowDrivePressed = kGamePad1.isRightBumperPressed();
            // Field-oriented: point the robot away from the driver and press A. Not with Start: Start+A pairs GP1.
            resetDriveForwardPressed = kGamePad1.isButtonAFirstPressed() && !kGamePad1.isStartButtonPressed();

            shootAllActionPressed = kGamePad1.isLeftBumperFirstPressed();
            // Not with Start: Start+B pairs a controller.
            toggleWallSquarePressed = kGamePad1.isButtonBFirstPressed() && !kGamePad1.isStartButtonPressed();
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
            intakeReversePressed = kGamePad2.isRightBumperPressed() && !kGamePad2.isLeftBumperPressed();

            releaseStopperPressed = kGamePad2.isYPressed();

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

    /** False = LB always shoots and GP1 Y does nothing. Test OpModes override it. */
    protected boolean passingEnabled() {
        return PASSING_ENABLED;
    }

    /** Runs once per loop, after the actions and before the telemetry lines, for test OpModes built on this TeleOp. */
    protected void onLoop() {
    }

    /** The driver's screen, once per loop. Test OpModes override it with a shorter one. */
    protected void showTelemetry() {
        telemetry.addData("Wall square ", wallSquareText);
        telemetry.addData("Odometry: ", SharedData.getOdometryWheelIMUPosition().toCompactString());
        telemetry.addData("Shot: ", shootCount);
        telemetry.addData("Last miss (GP2 R-stick)", lastMissText);
        telemetry.addData("Corner zero off", lastCornerZeroText);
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
        Position pos = SharedData.getOdometryWheelIMUPosition();
        Double squareTarget = wallSquareEnabled && driveAction instanceof FieldOrientedDriveAction && !isPending(flowerAssist)
                ? WallSquareGuide.targetHeading(pos) : null;
        wallSquareText = !wallSquareEnabled ? "OFF (GP1 B)"
                : squareTarget == null ? "on" : String.format("SQUARING -> %.0f deg", Math.toDegrees(squareTarget));

        if (squareTarget != null) {
            ((FieldOrientedDriveAction) driveAction).move(gamepad1, stick -> WallSquareGuide.turn(stick, pos));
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
        if (flowerAssistPressed && !isPending(flowerAssist) && !shotOrPassPending()) {
            Point flower = FieldConfig.nearestFlower(new Position(SharedData.getOdometryWheelIMUPosition()).toPoint());
            flowerAssist = new AutoToBallsPathingAction(driveTrain, stopper, intake, FieldConfig.flowerPilePoint(flower), false, flower);
            flowerAssist.setName("FlowerAssist");
            setLastMoveAction(flowerAssist);
            KLog.d("TeleOp_Flower", () -> "event=assist flower=" + flower);
        }

    }

    private void endFlowerAssist() {
        intake.lower(); // the assist raises the other side
        flowerAssist = null;
        setLastMoveAction(null);
        KLog.d("TeleOp_Flower", "event=assistEnd");
    }
    private boolean shotOrPassPending() {
        return isPending(shootAllAction) || isPending(passAction);
    }

    private void handleTurret() {
        if (shotOrPassPending()) {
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
        if (isPending(passAction)) {
            return; // the turret is on the pass point until the pass ends
        }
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
     * Intake sides start down and are lowered on every shot / pass and after the flower assist; GP2 left stick can raise them.
     * Priority: shot / pass / flower assist own the motors > GP2 RB reverse > GP1 or GP2 RT held = run both > stop.
     */
    private void handleIntake() {
        if (shotOrPassPending() || shootAllActionPressed || isPending(flowerAssist)) {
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
     * Ignored while a shot / pass / flower assist runs: those lower the intake themselves.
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
        if (shotOrPassPending() || shootAllActionPressed || isPending(flowerAssist)) {
            KLog.d("TeleOp_IntakePivot", () -> "event=blocked stick=" + stick + " shotOrPass=" + shotOrPassPending()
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
     * down = arm DOWN_POS + back intake lifted to INTAKE_FLOWER_LIFT_SIDE_BACK; up = arm UP_POS + back intake down.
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
        if (shotOrPassPending() || shootAllActionPressed || passButtonPressed) {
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

        // Not shooting and not Y (both returned above): keep the stopper closed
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
            if (shootAllAction != null) {
                shootAllAction.setIsDone(true);
            }
            shootAllAction = null;
            if (passAction != null) {
                passAction.setIsDone(true);
                endPass(); // before stop(): endPass sets SHOOT_USING_CURRENT_POINT, which would spin the flywheel back up
            }
            shooterRun.stop();
            setLastShooterAction(null);

            KLog.d("TeleOp_Shooting", "Shooter stop");
            return;
        }

        // Pass finished by itself (fed or aborted): hand the shooter back to the hive.
        if (passAction != null && !isPending(passAction)) {
            endPass();
        }

        //Shooting Running, or the flower assist owns the intake/stopper --> return;
        if (shotOrPassPending() || isPending(flowerAssist)) {
            //KLog.d("TeleOp_Shooting", "shootAllAction Pending -> Return");
            return;
        }

        // Priority 2- Execute shoot sequence. Only the up CELL scores: if the CELL on our end was last seen down,
        // LB passes under the Hive instead of shooting at it.
        if (shootAllActionPressed && isOurCellDown()) {
            startPass("ourCellDown");
        } else if (shootAllActionPressed) {
            if (!isPending(shootAllAction)) {
                if (toggleTurretAlign) {
                    turnOnTurret();
                }

                intake.lower(); // shoot with both sides down
                shootAllAction = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlignTeleOp);
                shootAllAction.setEnableLimelightZeroing(USE_LIMELIGHT && autoReZeroEnabled);
                setLastShooterAction(shootAllAction);
                setLastStopperAction(null);  // Clear stopper - shoot action controls it
                shootCount++;
                shootAllAction.setName("Shot_" + shootCount);
                lastShotSnapshot = shotDataText(); // eager: the pose/aim at the moment the shot starts
                lastShotSnapshotNumber = shootCount;
                KLog.d("Teleop_Shooting", () -> "Shot_" + shootCount + " -" +
                        " Delta RPS: " + (shooter.getRPS() - shootAllAction.getShooterRun().getTargetRPS())  +
                        " Distance: " + shooterRun.getDistanceMM() +
                        " Turret Delta Angle: " + turretAutoAlignTeleOp.getDeltaAngleDeg() +
                        " Odometry: " + SharedData.getOdometryWheelIMUPosition() +
                        " Limelight Pos: " + SharedData.getLimelightGlobalPosition()
                );
            }
        }

        // Pass (not while a shot or pass is pending, see return above)
        if (passingEnabled() && passButtonPressed && !shotOrPassPending()) {
            startPass("button");
        }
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
        org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity v = SharedData.peekOdometryWheelIMUVelocity();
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
        return String.format("%s (%.1fs ago)%s", SharedData.getHiveUpCell(), ageMs / 1000, isOurCellDown() ? " -> LB PASSES" : "");
    }

    /** Doubt = shoot: only a confirmed, fresh camera answer passes (SharedData.isCellConfirmedDown). */
    private boolean isOurCellDown() {
        return passingEnabled() && SharedData.isCellConfirmedDown(hiveTarget == TARGET_POINT_1 ? HiveStateDetectionAction.Cell.A : HiveStateDetectionAction.Cell.B);
    }

    /** Weak fixed RPS/hood shot under the Hive to the far half (FieldConfig.passTarget). */
    private void startPass(String reason) {
        Point target = FieldConfig.passTarget(SharedData.getOdometryWheelIMUPosition().toPoint());
        turretAutoAlignTeleOp.setTargetPoint(target);
        if (toggleTurretAlign) {
            turnOnTurret();
        }
        intake.lower(); // pass with both sides down
        passAction = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlignTeleOp, PASS_RPS, PASS_HOOD);
        passAction.setName("Pass_" + shootCount);
        setLastShooterAction(passAction);
        setLastStopperAction(null);
        KLog.d("TeleOp_Shooting", () -> "event=pass reason=" + reason + " target=" + target + " rps=" + PASS_RPS + " hood=" + PASS_HOOD
                + " odometry=" + SharedData.getOdometryWheelIMUPosition());
    }

    /** Pass over or cancelled: distance-based RPS again and re-aim at the Hive Cell. */
    private void endPass() {
        passAction = null;
        shooterRun.setShooterRunMode(ShooterRunMode.SHOOT_USING_CURRENT_POINT);
        hiveTarget = null; // force updateHiveTarget() to re-apply the Cell to the turret, shooter and SOTM
        updateHiveTarget();
        KLog.d("TeleOp_Shooting", "event=passEnd");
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
                forceUpdateShootingActions();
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

    public void forceUpdateShootingActions() {
        turretAutoAlignTeleOp.updateCheckDone();
        shooterRun.updateCheckDone();
    }
}
