package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.PARK_POSITION;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.ams.AMSColorSensor;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.WaitForHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleRaise;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallVision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;

/**
 * Red solo auto: TwoTipSoloAuto without the Hive check, splitting the garden balls between Cell A and Cell B.
 * Design: specs/002-two-tip-garden-split/data-model.md
 *
 * <pre>
 * SEQUENCE (step numbers match the comments in runOpMode)
 *   0  START     Wait the chosen delay, then shoot the preload at Cell A.
 *   1  GARDEN    Drive to the garden with the back intake on; shoot 2 of the 4 balls at Cell A.
 *   2  CROSS     Drive to FLOWER_1_FRONT; shoot the other 2 garden balls at Cell B.
 *   3  FLOWER 1  Back off, arm DOWN, drive in (intake on), shoot Cell B, drive out, arm UP.
 *   4  FLOWER 2  Drive there turning, arm DOWN, drive in (intake on), drive out, arm LIFT.
 *   5  PARK      U back above the Hive to CORNER_PARK_POS, shoot Cell B, arm DOWN over the parking zone.
 *   FP FORCE PARK  At 30 s - FORCE_PARK_MS_LEFT, if step 5's arm-down has not started:
 *                  stop shooter/intake/turret, arm UP, drive to CORNER_PARK_POS, arm DOWN.
 *
 * Each step starts only when the step above it finishes, unless its comment says "in parallel".
 *
 * EVERY SHOT (ShootAllAction, same as TwoTipSoloAuto)
 *   - On start: aims the shared ShooterRun and TurretAutoAlign at setTargetPoint, closes the stopper, and
 *     starts IntakeRun (spins against the closed stopper).
 *   - Gate: ShooterReady (RPS in range) + TurretReady (aligned, 3 s timeout) + IntakeReady (intake at RPS).
 *   - Feed: stopper open for the feed window (setShootTimeMs), then stopper close + IntakeStop.
 *   - After: the turret goes back to its pre-shot target; the flywheel keeps spinning.
 *   - Every flower IntakeFullAction is stopped (IntakeStop) before the next shot starts, so it never
 *     competes with the shot's IntakeRun.
 *
 * ARM RULES
 *   - The arm moves only while the robot is still.
 *   - The arm is UP on every path except the U back (LIFT).
 *   - The arm servo is driven directly, which skips FlowerMech's interlock. The interlock requires the back
 *     intake to be down: step 0 lowers it and nothing in this auto raises it.
 * </pre>
 *
 * Dashboard (Config tab, "TwoTipSoloGardenSplit"): the public static fields below. They are read when the
 * actions are built, so change them before INIT. Logs: Auto_GardenSplit, Shooting_ShootAction, servo_action.
 */
@Config
@Autonomous(name = "ThreeTipFlowerOnlyAllianceAuto", group = "Auto")
public class ThreeTipFlowerOnlyAllianceAuto extends KOpMode {
    private static final String TAG = "ThreeTipFlowerOnlyAllianceAuto";

    // ============================== Dashboard-tunable ==============================

    /** Garden shot feed window: 2 balls out, ball 3 held. 450 let all 4 out (12-11 log: 480 ms open). TODO-measure */
    public static double PARTIAL_SHOOT_MS = 200;
    /** Flower 1: straight drive away from the flower before the arm drops. Must exceed the arm's swing reach. TODO-measure */
    public static double F1_BACKOFF_MM = 150;
    /** Flower 1: straight drive out of the flower (arm DOWN) before stowing the arm UP. TODO-measure */
    public static double F1_EXIT_MM = 150;
    /** Flower 2: straight drive out of the flower (arm DOWN) before the arm lifts and the U turns. TODO-measure */
    public static double F2_EXIT_MM = 150;
    /** Start the force park this long before the end of auto. TODO-measure */
    public static double FORCE_PARK_MS_LEFT = 4000;

    // ============================== Fixed settings ==============================

    static final double AUTO_LENGTH_MS = 30000;
    static final double FLOWER_1_INTAKE_MS = 1200;  // TODO-measure
    static final double FLOWER_2_INTAKE_MS = 1200;  // TODO-measure
    static final double STRAIGHT_TIMEOUT_MS = 1000; // TODO-measure
    static final boolean USE_LIMELIGHT = true;      // goal-state tracking only; autos never rezero odometry
    static final BallVision.Detector BALL_DETECTOR = BallVision.Detector.TFLITE;

    // ============================== Field positions (mm, theta in RADIANS) ==============================
    // Robot body reach, measured at the 2026-11-22 corner pose (278, 188): 278 mm back, 188 mm side, ~336 mm to a corner.

    static final Position ROBOT_START_POS = new Position(787, 188, 0);

    // ============================== Hardware and shared actions ==============================

    public DriveTrain driveTrain;
    Shooter shooter;
    Intake intake;
    Stopper stopper;
    Turret turret;
    FlowerMech flowerMech;
    TurretAutoAlign turretAutoAlign;
    BallVision ballVision;

    KActionSet auto;
    ShooterRun shooterRun;
    /** Final arm-down of step 5. Force park only fires before this starts, so a finished park is never undone. */
    KServoAutoAction parkArmDown;

    @Override
    protected void initializeRobotConfig() {
        super.initializeRobotConfig();
        this.allianceColor = AllianceColor.RED;
        SharedData.setAllianceColor(allianceColor);
    }

    @Override
    protected void initializeRobot() {
        super.initializeRobot();

        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        sleep(1000);
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, ROBOT_START_POS);

        auto = new KActionSet();
        auto.setName("gardenSplitAuto");

        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret);

        SharedData.resetHiveState(Cell.A); // statics outlive an OpMode: nothing shot yet, so Cell A is up
        if (USE_LIMELIGHT) {
            startAprilTagDetection(turret);
        }
        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, BALL_DETECTOR, false);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        KServoAutoAction innitUp = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        innitUp.setName("innitUp");
        auto.addAction(innitUp);

        // Every action block below follows the same order: create, name, configure, set dependency, add.

        //======================================================================================
        // STEP 0  START: delay, then preload -> Cell A
        //======================================================================================

        // 0.1  Start delay. The wait time is set from the gamepad at the end of init (see INIT LOOP).
        WaitAction delayBeforeStart = new WaitAction(0);
        delayBeforeStart.setName("delayBeforeStart");
        auto.addAction(delayBeforeStart);

        WaitAction waitForAlliance = new WaitAction(14_000);
        waitForAlliance.setName("waitForAlliance");
        waitForAlliance.setDependentActions(delayBeforeStart);
        auto.addAction(waitForAlliance);

        // 0.2  Shooter flywheel controller. Runs for the whole auto; each shot sets its target.
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setName("shooterRun");
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setDependentActions(delayBeforeStart);
        auto.addAction(shooterRun);

        // 0.3  Shoot the preload at Cell A.
        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        trip0Shoot.setDependentActions(delayBeforeStart, waitForAlliance);
        auto.addAction(trip0Shoot);

        // 0.4  In parallel with 0.3: raise the front intake.
        IntakeModuleRaise intakeModuleRaiseFront = new IntakeModuleRaise(intake.getModule(IntakeSide.FRONT));
        intakeModuleRaiseFront.setName("intakeModuleRaiseFront");
        intakeModuleRaiseFront.setDependentActions(delayBeforeStart);
        auto.addAction(intakeModuleRaiseFront);

        // 0.5  In parallel with 0.3: lower the back (flower) intake. It stays down all auto (see ARM RULES).
        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
        auto.addAction(intakeModuleLowerBack);

        WaitAction waitForFlowerLower = new WaitAction(800);
        waitForFlowerLower.setName("waitForFlowerLower");
        waitForFlowerLower.setDependentActions(trip0Shoot);
        auto.addAction(waitForFlowerLower);

        IPurePursuitAction goToFlower = new AdaptivePurePursuitAction(driveTrain);
        goToFlower.setMaxTimeOutMS(5000);
        goToFlower.setPlanStartPosition(ROBOT_START_POS);
        goToFlower.addPosition(1170, 680, 90);
        goToFlower.addPosition(1170, 615, 90);
        goToFlower.setName("goToFlower");
        goToFlower.setFinalAngleLockingThresholdDeg(5);
        goToFlower.setFinalSearchRadiusMM(75);
        goToFlower.setDependentActions(trip0Shoot);
        auto.addAction(goToFlower);

        KServoAutoAction f1ArmDown = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        f1ArmDown.setName("f1ArmDown");
        f1ArmDown.setDependentActions(waitForFlowerLower);
        auto.addAction(f1ArmDown);

        // 3.3  In parallel with 3.2: flower intake on. Runs until 3.6 stops it.
        IntakeFullAction f1IntakeOn = new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 1_000_000, IntakeConfig.intakePower);
        f1IntakeOn.setName("f1IntakeOn");
        f1IntakeOn.setDependentActions(goToFlower);
        auto.addAction(f1IntakeOn);

        // 3.4  Drive backward into the flower: undo the 3.1 back-off, then PUSH_IN_MM. Overshoot is fine.
        MoveStraightPIDAction f1DriveIn = new MoveStraightPIDAction(driveTrain, -270);
        f1DriveIn.setName("f1DriveIn");
        f1DriveIn.setTimeoutMS(STRAIGHT_TIMEOUT_MS);
        f1DriveIn.setFinishOnPass(true);
        f1DriveIn.setDependentActions(goToFlower);
        auto.addAction(f1DriveIn);

        // 3.5  Hold in the flower while the intake runs.
        WaitAction f1Wait = new WaitAction(FLOWER_1_INTAKE_MS);
        f1Wait.setName("f1Wait");
        f1Wait.setDependentActions(f1DriveIn);
        auto.addAction(f1Wait);

        // 3.6  Flower intake off (stops and finishes 3.3).
        IntakeStop f1IntakeOff = new IntakeStop(f1IntakeOn);
        f1IntakeOff.setName("f1IntakeOff");
        f1IntakeOff.setDependentActions(f1Wait);
        auto.addAction(f1IntakeOff);

        // 3.7  Shoot at Cell B in place (arm DOWN, robot still).
        ShootAllAction f1ShootB = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        f1ShootB.setName("f1ShootB");
        f1ShootB.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        f1ShootB.setDependentActions(f1IntakeOff);
        auto.addAction(f1ShootB);

//        // 3.8  Drive straight out of the flower (arm DOWN).
//        MoveStraightPIDAction f1Out = new MoveStraightPIDAction(driveTrain, F1_EXIT_MM);
//        f1Out.setName("f1Out");
//        f1Out.setTimeoutMS(STRAIGHT_TIMEOUT_MS);
//        f1Out.setDependentActions(f1ShootB);
//        auto.addAction(f1Out);

        WaitAction waitToStow = new WaitAction(500);
        waitToStow.setName("waitToStow");
        waitToStow.setDependentActions(f1ShootB);
        auto.addAction(waitToStow);

        // 3.9  Arm UP.
        KServoAutoAction f1Stow = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        f1Stow.setName("f1Stow");
        f1Stow.setDependentActions(waitToStow);
        auto.addAction(f1Stow);

        IPurePursuitAction park = new AdaptivePurePursuitAction(driveTrain);
        park.setMaxTimeOutMS(3000);
        park.setName("park");
        park.setDependentActions(f1ShootB);
        park.addPosition(429.12, 500, 180);
        park.addPosition(255, 700, 180);
        auto.addAction(park);

        ShooterStop shooterStop = new ShooterStop(shooterRun);
        shooterStop.setName("shooterStop");
        shooterStop.setDependentActions(park);
        auto.addAction(shooterStop);




        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1);
        setAutoDelayAction.setName("setAutoDelayAction");
        while (!setAutoDelayAction.getIsDone() && opModeInInit()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            telemetry.addLine(AdaptivePurePursuitAction.precomputeStatus());
            addGoalStateTelemetry();
            addOdometryTelemetry();
            setAutoDelayAction.updateCheckDone();
            initLoop();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        waitForStartPrecomputingPaths();

        //======================================================================================
        // MATCH LOOP
        //======================================================================================

        ElapsedTime matchTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        boolean forceParking = false;

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            KLog.d("Loop_Speed", () -> (int) loopMs + "ms odoBad=" + SharedData.getUnhealthyCounter());

            intake.update();
            turretAutoAlign.updateCheckDone();

            if (park.getIsDone()) {
                shooter.stop();
                intake.stop();
                turretAutoAlign.stop();
                SharedData.stopHiveLook();
            }

            auto.updateCheckDone();

            KLog.d("Odometry", () -> "Position: " + SharedData.getOdometryWheelIMUPosition());
            addGoalStateTelemetry();
            telemetry.update();
        }

        shooter.stop();
        ballVision.close();
        cleanupRobot();
    }

    /** Called every init-loop cycle by KOpMode: aims the turret from the start pose so step 0.3 does not wait on it. */
    @Override
    protected void initLoop() {
        turretAutoAlign.updateCheckDone();
    }
}
