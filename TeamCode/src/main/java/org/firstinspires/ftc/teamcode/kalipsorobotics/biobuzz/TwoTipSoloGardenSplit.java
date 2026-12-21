package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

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
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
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
@Autonomous(name = "TwoTipSoloGardenSplit", group = "Auto")
public class TwoTipSoloGardenSplit extends KOpMode {
    private static final String TAG = "Auto_GardenSplit";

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

    static public final double MANUAL_TARGET_X = 1525;

    // ============================== Field positions (mm, theta in RADIANS) ==============================
    // Robot body reach, measured at the 2026-11-22 corner pose (278, 188): 278 mm back, 188 mm side, ~336 mm to a corner.

    static final Position ROBOT_START_POS = TwoTipSoloAuto.ROBOT_START_POS;
    static final Position GARDEN_POS = TwoTipSoloAuto.GARDEN_POS;
    /** In front of flower 1, back (arm side) toward it. Used for the step 2 shot and as flower 1's setup spot. */
    static final Position FLOWER_1_FRONT = TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
    /** Flower 2 setup spot, back (arm side) toward it. */
    static final Position FLOWER_2_SETUP = new Position(TwoTipSoloAuto.FLOWER_INTAKE_POSITION_2.getX() + 150, TwoTipSoloAuto.FLOWER_INTAKE_POSITION_2.getY(), TwoTipSoloAuto.FLOWER_INTAKE_POSITION_2.getTheta());
    /** End of flower 2's push-in (PUSH_IN_MM past FLOWER_2_SETUP). */
    static final Position FLOWER_2_END = TwoTipSoloAuto.FLOWER_2_END;
    /** U back, end of the turn to -90 deg. Turning corner reach 336 mm keeps x <= 1086 (Hive leg at 1165). */
    static final Position U_HIGH_POINT = new Position(750, 2300, Math.toRadians(-90));
    /** U back, descending leg facing -y. Side reach 188 mm keeps x <= 1058 beside the Hive (leg at 1165). */
    static final Position U_MID_POINT = new Position(900, 900, Math.toRadians(-90));
    /** Park: front to the low-y wall, back and arm toward the parking zone (+y). TODO-measure x (arm x must be < 300). */
    static final Position CORNER_PARK_POS = new Position(275, 350, Math.toRadians(-90));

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

        // 0.2  Shooter flywheel controller. Runs for the whole auto; each shot sets its target.
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setName("shooterRun");
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setDependentActions(delayBeforeStart);
        auto.addAction(shooterRun);

        // 0.3  Shoot the preload at Cell A.
        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(new Point(MANUAL_TARGET_X, 2114.93));
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        trip0Shoot.setDependentActions(delayBeforeStart);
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

        //======================================================================================
        // STEP 1  GARDEN: intake 4 balls, shoot 2 -> Cell A
        //======================================================================================

        // 1.1  Drive to the garden. Gives up after the timeout if blocked.
        IPurePursuitAction trip1GoToGarden = new AdaptivePurePursuitAction(driveTrain);
        trip1GoToGarden.setName("trip1GoToGarden");
        trip1GoToGarden.setMaxTimeOutMS(1500); // TODO-measure
        trip1GoToGarden.addPosition(GARDEN_POS);
        trip1GoToGarden.setFinalSearchRadiusMM(50);
        trip1GoToGarden.setFinalAngleLockingThresholdDeg(5);
        trip1GoToGarden.setDependentActions(trip0Shoot);
        auto.addAction(trip1GoToGarden);

        KServoAutoAction flowerUp = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        flowerUp.setName("flowerUp");
        flowerUp.setDependentActions(trip1GoToGarden);
        auto.addAction(flowerUp);

        // 1.2  In parallel with 1.1: back intake on.
        IntakeFullAction trip1IntakeFullAction = new IntakeFullAction(stopper, intake.getModule(IntakeSide.BACK), 1_000_000, IntakeConfig.intakePower);
        trip1IntakeFullAction.setName("trip1IntakeFullAction");
        trip1IntakeFullAction.setDependentActions(trip0Shoot);
        auto.addAction(trip1IntakeFullAction);

        // 1.3  Back intake off once the drive ends (stops 1.2).
        IntakeStop trip1StopIntake = new IntakeStop(trip1IntakeFullAction);
        trip1StopIntake.setName("trip1StopIntake");
        trip1StopIntake.setDependentActions(trip1GoToGarden);
        auto.addAction(trip1StopIntake);

        // 1.4  In parallel with 1.3: shoot 2 of 4 at Cell A. The short feed window keeps 2 behind the stopper.
        ShootAllAction gardenShootA = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        gardenShootA.setName("gardenShootA");
        gardenShootA.setTargetPoint(new Point(MANUAL_TARGET_X, 2114.93));
        gardenShootA.setShootTimeMs(PARTIAL_SHOOT_MS);
        gardenShootA.setDependentActions(trip1GoToGarden);
        auto.addAction(gardenShootA);

        //======================================================================================
        // STEP 2  CROSS: drive to flower 1 (arm UP), shoot the other 2 -> Cell B
        //======================================================================================

        // 2.1  Drive to FLOWER_1_FRONT. Waypoints match TwoTipSoloAuto.nt2GoToShoot, shifted for the corrected start pose.
        IPurePursuitAction crossToFlower1 = new AdaptivePurePursuitAction(driveTrain);
        crossToFlower1.setName("crossToFlower1");
        crossToFlower1.setMaxTimeOutMS(4000); // TODO-measure
        crossToFlower1.setPlanStartPosition(GARDEN_POS);
        crossToFlower1.addPosition(800, 1771.89, 105); // theta in degrees
        crossToFlower1.addPosition(900, 596.89, 105);  // theta in degrees
        crossToFlower1.addPosition(new Position(FLOWER_1_FRONT.getX() + 25, FLOWER_1_FRONT.getY() - 25, FLOWER_1_FRONT.getTheta()));
        crossToFlower1.setFinalSearchRadiusMM(100);
        crossToFlower1.setFinalAngleLockingThresholdDeg(5);
        crossToFlower1.setDependentActions(gardenShootA);
        auto.addAction(crossToFlower1);

        // 2.2  Shoot the remaining 2 garden balls at Cell B.
        ShootAllAction f1FrontShootB = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        f1FrontShootB.setName("f1FrontShootB");
        f1FrontShootB.setTargetPoint(new Point(MANUAL_TARGET_X, 1504.553));
        f1FrontShootB.setDependentActions(crossToFlower1);
        f1FrontShootB.setShootTimeMs(600);
        auto.addAction(f1FrontShootB);

        //======================================================================================
        // STEP 3  FLOWER 1: intake, shoot -> Cell B in place, exit
        // Robot faces 90 deg with the flower behind it: + drives away from the flower, - drives into it.
        //======================================================================================

        // 3.1  Back off so the arm can drop without hitting the flower (arm UP).

        // 3.2  Arm DOWN.
        KServoAutoAction f1ArmDown = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        f1ArmDown.setName("f1ArmDown");
        f1ArmDown.setDependentActions(crossToFlower1);
        auto.addAction(f1ArmDown);

        // 3.3  In parallel with 3.2: flower intake on. Runs until 3.6 stops it.
        IntakeFullAction f1IntakeOn = new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 1_000_000, IntakeConfig.intakePower);
        f1IntakeOn.setName("f1IntakeOn");
        f1IntakeOn.setDependentActions(crossToFlower1);
        auto.addAction(f1IntakeOn);

        // 3.4  Drive backward into the flower: undo the 3.1 back-off, then PUSH_IN_MM. Overshoot is fine.
        MoveStraightPIDAction f1DriveIn = new MoveStraightPIDAction(driveTrain, -(F1_BACKOFF_MM + FullFlowerAction.PUSH_IN_MM) + 10);
        f1DriveIn.setName("f1DriveIn");
        f1DriveIn.setTimeoutMS(STRAIGHT_TIMEOUT_MS);
        f1DriveIn.setFinishOnPass(true);
        f1DriveIn.setDependentActions(f1FrontShootB);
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

        //======================================================================================
        // STEP 4  FLOWER 2: drive there, intake, exit
        // Robot faces 0 deg with the flower behind it: + drives away from the wall (+x), - drives into the flower.
        //======================================================================================

        // Where step 3 leaves the robot: net -PUSH_IN_MM in (3.1 + 3.4), then +F1_EXIT_MM out (3.8), along y.
        Position flower1ExitPos = new Position(
                FLOWER_1_FRONT.getX(),
                FLOWER_1_FRONT.getY() - FullFlowerAction.PUSH_IN_MM + F1_EXIT_MM,
                FLOWER_1_FRONT.getTheta());

        // 4.1  Drive to FLOWER_2_SETUP, turning on the way (arm UP).
        //      Waypoint (840, 900) dodges the parking zone (x < 300): a turning corner (336 mm reach) stays at x >= 504.
        IPurePursuitAction toFlower2 = new AdaptivePurePursuitAction(driveTrain);
        toFlower2.setName("toFlower2");
        toFlower2.setMaxTimeOutMS(3000); // TODO-measure
        toFlower2.setPlanStartPosition(flower1ExitPos);
        toFlower2.addPosition(840, 900, 105); // dodge point, theta in degrees
        toFlower2.addPosition(FLOWER_2_SETUP);
        toFlower2.setFinalSearchRadiusMM(50);
        toFlower2.setFinalAngleLockingThresholdDeg(5);
        toFlower2.setDependentActions(f1ShootB);
        auto.addAction(toFlower2);

        WaitAction waitToDeployFlower = new WaitAction(1000);
        waitToDeployFlower.setDependentActions(f1Stow);
        auto.addAction(waitToDeployFlower);

        // 4.2  Arm DOWN.
        KServoAutoAction f2ArmDown = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        f2ArmDown.setName("f2ArmDown");
        f2ArmDown.setDependentActions(waitToDeployFlower);
        auto.addAction(f2ArmDown);

        // 4.3  In parallel with 4.2: flower intake on. Runs until 4.6 stops it.
        IntakeFullAction f2IntakeOn = new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 1_000_000, IntakeConfig.intakePower);
        f2IntakeOn.setName("f2IntakeOn");
        f2IntakeOn.setDependentActions(toFlower2);
        auto.addAction(f2IntakeOn);

        // 4.4  Drive backward PUSH_IN_MM into the flower. Overshoot is fine.
        MoveStraightPIDAction f2DriveIn = new MoveStraightPIDAction(driveTrain, -FullFlowerAction.PUSH_IN_MM);
        f2DriveIn.setName("f2DriveIn");
        f2DriveIn.setTimeoutMS(STRAIGHT_TIMEOUT_MS);
        f2DriveIn.setFinishOnPass(true);
        f2DriveIn.setDependentActions(toFlower2);
        auto.addAction(f2DriveIn);

        // 4.5  Hold in the flower while the intake runs.
        WaitAction f2Wait = new WaitAction(FLOWER_2_INTAKE_MS);
        f2Wait.setName("f2Wait");
        f2Wait.setDependentActions(f2DriveIn);
        auto.addAction(f2Wait);

        WaitAction intakeWhileDriveAway = new WaitAction(1000);
        intakeWhileDriveAway.setName("intakeWhileDriveAway");
        intakeWhileDriveAway.setDependentActions(f2Wait);
        auto.addAction(intakeWhileDriveAway);

        // 4.6  Flower intake off (stops and finishes 4.3).
        IntakeStop f2IntakeOff = new IntakeStop(f2IntakeOn);
        f2IntakeOff.setName("f2IntakeOff");
        f2IntakeOff.setDependentActions(intakeWhileDriveAway);
        auto.addAction(f2IntakeOff);

//        // 4.7  Drive straight out of the flower (arm DOWN), before any turn.
//        MoveStraightPIDAction f2Out = new MoveStraightPIDAction(driveTrain, F2_EXIT_MM);
//        f2Out.setName("f2Out");
//        f2Out.setTimeoutMS(STRAIGHT_TIMEOUT_MS);
//        f2Out.setDependentActions(f2Wait);
//        auto.addAction(f2Out);

        Position flower2ExitPos = new Position(
                FLOWER_2_END.getX() + F2_EXIT_MM,
                FLOWER_2_END.getY(),
                FLOWER_2_END.getTheta());

        IPurePursuitAction returnCrossField = new AdaptivePurePursuitAction(driveTrain);
        returnCrossField.setName("returnCrossField");
        returnCrossField.setMaxTimeOutMS(5000); // TODO-measure
        returnCrossField.setPlanStartPosition(flower2ExitPos);
        returnCrossField.addPosition(U_HIGH_POINT);
        returnCrossField.addPosition(U_MID_POINT);
        returnCrossField.addPosition(CORNER_PARK_POS);
        returnCrossField.setFinalSearchRadiusMM(50);
        returnCrossField.setFinalAngleLockingThresholdDeg(5);
        returnCrossField.setDependentActions(f2Wait);
        auto.addAction(returnCrossField);

        WaitAction waitToLift = new WaitAction(500);
        waitToLift.setName("waitToLift");
        waitToLift.setDependentActions(f2Wait);
        auto.addAction(waitToLift);

        // 4.8  Arm to LIFT for the U back.
        KServoAutoAction f2Lift = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        f2Lift.setName("f2Lift");
        f2Lift.setDependentActions(waitToLift);
        auto.addAction(f2Lift);

        WaitAction waitToFlowerDownPark = new WaitAction(1000);
        waitToFlowerDownPark.setName("waitToFlowerDownPark");
        waitToFlowerDownPark.setDependentActions(f2Lift);
        auto.addAction(waitToFlowerDownPark);

        //======================================================================================
        // STEP 5  PARK: U back above the Hive, shoot -> Cell B, arm DOWN over the parking zone
        // Two paths, because only a path's last point is angle-locked: the turn to -90 deg gets its own path.
        //======================================================================================

        // Where step 4 leaves the robot: FLOWER_2_END, then +F2_EXIT_MM out (4.7), along x.


        // 5.1  Drive across at flower 2's y and turn to -90 deg, ending at U_HIGH_POINT (arm LIFT).

        // 5.2  Drive down beside the Hive to CORNER_PARK_POS, already facing -y (arm LIFT).

        // 5.3  Shoot the flower 2 balls at Cell B.
        ShootAllAction cornerShootB = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        cornerShootB.setName("cornerShootB");
        cornerShootB.setTargetPoint(new Point(MANUAL_TARGET_X, 1504.553));
        cornerShootB.setDependentActions(returnCrossField);
        auto.addAction(cornerShootB);

        // 5.4  Arm DOWN over the parking zone (x 0..300, y 600..1200).
        parkArmDown = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        parkArmDown.setName("parkArmDown");
        parkArmDown.setDependentActions(waitToFlowerDownPark);
        auto.addAction(parkArmDown);

        //======================================================================================
        // FORCE PARK  Separate action set. Replaces `auto` when time runs low (see MATCH LOOP).
        // Paths are precomputed from the last path's end. If the robot is > 300 mm from there when it
        // starts, AdaptivePurePursuitAction replans from the robot's pose while the robot sits still.
        //======================================================================================

//        KActionSet forcePark = new KActionSet();
//        forcePark.setName("forcePark");
//
//        // FP.1  Arm UP before driving.
//        KServoAutoAction fpStow = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
//        fpStow.setName("fpStow");
//        forcePark.addAction(fpStow);

        // FP.2  Drive the same tail as the U back: U_MID_POINT, then CORNER_PARK_POS.
//        IPurePursuitAction fpDrive = new AdaptivePurePursuitAction(driveTrain);
//        fpDrive.setName("fpDrive");
//        fpDrive.setMaxTimeOutMS(3000); // TODO-measure
//        fpDrive.addPosition(U_MID_POINT);
//        fpDrive.addPosition(CORNER_PARK_POS);
//        fpDrive.setDependentActions(fpStow);
//        forcePark.addAction(fpDrive);

        // FP.3  Arm DOWN over the parking zone.
//        KServoAutoAction fpArmDown = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
//        fpArmDown.setName("fpArmDown");
//        fpArmDown.setDependentActions(fpDrive);
//        forcePark.addAction(fpArmDown);

        //======================================================================================
        // INIT LOOP  Pick the start delay on gamepad 1 while the paths precompute.
        // (A path that is not precomputed plans during the match while the robot sits still.)
        //======================================================================================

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

            // Switch to the force park once, when time runs low, unless step 5.4 has already started.
            boolean timeToPark = matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            if (timeToPark && !forceParking && !parkArmDown.getHasStarted()) {
                forceParking = true;
                // Parking only needs the drivetrain and the arm: stop everything else.
                shooter.stop();
                intake.stop();
                turretAutoAlign.stop();
                SharedData.stopHiveLook();
                KLog.d(TAG, "event=stopForPark");
                // `auto` stops updating, so stop the drive it may have been commanding.
                driveTrain.setPower(0);
                KLog.d(TAG, "event=forcePark t=" + matchTimer.milliseconds());
            }
//
//            if (forceParking) {
//                forcePark.updateCheckDone();
//            } else {
//                auto.updateCheckDone();
//            }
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
