package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.AdaptiveBranchingSoloAuto.*;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.PARK_POSITION;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.ROBOT_START_POS;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FlowerMoveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.FollowPathAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFollower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

/**
 * Speed test (Red): three tips if every ball goes in, with no camera and no decisions.
 * Like AdaptiveBranchingSoloAuto, but it gets the teammate's balls before Flower 2.
 *
 *   trip 0: preload          -> Cell A (tip 1)
 *   trip 1: Garden           -> Cell B
 *   trip 2: Flower 1         -> Cell B (tip 2)
 *   trip 3: teammate's balls -> Cell A
 *   trip 4: Flower 2         -> Cell A (tip 3), then park
 *
 * The spots and timings are AdaptiveBranchingSoloAuto's: tune them there and both autos change.
 * Like that auto, it parks with FORCE_PARK_MS_LEFT left even if it is not done.
 */
@Autonomous(name = "RigidThreeTipAutoSpeedTest", group = "Auto")
public class RigidThreeTipAutoSpeedTest extends KOpMode {
    private static final String TAG = "RigidThreeTipAutoSpeedTest";

    KActionSet redRigidThreeTipAuto;
    DriveTrain driveTrain;
    Follower follower; // follows the paths, every goTo shares it
    Shooter shooter;
    Intake intake;
    Stopper stopper;
    Turret turret;
    TurretAutoAlign turretAutoAlign;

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
        follower = KalipsoFollower.create(hardwareMap);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        sleep(1000); // let the IMU settle before odometry starts
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, ROBOT_START_POS);

        intake = new Intake(opModeUtilities);
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret);

        intake.getFlower().getServo().setPosition(FlowerMech.UP_POS); // fits in the starting box
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        redRigidThreeTipAuto = new KActionSet();
        redRigidThreeTipAuto.setName("redRigidThreeTipAuto");

        WaitAction delayBeforeStart = add(new WaitAction(0), "delayBeforeStart"); // the driver picks the real time below

        // One ShooterRun for the whole auto: every shot shares it.
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        add(shooterRun, "shooterRun", delayBeforeStart);

        Action lastShoot = addTrips(delayBeforeStart);

        // Not in the action set: the match loop runs it instead of the auto.
        FollowPathAction goToPark = newGoTo(PARK_POSITION);
        goToPark.setName("goToPark");

        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1);
        setAutoDelayAction.setName("setAutoDelayAction");
        setAutoDelayAction.setShowTelemetry(false); // shown below
        while (opModeInInit()) {
            turretAutoAlign.updateCheckDone(); // aimed before START, so trip 0 does not wait on the turret
            setAutoDelayAction.updateCheckDone();

            telemetry.addData("Start delay (DPAD L/R, LB+RB = ok)", setAutoDelayAction.getTimeMS() + " ms"
                    + (setAutoDelayAction.getIsDone() ? " CONFIRMED" : ""));
            addOdometryTelemetry();
            telemetry.update();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        ElapsedTime matchTimer = new ElapsedTime();
        boolean parking = false;

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while this is updated

            boolean timeToPark = matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            if (!parking && (timeToPark || lastShoot.getIsDone())) {
                parking = true;
                stopEverythingButDrive();
                KLog.d(TAG, "parking at " + matchTimer.milliseconds() + " ms, allShotsDone=" + lastShoot.getIsDone());
            }

            if (parking) {
                goToPark.updateCheckDone(); // the auto's actions are not updated any more
            } else {
                redRigidThreeTipAuto.updateCheckDone();
            }

            telemetry.addData("Time", "%.1f s%s", matchTimer.seconds(), parking ? "  PARKING" : "");
            addOdometryTelemetry();
            telemetry.update();
        }
        shooter.stop();
        cleanupRobot();
    }

    // ===================== TRIPS =====================

    /** Every trip in order. Returns the last shot. */
    private Action addTrips(Action delayBeforeStart) {
        //------------------- TRIP 0: preload -> Cell A -------------------
        ShootAllAction trip0Shoot = addShoot("trip0Shoot", Cell.A, delayBeforeStart);
        trip0Shoot.setShooterReadyTimeoutMs(FIRST_SHOT_READY_MS);

        //------------------- TRIP 1: Garden -> Cell B -------------------
        IntakeFullAction trip1IntakeFullAction = add(newIntakeBothSides(), "trip1IntakeFullAction", trip0Shoot);
        Action trip1GoToGarden = add(newGoTo(GARDEN_POS).setTimeoutMs(GARDEN_TIMEOUT_MS), "trip1GoToGarden", trip0Shoot);
        Action trip1GoOutOfGarden = add(newGoTo(GARDEN_SHOOT_POS).setTimeoutMs(GARDEN_TIMEOUT_MS), "trip1GoOutOfGarden", trip1GoToGarden);
        Action trip1StopIntake = add(new IntakeStop(trip1IntakeFullAction), "trip1StopIntake", trip1GoOutOfGarden);
        Action trip1GoToShoot = addGoToShoot("trip1GoToShoot", trip1StopIntake,
                new Position(573, 2983, Math.toRadians(90)),
                new Position(720, 1177, Math.toRadians(90)),
                B_SHOOT_POS);
        Action trip1Shoot = addShoot("trip1Shoot", Cell.B, trip1GoToShoot);

        //------------------- TRIP 2: Flower 1 -> Cell B, shot from the Flower -------------------
        Action trip2Flower1Intake = addFlowerIntake("trip2Flower1Intake", trip1Shoot, BEFORE_FLOWER_1, FLOWER_INTAKE_POSITION_1);
        Action trip2Shoot = addShoot("trip2Shoot", Cell.B, trip2Flower1Intake);

        //------------------- TRIP 3: teammate's balls -> Cell A -------------------
        add(new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS), "trip3FlowerRaise", trip2Shoot);
        IntakeFullAction trip3IntakeFullAction = add(newIntakeBothSides(), "trip3IntakeFullAction", trip2Shoot);
        Action trip3GoToAllianceBalls = add(newGoTo(ALLIANCE_BALLS_POS), "trip3GoToAllianceBalls", trip2Shoot);
        Action trip3WaitForBalls = add(new WaitAction(ALLIANCE_BALLS_INTAKE_MS), "trip3WaitForBalls", trip3GoToAllianceBalls);
        Action trip3StopIntake = add(new IntakeStop(trip3IntakeFullAction), "trip3StopIntake", trip3WaitForBalls);
        Action trip3GoToShoot = addGoToShoot("trip3GoToShoot", trip3StopIntake, A_SHOOT_POS);
        Action trip3Shoot = addShoot("trip3Shoot", Cell.A, trip3GoToShoot);

        //------------------- TRIP 4: Flower 2 -> Cell A -------------------
        Action trip4Flower2Intake = addFlowerIntake("trip4Flower2Intake", trip3Shoot, BEFORE_FLOWER_2, FLOWER_2_POS);
        Action trip4GoToShoot = addGoToShoot("trip4GoToShoot", trip4Flower2Intake, FLOWER_2_BACK_OUT, A_SHOOT_POS);
        return addShoot("trip4Shoot", Cell.A, trip4GoToShoot);
    }

    // ===================== BUILDING BLOCKS =====================

    /** Names the action, makes it wait for the 'after' actions, and adds it to the auto. */
    private <T extends Action> T add(T action, String name, Action... after) {
        return addTo(redRigidThreeTipAuto, action, name, after);
    }

    /** Same as add, but into a smaller set of actions. */
    private <T extends Action> T addTo(KActionSet set, T action, String name, Action... after) {
        action.setName(name);
        action.setDependentActions(after);
        set.addAction(action);
        return action;
    }

    private ShootAllAction addShoot(String name, Cell cell, Action after) {
        ShootAllAction shoot = add(new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign), name, after);
        shoot.setTargetPoint(ShooterConfig.targetPoint(cell));
        return shoot;
    }

    /** Drives through the points to a shooting spot, and raises the Flower arm on the way. */
    private Action addGoToShoot(String name, Action after, Position... points) {
        KActionSet goToShoot = add(new KActionSet(), name, after);
        addTo(goToShoot, newGoTo(points), "goTo");
        addTo(goToShoot, new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS), "flowerRaise");
        return goToShoot;
    }

    /** Drives through the points to a Flower with the Flower's intake side on, pushes in, and lowers the arm. */
    private Action addFlowerIntake(String name, Action after, Position... points) {
        KActionSet flowerIntake = add(new KActionSet(), name, after);

        IntakeFullAction intakeFullAction = addTo(flowerIntake, new IntakeFullAction(stopper,
                intake.getModule(ModuleConfig.FLOWER_SIDE), INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower), "intakeFullAction");
        Action goToFlower = addTo(flowerIntake, newGoTo(points), "goToFlower");
        MoveStraightPIDAction pushIn = addTo(flowerIntake, new MoveStraightPIDAction(driveTrain, -FLOWER_PUSH_IN_MM), "pushIn", goToFlower);
        pushIn.setTimeoutMS(FLOWER_PUSH_IN_TIMEOUT_MS);
        pushIn.setFinishOnPass(true); // going too deep is fine: driving back would pull the robot out
        Action waitForBalls = addTo(flowerIntake, new WaitAction(FLOWER_INTAKE_MS), "waitForBalls", pushIn);
        addTo(flowerIntake, new IntakeStop(intakeFullAction), "stopIntake", waitForBalls);

        // Down, up a little, and down again: shakes the balls loose.
        Action flowerLower = addTo(flowerIntake, new FlowerMoveAction(intake, FLOWER_LOWER_WAIT_MS, FlowerMech.DOWN_POS), "flowerLower");
        Action flowerHover = addTo(flowerIntake, new FlowerMoveAction(intake, 0, FlowerMech.HOVER_POS), "flowerHover", flowerLower);
        addTo(flowerIntake, new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "flowerLowerAgain", flowerHover);
        return flowerIntake;
    }

    /** A path from wherever the robot is when it starts, through the points. */
    private FollowPathAction newGoTo(Position... points) {
        FollowPathAction goTo = new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS);
        for (Position point : points) {
            goTo.addPoint(point.getX(), point.getY(), Math.toDegrees(point.getTheta()));
        }
        return goTo;
    }

    private IntakeFullAction newIntakeBothSides() {
        return new IntakeFullAction(stopper, intake, INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower);
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
    }
}
