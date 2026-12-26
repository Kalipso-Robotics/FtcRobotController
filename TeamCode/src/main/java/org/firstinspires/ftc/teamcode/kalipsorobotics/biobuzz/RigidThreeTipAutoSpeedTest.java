package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.ROBOT_START_POS;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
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
 * Every point is in its own trip in addTrips, and changing it only changes this auto. Only the start pose is shared
 * (TwoTipSoloAuto.ROBOT_START_POS). It parks with FORCE_PARK_MS_LEFT left even if it is not done.
 */
@Autonomous(name = "RigidThreeTipAutoSpeedTest", group = "Auto")
public class RigidThreeTipAutoSpeedTest extends KOpMode {
    private static final String TAG = "RigidThreeTipAutoSpeedTest";

    // ===================== TIMING AND DISTANCES (the points are in addTrips) =====================
    final double AUTO_LENGTH_MS = 30000;
    final double FORCE_PARK_MS_LEFT = 2000;     // TODO-check: enough time to park from anywhere?
    final double flower1IntakeMS = 800;         // trip 2: how long it intakes after the push-in
    final double flower2IntakeMS = 800;         // trip 4
    final double FLOWER_PUSH_IN_MM = 300;       // straight back into the Flower, from the end of the path
    final double FLOWER_LOWER_WAIT_MS = 1000;   // lower the arm once the robot is close to the Flower
    final double INTAKE_UNTIL_STOPPED_MS = 1_000_000;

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

        WaitAction delayBeforeStart = new WaitAction(0); // the driver picks the real time below
        delayBeforeStart.setName("delayBeforeStart");
        redRigidThreeTipAuto.addAction(delayBeforeStart);

        // One ShooterRun for the whole auto: every shot shares it.
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions(delayBeforeStart);
        redRigidThreeTipAuto.addAction(shooterRun);

        ShootAllAction lastShoot = addTrips(delayBeforeStart);

        // Not in the action set: the match loop runs it instead of the auto.
        FollowPathAction goToPark = new FollowPathAction(follower);
        goToPark.setName("goToPark");
        goToPark.setTimeoutMs(5000);
        goToPark.addPoint(309.12, 1271.89, 180);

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
    // To move a point, change its addPoint(x mm, y mm, heading DEGREES). The last point of a path is where it stops.
    // To give a drive more or less time, change its setTimeoutMs: it gives up then, so the robot never keeps pushing.

    /** Every trip in order. Returns the last shot. */
    private ShootAllAction addTrips(WaitAction delayBeforeStart) {
        //------------------- TRIP 0: preload -> Cell A -------------------
        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip0Shoot.setShooterReadyTimeoutMs(3500); // the shooter starts from a stop, so it gets longer
        trip0Shoot.setDependentActions(delayBeforeStart);
        redRigidThreeTipAuto.addAction(trip0Shoot);

        //------------------- TRIP 1: Garden -> Cell B -------------------
        IntakeFullAction trip1IntakeFullAction = new IntakeFullAction(stopper, intake, INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower);
        trip1IntakeFullAction.setName("trip1IntakeFullAction");
        trip1IntakeFullAction.setDependentActions(trip0Shoot);
        redRigidThreeTipAuto.addAction(trip1IntakeFullAction);

        FollowPathAction trip1GoToGarden = new FollowPathAction(follower);
        trip1GoToGarden.setName("trip1GoToGarden");
        trip1GoToGarden.setTimeoutMs(1500);
        trip1GoToGarden.addPoint(240, 3378, 0);
        trip1GoToGarden.setDependentActions(trip0Shoot);
        redRigidThreeTipAuto.addAction(trip1GoToGarden);

        FollowPathAction trip1GoOutOfGarden = new FollowPathAction(follower);
        trip1GoOutOfGarden.setName("trip1GoOutOfGarden");
        trip1GoOutOfGarden.setTimeoutMs(1500);
        trip1GoOutOfGarden.addPoint(887, 3417.5, 0);
        trip1GoOutOfGarden.setDependentActions(trip1GoToGarden);
        redRigidThreeTipAuto.addAction(trip1GoOutOfGarden);

        IntakeStop trip1StopIntake = new IntakeStop(trip1IntakeFullAction);
        trip1StopIntake.setName("trip1StopIntake");
        trip1StopIntake.setDependentActions(trip1GoOutOfGarden);
        redRigidThreeTipAuto.addAction(trip1StopIntake);

        FollowPathAction trip1GoToShoot = new FollowPathAction(follower);
        trip1GoToShoot.setName("trip1GoToShoot");
        trip1GoToShoot.setTimeoutMs(5000);
        trip1GoToShoot.addPoint(573, 2983, 90);
        trip1GoToShoot.addPoint(720, 1177, 90);
        trip1GoToShoot.addPoint(1191, 487, 90); // shoots Cell B from here
        trip1GoToShoot.setDependentActions(trip1StopIntake);
        redRigidThreeTipAuto.addAction(trip1GoToShoot);

        FlowerMoveAction trip1FlowerRaise = new FlowerMoveAction(intake, 1000, FlowerMech.UP_POS);
        trip1FlowerRaise.setName("trip1FlowerRaise");
        trip1FlowerRaise.setDependentActions(trip1StopIntake);
        redRigidThreeTipAuto.addAction(trip1FlowerRaise);

        ShootAllAction trip1Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip1Shoot.setName("trip1Shoot");
        trip1Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        trip1Shoot.setDependentActions(trip1GoToShoot, trip1FlowerRaise);
        redRigidThreeTipAuto.addAction(trip1Shoot);

        //------------------- TRIP 2: Flower 1 -> Cell B, shot from the Flower -------------------
        FollowPathAction trip2GoToFlower1 = new FollowPathAction(follower);
        trip2GoToFlower1.setName("trip2GoToFlower1");
        trip2GoToFlower1.setTimeoutMs(5000);
        trip2GoToFlower1.addPoint(1209.27, 660.39, 90);
        trip2GoToFlower1.addPoint(1209.27, 560.39, 90); // then it pushes FLOWER_PUSH_IN_MM into the Flower

        KActionSet trip2Flower1Intake = newFlowerIntake(trip2GoToFlower1, flower1IntakeMS);
        trip2Flower1Intake.setName("trip2Flower1Intake");
        trip2Flower1Intake.setDependentActions(trip1Shoot);
        redRigidThreeTipAuto.addAction(trip2Flower1Intake);

        ShootAllAction trip2Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip2Shoot.setName("trip2Shoot");
        trip2Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        trip2Shoot.setDependentActions(trip2Flower1Intake);
        redRigidThreeTipAuto.addAction(trip2Shoot);

        //------------------- TRIP 3: teammate's balls -> Cell A -------------------
        FlowerMoveAction trip3FlowerRaise = new FlowerMoveAction(intake, 1000, FlowerMech.UP_POS); // drive out of the Flower first
        trip3FlowerRaise.setName("trip3FlowerRaise");
        trip3FlowerRaise.setDependentActions(trip2Shoot);
        redRigidThreeTipAuto.addAction(trip3FlowerRaise);

        IntakeFullAction trip3IntakeFullAction = new IntakeFullAction(stopper, intake, INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower);
        trip3IntakeFullAction.setName("trip3IntakeFullAction");
        trip3IntakeFullAction.setDependentActions(trip2Shoot);
        redRigidThreeTipAuto.addAction(trip3IntakeFullAction);

        FollowPathAction trip3GoToAllianceBalls = new FollowPathAction(follower);
        trip3GoToAllianceBalls.setName("trip3GoToAllianceBalls");
        trip3GoToAllianceBalls.setTimeoutMs(5000);
        trip3GoToAllianceBalls.addPoint(309, 1272, 180); // TODO-measure: front intake facing the wall
        trip3GoToAllianceBalls.setDependentActions(trip2Shoot);
        redRigidThreeTipAuto.addAction(trip3GoToAllianceBalls);

        WaitAction trip3WaitForBalls = new WaitAction(500); // TODO-measure: keep the intake on this long at the balls
        trip3WaitForBalls.setName("trip3WaitForBalls");
        trip3WaitForBalls.setDependentActions(trip3GoToAllianceBalls);
        redRigidThreeTipAuto.addAction(trip3WaitForBalls);

        IntakeStop trip3StopIntake = new IntakeStop(trip3IntakeFullAction);
        trip3StopIntake.setName("trip3StopIntake");
        trip3StopIntake.setDependentActions(trip3WaitForBalls);
        redRigidThreeTipAuto.addAction(trip3StopIntake);

        FollowPathAction trip3GoToShoot = new FollowPathAction(follower);
        trip3GoToShoot.setName("trip3GoToShoot");
        trip3GoToShoot.setTimeoutMs(5000);
        trip3GoToShoot.addPoint(787, 3300, 90); // shoots Cell A from here. TODO-measure
        trip3GoToShoot.setDependentActions(trip3StopIntake);
        redRigidThreeTipAuto.addAction(trip3GoToShoot);

        FlowerMoveAction trip3FlowerRaiseAgain = new FlowerMoveAction(intake, 1000, FlowerMech.UP_POS);
        trip3FlowerRaiseAgain.setName("trip3FlowerRaiseAgain");
        trip3FlowerRaiseAgain.setDependentActions(trip3StopIntake);
        redRigidThreeTipAuto.addAction(trip3FlowerRaiseAgain);

        ShootAllAction trip3Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip3Shoot.setName("trip3Shoot");
        trip3Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip3Shoot.setDependentActions(trip3GoToShoot, trip3FlowerRaiseAgain);
        redRigidThreeTipAuto.addAction(trip3Shoot);

        //------------------- TRIP 4: Flower 2 -> Cell A -------------------
        FollowPathAction trip4GoToFlower2 = new FollowPathAction(follower);
        trip4GoToFlower2.setName("trip4GoToFlower2");
        trip4GoToFlower2.setTimeoutMs(5000);
        trip4GoToFlower2.addPoint(482, 2492, 0);
        trip4GoToFlower2.addPoint(482, 2392, 0); // then it pushes FLOWER_PUSH_IN_MM into the Flower

        KActionSet trip4Flower2Intake = newFlowerIntake(trip4GoToFlower2, flower2IntakeMS);
        trip4Flower2Intake.setName("trip4Flower2Intake");
        trip4Flower2Intake.setDependentActions(trip3Shoot);
        redRigidThreeTipAuto.addAction(trip4Flower2Intake);

        FollowPathAction trip4GoToShoot = new FollowPathAction(follower);
        trip4GoToShoot.setName("trip4GoToShoot");
        trip4GoToShoot.setTimeoutMs(5000);
        trip4GoToShoot.addPoint(500, 2400, 0);  // straight out of the Flower, then turn
        trip4GoToShoot.addPoint(787, 3300, 90); // shoots Cell A from here, same spot as trip 3
        trip4GoToShoot.setDependentActions(trip4Flower2Intake);
        redRigidThreeTipAuto.addAction(trip4GoToShoot);

        FlowerMoveAction trip4FlowerRaise = new FlowerMoveAction(intake, 1000, FlowerMech.UP_POS); // drive out of the Flower first
        trip4FlowerRaise.setName("trip4FlowerRaise");
        trip4FlowerRaise.setDependentActions(trip4Flower2Intake);
        redRigidThreeTipAuto.addAction(trip4FlowerRaise);

        ShootAllAction trip4Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip4Shoot.setName("trip4Shoot");
        trip4Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip4Shoot.setDependentActions(trip4GoToShoot, trip4FlowerRaise);
        redRigidThreeTipAuto.addAction(trip4Shoot);

        return trip4Shoot;
    }

    /**
     * Runs the path to a Flower with the Flower's intake side on, pushes in, and lowers the arm. Both Flower trips use it.
     * Same steps as FullFlowerAction, which still drives with the old pure pursuit.
     */
    private KActionSet newFlowerIntake(FollowPathAction goToFlower, double intakeMS) {
        KActionSet flowerIntake = new KActionSet();

        IntakeFullAction intakeFullAction = new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower);
        intakeFullAction.setName("intakeFullAction");
        flowerIntake.addAction(intakeFullAction);

        flowerIntake.addAction(goToFlower);

        MoveStraightPIDAction pushIn = new MoveStraightPIDAction(driveTrain, -FLOWER_PUSH_IN_MM); // negative = backward
        pushIn.setName("pushIn");
        pushIn.setTimeoutMS(1000);
        pushIn.setFinishOnPass(true); // going too deep is fine: driving back would pull the robot out
        pushIn.setDependentActions(goToFlower);
        flowerIntake.addAction(pushIn);

        WaitAction waitForBalls = new WaitAction(intakeMS);
        waitForBalls.setName("waitForBalls");
        waitForBalls.setDependentActions(pushIn);
        flowerIntake.addAction(waitForBalls);

        IntakeStop stopIntake = new IntakeStop(intakeFullAction);
        stopIntake.setName("stopIntake");
        stopIntake.setDependentActions(waitForBalls);
        flowerIntake.addAction(stopIntake);

        // Down, up a little, and down again: shakes the balls loose.
        FlowerMoveAction flowerLower = new FlowerMoveAction(intake, FLOWER_LOWER_WAIT_MS, FlowerMech.DOWN_POS);
        flowerLower.setName("flowerLower");
        flowerIntake.addAction(flowerLower);

        FlowerMoveAction flowerHover = new FlowerMoveAction(intake, 0, FlowerMech.HOVER_POS);
        flowerHover.setName("flowerHover");
        flowerHover.setDependentActions(flowerLower);
        flowerIntake.addAction(flowerHover);

        FlowerMoveAction flowerLowerAgain = new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS);
        flowerLowerAgain.setName("flowerLowerAgain");
        flowerLowerAgain.setDependentActions(flowerHover);
        flowerIntake.addAction(flowerLowerAgain);

        return flowerIntake;
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
    }
}
