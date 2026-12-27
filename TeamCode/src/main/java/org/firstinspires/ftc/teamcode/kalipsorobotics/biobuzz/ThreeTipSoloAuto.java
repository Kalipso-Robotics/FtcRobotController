package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.PickByHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.CheckHiveStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleRaise;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallVision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FlowerMoveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.FollowPathAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFollower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.DriveConstants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFrame;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;

@Config
@Autonomous(name = "AdaptiveBranchingSoloAuto7", group = "Auto")
public class ThreeTipSoloAuto extends KOpMode {
    KActionSet auto;
    public DriveTrain driveTrain;
    Follower follower; // follows the paths, every FollowPathAction shares it
    Shooter shooter; Intake intake; Stopper stopper; Turret turret; FlowerMech flowerMech;
    TurretAutoAlign turretAutoAlign; BallVision ballVision;
    ShooterRun shooterRun; // shared by every shot
    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE; // or COLOR_BLOB (tune its HSV first)

    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true;
    final double FORCE_PARK_MS_LEFT = 2000;

    public static final Position ROBOT_START_POS = new Position(787, 3417.5, Math.toRadians(180));
    static final Position PARK_POSITION = new Position(309.12, 1271.89, Math.toRadians(180));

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
        sleep(1000);
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, ROBOT_START_POS);
        auto = new KActionSet();
        auto.setName("auto");
        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret); // follows SharedData.getTargetPoint() (Cell on the robot's end); each ShooterRun names its own Cell
        // Statics outlive an OpMode: never start with the last match's up Cell. Nothing has been shot yet, so A is up.
        SharedData.resetHiveState(Cell.A);
        if (USE_LIMELIGHT) startAprilTagDetection(turret);

        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, ballDetector, false);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        WaitAction delayBeforeStart = new WaitAction(0);   // set from SetAutoDelayAction below
        delayBeforeStart.setName("delayBeforeStart");
        auto.addAction(delayBeforeStart);

        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions(delayBeforeStart);
        auto.addAction(shooterRun);

        ShootAllAction shot1A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shot1A.setName("shot1A");
        shot1A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        shot1A.setShooterReadyTimeoutMs(3500);
        shot1A.setShootTimeMs(1020);
        shot1A.setDependentActions(delayBeforeStart);
        auto.addAction(shot1A);

        IntakeFullAction intakeGarden = new IntakeFullAction(stopper, intake, 1500, IntakeConfig.intakePower);
        intakeGarden.setName("intakeGarden");
        intakeGarden.setDependentActions(shot1A);
        auto.addAction(intakeGarden);

        FollowPathAction goToGarden = new FollowPathAction(follower);
        goToGarden.setName("goToGarden");
        goToGarden.addPoint(210, 3378, 180);
        goToGarden.setTimeoutMs(1500);
        goToGarden.setDependentActions(shot1A);
        auto.addAction(goToGarden);

        FollowPathAction goToShot2B = new FollowPathAction(follower);
        goToShot2B.setName("goToShot2B");
        goToShot2B.setPath(robot -> Path.from(robot)
                .bezierTo(Heading.tangent().plus(Math.PI),
                        KalipsoFrame.toPedro(492.2, 1803.4, 0).position(),
                        KalipsoFrame.toPedro(1191, 487, 0).position()));
        goToShot2B.setTimeoutMs(5000);
        goToShot2B.setDependentActions(goToGarden);
        auto.addAction(goToShot2B);

        KServoAutoAction liftShot2B = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftShot2B.setName("liftShot2B");
        liftShot2B.setDependentActions(goToGarden);
        auto.addAction(liftShot2B);

        CheckHiveStateAction checkShot2B = CheckHiveStateAction.untilKnown(Cell.B, 2000).setKnownEndsOnTip(false);
        checkShot2B.setName("checkShot2B");
        checkShot2B.setDependentActions(goToShot2B, liftShot2B);
        auto.addAction(checkShot2B);

        PickByHiveAction decideShot2 = new PickByHiveAction(Cell.B, buildDecideShot2Up(), buildDecideShot2Down());
        decideShot2.setName("decideShot2");
        decideShot2.setDependentActions(checkShot2B);
        auto.addAction(decideShot2);

        // FORCE PARK: with FORCE_PARK_MS_LEFT left in the match, drop everything and park
        IPurePursuitAction forcePark = new AdaptivePurePursuitAction(driveTrain);
        forcePark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing
        forcePark.setName("forcePark");
        forcePark.addPosition(PARK_POSITION);

        // Pick the start delay. Plan the paths meanwhile: if START is pressed here, a path left unplanned
        // gets planned during the match, and the robot sits still until it is done.
        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1);
        setAutoDelayAction.setName("setAutoDelayAction");
        while (!setAutoDelayAction.getIsDone() && opModeInInit()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            // Added before setAutoDelayAction, which sends the telemetry.
            telemetry.addLine(AdaptivePurePursuitAction.precomputeStatus());
            addGoalStateTelemetry(); // test the goal-state tracking before the match starts
            addOdometryTelemetry();
            setAutoDelayAction.updateCheckDone();
            initLoop();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        waitForStartPrecomputingPaths();
        ElapsedTime matchTimer = new ElapsedTime();   // starts when the match starts
        boolean forceParking = false;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            // Same tag as TeleOpRed so the two loop times compare directly; odoBad = invalid OctoQuad reads so far.
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            KLog.d("Loop_Speed", () -> (int) loopMs + "ms odoBad=" + SharedData.getUnhealthyCounter());
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while its action is updated

            boolean timeToPark = matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            if (timeToPark && !forceParking) {
                forceParking = true;
                stopEverythingButDrive();   // the auto actions are not updated any more, so nothing turns them back on
                KLog.d("ThreeTipSoloAuto", "force park at " + matchTimer.milliseconds() + " ms");
            }

            if (forceParking) {
                forcePark.updateCheckDone();   // the auto actions are not updated any more
            } else {
                auto.updateCheckDone();
            }
            KLog.d("Odometry", () -> "Position: " + SharedData.getOdometryWheelIMUPosition());
            addGoalStateTelemetry(); // up Cell changes also log as Vision_Limelight event=goalState
            telemetry.update();
        }
        shooter.stop();
        ballVision.close();
        cleanupRobot();
    }

    private KActionSet buildDecideShot2Up() {
        KActionSet decideShot2Up = new KActionSet();
        decideShot2Up.setName("decideShot2Up");

        ShootAllAction tipShot2B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        tipShot2B.setName("tipShot2B");
        tipShot2B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        tipShot2B.setShootTimeMs(1020);
        decideShot2Up.addAction(tipShot2B);

        KActionSet tipFlower1 = newFlowerPickup(new Position(1209.27, 660.39, Math.toRadians(90)), new Position(1209.27, 610.39, Math.toRadians(90)), 800, true, newFlowerPushIn());
        tipFlower1.setName("tipFlower1");
        tipFlower1.setDependentActions(tipShot2B);
        decideShot2Up.addAction(tipFlower1);

        ShootAllAction tipShot3B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        tipShot3B.setName("tipShot3B");
        tipShot3B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        tipShot3B.setShootTimeMs(1020);
        tipShot3B.setDependentActions(tipFlower1);
        decideShot2Up.addAction(tipShot3B);

        KServoAutoAction liftTipAllianceBalls = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftTipAllianceBalls.setName("liftTipAllianceBalls");
        liftTipAllianceBalls.setDependentActions(tipShot3B);
        decideShot2Up.addAction(liftTipAllianceBalls);

        IntakeFullAction intakeTipAllianceBalls = new IntakeFullAction(stopper, intake, 1_000_000, IntakeConfig.intakePower);
        intakeTipAllianceBalls.setName("intakeTipAllianceBalls");
        intakeTipAllianceBalls.setDependentActions(tipShot3B);
        decideShot2Up.addAction(intakeTipAllianceBalls);

        FollowPathAction goToTipAllianceBalls = new FollowPathAction(follower);
        goToTipAllianceBalls.setName("goToTipAllianceBalls");
        goToTipAllianceBalls.addPoint(309, 1272, 180);
        goToTipAllianceBalls.setTimeoutMs(5000);
        goToTipAllianceBalls.setDependentActions(tipShot3B);
        decideShot2Up.addAction(goToTipAllianceBalls);

        WaitAction waitTipAllianceBalls = new WaitAction(500);
        waitTipAllianceBalls.setName("waitTipAllianceBalls");
        waitTipAllianceBalls.setDependentActions(goToTipAllianceBalls);
        decideShot2Up.addAction(waitTipAllianceBalls);

        IntakeStop intakeTipAllianceBallsStop = new IntakeStop(intakeTipAllianceBalls);
        intakeTipAllianceBallsStop.setName("intakeTipAllianceBallsStop");
        intakeTipAllianceBallsStop.setDependentActions(waitTipAllianceBalls);
        decideShot2Up.addAction(intakeTipAllianceBallsStop);

        CheckHiveStateAction checkTipAllianceBalls = CheckHiveStateAction.untilKnown(Cell.B, 2000).setKnownEndsOnTip(false);
        checkTipAllianceBalls.setName("checkTipAllianceBalls");
        checkTipAllianceBalls.setDependentActions(waitTipAllianceBalls);
        decideShot2Up.addAction(checkTipAllianceBalls);

        PickByHiveAction tipDecideShot4 = new PickByHiveAction(Cell.B, buildTipDecideShot4Up(), buildTipDecideShot4Down());
        tipDecideShot4.setName("tipDecideShot4");
        tipDecideShot4.setDependentActions(checkTipAllianceBalls);
        decideShot2Up.addAction(tipDecideShot4);
        return decideShot2Up;
    }

    /** Drives through a point to a Flower with the intake on, pushes in, and lowers the arm. */
    private KActionSet newFlowerPickup(Position before, Position spot, double intakeMs, boolean flowerSideOnly, MoveStraightPIDAction pushIn) {
        KActionSet flowerPickup = new KActionSet();

        IntakeFullAction intakeFlower = flowerSideOnly
                ? new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 1_000_000, IntakeConfig.intakePower)
                : new IntakeFullAction(stopper, intake, 1_000_000, IntakeConfig.intakePower);
        intakeFlower.setName("intakeFlower");
        flowerPickup.addAction(intakeFlower);

        FollowPathAction goToFlower = new FollowPathAction(follower).setTimeoutMs(5000);
        goToFlower.addPoint(before.getX(), before.getY(), Math.toDegrees(before.getTheta()));
        goToFlower.addPoint(spot.getX(), spot.getY(), Math.toDegrees(spot.getTheta()));
        goToFlower.setName("goToFlower");
        flowerPickup.addAction(goToFlower);

        pushIn.setName("pushIn");
        pushIn.setDependentActions(goToFlower);
        flowerPickup.addAction(pushIn);

        WaitAction waitForBalls = new WaitAction(intakeMs);
        waitForBalls.setName("waitForBalls");
        waitForBalls.setDependentActions(pushIn);
        flowerPickup.addAction(waitForBalls);

        IntakeStop stopIntake = new IntakeStop(intakeFlower);
        stopIntake.setName("stopIntake");
        stopIntake.setDependentActions(waitForBalls);
        flowerPickup.addAction(stopIntake);

        // Down, up a little, and down again: shakes the balls loose.
        FlowerMoveAction lowerFlower = new FlowerMoveAction(intake, 1000, FlowerMech.DOWN_POS);
        lowerFlower.setName("lowerFlower");
        flowerPickup.addAction(lowerFlower);
        FlowerMoveAction hoverFlower = new FlowerMoveAction(intake, 0, FlowerMech.HOVER_POS);
        hoverFlower.setName("hoverFlower");
        hoverFlower.setDependentActions(lowerFlower);
        flowerPickup.addAction(hoverFlower);
        FlowerMoveAction lowerFlowerAgain = new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS);
        lowerFlowerAgain.setName("lowerFlowerAgain");
        lowerFlowerAgain.setDependentActions(hoverFlower);
        flowerPickup.addAction(lowerFlowerAgain);
        return flowerPickup;
    }

    /** Backs into the Flower. Once it is done the robot is parked there and the balls are still coming in. */
    private MoveStraightPIDAction newFlowerPushIn() {
        MoveStraightPIDAction pushIn = new MoveStraightPIDAction(driveTrain, -FullFlowerAction.PUSH_IN_MM);
        pushIn.setTimeoutMS(1000);
        pushIn.setFinishOnPass(true); // going too deep is fine: driving back would pull the robot out
        return pushIn;
    }

    private KActionSet buildTipDecideShot4Up() {
        KActionSet tipDecideShot4Up = new KActionSet();
        tipDecideShot4Up.setName("tipDecideShot4Up");

        FollowPathAction goToTipStayShot4B = new FollowPathAction(follower);
        goToTipStayShot4B.setName("goToTipStayShot4B");
        goToTipStayShot4B.addPoint(1191, 487, 90);
        goToTipStayShot4B.setTimeoutMs(5000);
        tipDecideShot4Up.addAction(goToTipStayShot4B);

        KServoAutoAction liftTipStayShot4B = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftTipStayShot4B.setName("liftTipStayShot4B");
        tipDecideShot4Up.addAction(liftTipStayShot4B);

        ShootAllAction tipStayShot4B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        tipStayShot4B.setName("tipStayShot4B");
        tipStayShot4B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        tipStayShot4B.setShootTimeMs(1020);
        tipStayShot4B.setDependentActions(goToTipStayShot4B, liftTipStayShot4B);
        tipDecideShot4Up.addAction(tipStayShot4B);

        KActionSet tipStayFlower2 = newFlowerPickup(new Position(609, 1072, Math.toRadians(0)), new Position(532, 2392, Math.toRadians(0)), 800, true, newFlowerPushIn());
        tipStayFlower2.setName("tipStayFlower2");
        tipStayFlower2.setDependentActions(tipStayShot4B);
        tipDecideShot4Up.addAction(tipStayFlower2);

        FollowPathAction goToTipStayShot5 = new FollowPathAction(follower);
        goToTipStayShot5.setName("goToTipStayShot5");
        goToTipStayShot5.addPoint(500, 2400, 0);
        goToTipStayShot5.addPoint(787, 3300, 90);
        goToTipStayShot5.setTimeoutMs(5000);
        goToTipStayShot5.setDependentActions(tipStayFlower2);
        tipDecideShot4Up.addAction(goToTipStayShot5);

        KServoAutoAction liftTipStayShot5 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftTipStayShot5.setName("liftTipStayShot5");
        liftTipStayShot5.setDependentActions(tipStayFlower2);
        tipDecideShot4Up.addAction(liftTipStayShot5);

        CheckHiveStateAction checkTipStayShot5A = CheckHiveStateAction.untilKnown(Cell.A, 2000).setKnownEndsOnTip(false);
        checkTipStayShot5A.setName("checkTipStayShot5A");
        checkTipStayShot5A.setDependentActions(goToTipStayShot5, liftTipStayShot5);
        tipDecideShot4Up.addAction(checkTipStayShot5A);

        PickByHiveAction tipStayDecideShot5 = new PickByHiveAction(Cell.A, buildTipStayDecideShot5Up(), buildTipStayDecideShot5Down());
        tipStayDecideShot5.setName("tipStayDecideShot5");
        tipStayDecideShot5.setDependentActions(checkTipStayShot5A);
        tipDecideShot4Up.addAction(tipStayDecideShot5);
        return tipDecideShot4Up;
    }

    private KActionSet buildTipStayDecideShot5Up() {
        KActionSet tipStayDecideShot5Up = new KActionSet();
        tipStayDecideShot5Up.setName("tipStayDecideShot5Up");

        ShootAllAction tipStayShot5A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        tipStayShot5A.setName("tipStayShot5A");
        tipStayShot5A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        tipStayShot5A.setShootTimeMs(1020);
        tipStayDecideShot5Up.addAction(tipStayShot5A);
        return tipStayDecideShot5Up;
    }

    private KActionSet buildTipStayDecideShot5Down() {
        KActionSet tipStayDecideShot5Down = new KActionSet();
        tipStayDecideShot5Down.setName("tipStayDecideShot5Down");

        FollowPathAction goToTipStayShot5B = new FollowPathAction(follower);
        goToTipStayShot5B.setName("goToTipStayShot5B");
        goToTipStayShot5B.addPoint(573, 2983, 90);
        goToTipStayShot5B.addPoint(720, 1177, 90);
        goToTipStayShot5B.addPoint(1191, 487, 90);
        goToTipStayShot5B.setTimeoutMs(5000);
        tipStayDecideShot5Down.addAction(goToTipStayShot5B);

        KServoAutoAction liftTipStayShot5B = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftTipStayShot5B.setName("liftTipStayShot5B");
        tipStayDecideShot5Down.addAction(liftTipStayShot5B);

        ShootAllAction tipStayShot5B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        tipStayShot5B.setName("tipStayShot5B");
        tipStayShot5B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        tipStayShot5B.setShootTimeMs(1020);
        tipStayShot5B.setDependentActions(goToTipStayShot5B, liftTipStayShot5B);
        tipStayDecideShot5Down.addAction(tipStayShot5B);
        return tipStayDecideShot5Down;
    }

    private KActionSet buildTipDecideShot4Down() {
        KActionSet tipDecideShot4Down = new KActionSet();
        tipDecideShot4Down.setName("tipDecideShot4Down");

        FollowPathAction goToTipTipShot4A = new FollowPathAction(follower);
        goToTipTipShot4A.setName("goToTipTipShot4A");
        goToTipTipShot4A.addPoint(787, 3300, 90);
        goToTipTipShot4A.setTimeoutMs(5000);
        tipDecideShot4Down.addAction(goToTipTipShot4A);

        KServoAutoAction liftTipTipShot4A = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftTipTipShot4A.setName("liftTipTipShot4A");
        tipDecideShot4Down.addAction(liftTipTipShot4A);

        ShootAllAction tipTipShot4A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        tipTipShot4A.setName("tipTipShot4A");
        tipTipShot4A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        tipTipShot4A.setShootTimeMs(1020);
        tipTipShot4A.setDependentActions(goToTipTipShot4A, liftTipTipShot4A);
        tipDecideShot4Down.addAction(tipTipShot4A);

        KActionSet tipTipFlower2 = newFlowerPickup(new Position(482, 2492, Math.toRadians(0)), new Position(532, 2392, Math.toRadians(0)), 800, true, newFlowerPushIn());
        tipTipFlower2.setName("tipTipFlower2");
        tipTipFlower2.setDependentActions(tipTipShot4A);
        tipDecideShot4Down.addAction(tipTipFlower2);

        FollowPathAction goToTipTipShot5A = new FollowPathAction(follower);
        goToTipTipShot5A.setName("goToTipTipShot5A");
        goToTipTipShot5A.setPath(robot -> Path.from(robot)
                .bezierTo(Heading.linearTo(Math.toRadians(-90)),
                        KalipsoFrame.toPedro(975.6, 2589.1, 0).position(),
                        KalipsoFrame.toPedro(787, 3300, 0).position()));
        goToTipTipShot5A.setTimeoutMs(5000);
        goToTipTipShot5A.setDependentActions(tipTipFlower2);
        tipDecideShot4Down.addAction(goToTipTipShot5A);

        KServoAutoAction liftTipTipShot5A = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftTipTipShot5A.setName("liftTipTipShot5A");
        liftTipTipShot5A.setDependentActions(tipTipFlower2);
        tipDecideShot4Down.addAction(liftTipTipShot5A);

        ShootAllAction tipTipShot5A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        tipTipShot5A.setName("tipTipShot5A");
        tipTipShot5A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        tipTipShot5A.setShootTimeMs(1020);
        tipTipShot5A.setDependentActions(goToTipTipShot5A, liftTipTipShot5A);
        tipDecideShot4Down.addAction(tipTipShot5A);
        return tipDecideShot4Down;
    }

    private KActionSet buildDecideShot2Down() {
        KActionSet decideShot2Down = new KActionSet();
        decideShot2Down.setName("decideShot2Down");

        FollowPathAction goToMissShot2A = new FollowPathAction(follower);
        goToMissShot2A.setName("goToMissShot2A");
        goToMissShot2A.addPoint(809, 1037, 90);
        goToMissShot2A.addPoint(787, 3300, 90);
        goToMissShot2A.setTimeoutMs(5000);
        decideShot2Down.addAction(goToMissShot2A);

        KServoAutoAction liftMissShot2A = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissShot2A.setName("liftMissShot2A");
        decideShot2Down.addAction(liftMissShot2A);

        ShootAllAction missShot2A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missShot2A.setName("missShot2A");
        missShot2A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        missShot2A.setShootTimeMs(1020);
        missShot2A.setDependentActions(goToMissShot2A, liftMissShot2A);
        decideShot2Down.addAction(missShot2A);

        MoveStraightPIDAction missFlower2Parked = newFlowerPushIn();
        KActionSet missFlower2 = newFlowerPickup(new Position(482, 2492, Math.toRadians(0)), new Position(532, 2392, Math.toRadians(0)), 800, true, missFlower2Parked);
        missFlower2.setName("missFlower2");
        missFlower2.setDependentActions(missShot2A);
        decideShot2Down.addAction(missFlower2);

        CheckHiveStateAction checkMissFlower2 = CheckHiveStateAction.untilKnown(Cell.A, 2000).setKnownEndsOnTip(false);
        checkMissFlower2.setName("checkMissFlower2");
        checkMissFlower2.setDependentActions(missFlower2Parked);
        decideShot2Down.addAction(checkMissFlower2);

        PickByHiveAction missDecideShot3 = new PickByHiveAction(Cell.A, buildMissDecideShot3Up(), buildMissDecideShot3Down());
        missDecideShot3.setName("missDecideShot3");
        missDecideShot3.setDependentActions(checkMissFlower2, missFlower2);
        decideShot2Down.addAction(missDecideShot3);
        return decideShot2Down;
    }

    private KActionSet buildMissDecideShot3Up() {
        KActionSet missDecideShot3Up = new KActionSet();
        missDecideShot3Up.setName("missDecideShot3Up");

        FollowPathAction goToMissMissShot3A = new FollowPathAction(follower);
        goToMissMissShot3A.setName("goToMissMissShot3A");
        goToMissMissShot3A.addPoint(500, 2400, 0);
        goToMissMissShot3A.addPoint(787, 3300, 90);
        goToMissMissShot3A.setTimeoutMs(5000);
        missDecideShot3Up.addAction(goToMissMissShot3A);

        KServoAutoAction liftMissMissShot3A = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissMissShot3A.setName("liftMissMissShot3A");
        missDecideShot3Up.addAction(liftMissMissShot3A);

        ShootAllAction missMissShot3A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missMissShot3A.setName("missMissShot3A");
        missMissShot3A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        missMissShot3A.setShootTimeMs(1020);
        missMissShot3A.setDependentActions(goToMissMissShot3A, liftMissMissShot3A);
        missDecideShot3Up.addAction(missMissShot3A);

        KServoAutoAction liftMissMissAllianceBalls = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissMissAllianceBalls.setName("liftMissMissAllianceBalls");
        liftMissMissAllianceBalls.setDependentActions(missMissShot3A);
        missDecideShot3Up.addAction(liftMissMissAllianceBalls);

        IntakeFullAction intakeMissMissAllianceBalls = new IntakeFullAction(stopper, intake, 1_000_000, IntakeConfig.intakePower);
        intakeMissMissAllianceBalls.setName("intakeMissMissAllianceBalls");
        intakeMissMissAllianceBalls.setDependentActions(missMissShot3A);
        missDecideShot3Up.addAction(intakeMissMissAllianceBalls);

        FollowPathAction goToMissMissAllianceBalls = new FollowPathAction(follower);
        goToMissMissAllianceBalls.setName("goToMissMissAllianceBalls");
        goToMissMissAllianceBalls.addPoint(309, 1272, 180);
        goToMissMissAllianceBalls.setTimeoutMs(5000);
        goToMissMissAllianceBalls.setDependentActions(missMissShot3A);
        missDecideShot3Up.addAction(goToMissMissAllianceBalls);

        WaitAction waitMissMissAllianceBalls = new WaitAction(500);
        waitMissMissAllianceBalls.setName("waitMissMissAllianceBalls");
        waitMissMissAllianceBalls.setDependentActions(goToMissMissAllianceBalls);
        missDecideShot3Up.addAction(waitMissMissAllianceBalls);

        IntakeStop intakeMissMissAllianceBallsStop = new IntakeStop(intakeMissMissAllianceBalls);
        intakeMissMissAllianceBallsStop.setName("intakeMissMissAllianceBallsStop");
        intakeMissMissAllianceBallsStop.setDependentActions(waitMissMissAllianceBalls);
        missDecideShot3Up.addAction(intakeMissMissAllianceBallsStop);

        FollowPathAction goToMissMissShot4B = new FollowPathAction(follower);
        goToMissMissShot4B.setName("goToMissMissShot4B");
        goToMissMissShot4B.addPoint(1191, 487, 90);
        goToMissMissShot4B.setTimeoutMs(5000);
        goToMissMissShot4B.setDependentActions(waitMissMissAllianceBalls);
        missDecideShot3Up.addAction(goToMissMissShot4B);

        KServoAutoAction liftMissMissShot4B = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissMissShot4B.setName("liftMissMissShot4B");
        liftMissMissShot4B.setDependentActions(waitMissMissAllianceBalls);
        missDecideShot3Up.addAction(liftMissMissShot4B);

        CheckHiveStateAction checkMissMissShot4B = CheckHiveStateAction.untilKnown(Cell.B, 2000).setKnownEndsOnTip(false);
        checkMissMissShot4B.setName("checkMissMissShot4B");
        checkMissMissShot4B.setDependentActions(goToMissMissShot4B, liftMissMissShot4B);
        missDecideShot3Up.addAction(checkMissMissShot4B);

        PickByHiveAction missMissDecideShot4 = new PickByHiveAction(Cell.B, buildMissMissDecideShot4Up(), buildMissMissDecideShot4Down());
        missMissDecideShot4.setName("missMissDecideShot4");
        missMissDecideShot4.setDependentActions(checkMissMissShot4B);
        missDecideShot3Up.addAction(missMissDecideShot4);
        return missDecideShot3Up;
    }

    private KActionSet buildMissMissDecideShot4Up() {
        KActionSet missMissDecideShot4Up = new KActionSet();
        missMissDecideShot4Up.setName("missMissDecideShot4Up");

        ShootAllAction missMissTipShot4B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missMissTipShot4B.setName("missMissTipShot4B");
        missMissTipShot4B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        missMissTipShot4B.setShootTimeMs(1020);
        missMissDecideShot4Up.addAction(missMissTipShot4B);

        KActionSet missMissTipFlower1 = newFlowerPickup(new Position(1209.27, 660.39, Math.toRadians(90)), new Position(1209.27, 610.39, Math.toRadians(90)), 800, true, newFlowerPushIn());
        missMissTipFlower1.setName("missMissTipFlower1");
        missMissTipFlower1.setDependentActions(missMissTipShot4B);
        missMissDecideShot4Up.addAction(missMissTipFlower1);

        ShootAllAction missMissTipShot5B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missMissTipShot5B.setName("missMissTipShot5B");
        missMissTipShot5B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        missMissTipShot5B.setShootTimeMs(1020);
        missMissTipShot5B.setDependentActions(missMissTipFlower1);
        missMissDecideShot4Up.addAction(missMissTipShot5B);
        return missMissDecideShot4Up;
    }

    private KActionSet buildMissMissDecideShot4Down() {
        KActionSet missMissDecideShot4Down = new KActionSet();
        missMissDecideShot4Down.setName("missMissDecideShot4Down");

        FollowPathAction goToMissMissMissShot4A = new FollowPathAction(follower);
        goToMissMissMissShot4A.setName("goToMissMissMissShot4A");
        goToMissMissMissShot4A.addPoint(809, 1037, 90);
        goToMissMissMissShot4A.addPoint(787, 3300, 90);
        goToMissMissMissShot4A.setTimeoutMs(5000);
        missMissDecideShot4Down.addAction(goToMissMissMissShot4A);

        KServoAutoAction liftMissMissMissShot4A = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissMissMissShot4A.setName("liftMissMissMissShot4A");
        missMissDecideShot4Down.addAction(liftMissMissMissShot4A);

        ShootAllAction missMissMissShot4A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missMissMissShot4A.setName("missMissMissShot4A");
        missMissMissShot4A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        missMissMissShot4A.setShootTimeMs(1020);
        missMissMissShot4A.setDependentActions(goToMissMissMissShot4A, liftMissMissMissShot4A);
        missMissDecideShot4Down.addAction(missMissMissShot4A);

        KActionSet missMissMissFlower1 = newFlowerPickup(new Position(809, 1037, Math.toRadians(90)), new Position(1209.27, 610.39, Math.toRadians(90)), 800, true, newFlowerPushIn());
        missMissMissFlower1.setName("missMissMissFlower1");
        missMissMissFlower1.setDependentActions(missMissMissShot4A);
        missMissDecideShot4Down.addAction(missMissMissFlower1);

        CheckHiveStateAction checkMissMissMissShot5B = CheckHiveStateAction.untilKnown(Cell.B, 2000).setKnownEndsOnTip(false);
        checkMissMissMissShot5B.setName("checkMissMissMissShot5B");
        checkMissMissMissShot5B.setDependentActions(missMissMissFlower1);
        missMissDecideShot4Down.addAction(checkMissMissMissShot5B);

        PickByHiveAction missMissMissDecideShot5 = new PickByHiveAction(Cell.B, buildMissMissMissDecideShot5Up(), buildMissMissMissDecideShot5Down());
        missMissMissDecideShot5.setName("missMissMissDecideShot5");
        missMissMissDecideShot5.setDependentActions(checkMissMissMissShot5B);
        missMissDecideShot4Down.addAction(missMissMissDecideShot5);
        return missMissDecideShot4Down;
    }

    private KActionSet buildMissMissMissDecideShot5Up() {
        KActionSet missMissMissDecideShot5Up = new KActionSet();
        missMissMissDecideShot5Up.setName("missMissMissDecideShot5Up");

        ShootAllAction missMissMissShot5B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missMissMissShot5B.setName("missMissMissShot5B");
        missMissMissShot5B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        missMissMissShot5B.setShootTimeMs(1020);
        missMissMissDecideShot5Up.addAction(missMissMissShot5B);
        return missMissMissDecideShot5Up;
    }

    private KActionSet buildMissMissMissDecideShot5Down() {
        KActionSet missMissMissDecideShot5Down = new KActionSet();
        missMissMissDecideShot5Down.setName("missMissMissDecideShot5Down");

        FollowPathAction goToMissMissMissShot5A = new FollowPathAction(follower);
        goToMissMissMissShot5A.setName("goToMissMissMissShot5A");
        goToMissMissMissShot5A.addPoint(809, 1037, 90);
        goToMissMissMissShot5A.addPoint(787, 3300, 90);
        goToMissMissMissShot5A.setTimeoutMs(5000);
        missMissMissDecideShot5Down.addAction(goToMissMissMissShot5A);

        KServoAutoAction liftMissMissMissShot5A = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissMissMissShot5A.setName("liftMissMissMissShot5A");
        missMissMissDecideShot5Down.addAction(liftMissMissMissShot5A);

        ShootAllAction missMissMissShot5A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missMissMissShot5A.setName("missMissMissShot5A");
        missMissMissShot5A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        missMissMissShot5A.setShootTimeMs(1020);
        missMissMissShot5A.setDependentActions(goToMissMissMissShot5A, liftMissMissMissShot5A);
        missMissMissDecideShot5Down.addAction(missMissMissShot5A);
        return missMissMissDecideShot5Down;
    }

    private KActionSet buildMissDecideShot3Down() {
        KActionSet missDecideShot3Down = new KActionSet();
        missDecideShot3Down.setName("missDecideShot3Down");

        FollowPathAction goToMissTipShot3B = new FollowPathAction(follower);
        goToMissTipShot3B.setName("goToMissTipShot3B");
        goToMissTipShot3B.addPoint(500, 2400, 0);
        goToMissTipShot3B.addPoint(437, 2060, 110);
        goToMissTipShot3B.addPoint(1191, 487, 90);
        goToMissTipShot3B.setTimeoutMs(5000);
        missDecideShot3Down.addAction(goToMissTipShot3B);

        KServoAutoAction liftMissTipShot3B = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissTipShot3B.setName("liftMissTipShot3B");
        missDecideShot3Down.addAction(liftMissTipShot3B);

        ShootAllAction missTipShot3B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missTipShot3B.setName("missTipShot3B");
        missTipShot3B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        missTipShot3B.setShootTimeMs(1020);
        missTipShot3B.setDependentActions(goToMissTipShot3B, liftMissTipShot3B);
        missDecideShot3Down.addAction(missTipShot3B);

        KActionSet missTipFlower1 = newFlowerPickup(new Position(1209.27, 660.39, Math.toRadians(90)), new Position(1209.27, 610.39, Math.toRadians(90)), 800, true, newFlowerPushIn());
        missTipFlower1.setName("missTipFlower1");
        missTipFlower1.setDependentActions(missTipShot3B);
        missDecideShot3Down.addAction(missTipFlower1);

        ShootAllAction missTipShot4B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missTipShot4B.setName("missTipShot4B");
        missTipShot4B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        missTipShot4B.setShootTimeMs(1020);
        missTipShot4B.setDependentActions(missTipFlower1);
        missDecideShot3Down.addAction(missTipShot4B);

        KServoAutoAction liftMissTipAllianceBalls = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissTipAllianceBalls.setName("liftMissTipAllianceBalls");
        liftMissTipAllianceBalls.setDependentActions(missTipShot4B);
        missDecideShot3Down.addAction(liftMissTipAllianceBalls);

        IntakeFullAction intakeMissTipAllianceBalls = new IntakeFullAction(stopper, intake, 1_000_000, IntakeConfig.intakePower);
        intakeMissTipAllianceBalls.setName("intakeMissTipAllianceBalls");
        intakeMissTipAllianceBalls.setDependentActions(missTipShot4B);
        missDecideShot3Down.addAction(intakeMissTipAllianceBalls);

        FollowPathAction goToMissTipAllianceBalls = new FollowPathAction(follower);
        goToMissTipAllianceBalls.setName("goToMissTipAllianceBalls");
        goToMissTipAllianceBalls.addPoint(309, 1272, 180);
        goToMissTipAllianceBalls.setTimeoutMs(5000);
        goToMissTipAllianceBalls.setDependentActions(missTipShot4B);
        missDecideShot3Down.addAction(goToMissTipAllianceBalls);

        WaitAction waitMissTipAllianceBalls = new WaitAction(500);
        waitMissTipAllianceBalls.setName("waitMissTipAllianceBalls");
        waitMissTipAllianceBalls.setDependentActions(goToMissTipAllianceBalls);
        missDecideShot3Down.addAction(waitMissTipAllianceBalls);

        IntakeStop intakeMissTipAllianceBallsStop = new IntakeStop(intakeMissTipAllianceBalls);
        intakeMissTipAllianceBallsStop.setName("intakeMissTipAllianceBallsStop");
        intakeMissTipAllianceBallsStop.setDependentActions(waitMissTipAllianceBalls);
        missDecideShot3Down.addAction(intakeMissTipAllianceBallsStop);

        FollowPathAction goToMissTipShot5 = new FollowPathAction(follower);
        goToMissTipShot5.setName("goToMissTipShot5");
        goToMissTipShot5.addPoint(787, 3300, 90);
        goToMissTipShot5.setTimeoutMs(5000);
        goToMissTipShot5.setDependentActions(waitMissTipAllianceBalls);
        missDecideShot3Down.addAction(goToMissTipShot5);

        KServoAutoAction liftMissTipShot5 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissTipShot5.setName("liftMissTipShot5");
        liftMissTipShot5.setDependentActions(waitMissTipAllianceBalls);
        missDecideShot3Down.addAction(liftMissTipShot5);

        CheckHiveStateAction checkMissTipShot5A = CheckHiveStateAction.untilKnown(Cell.A, 2000).setKnownEndsOnTip(false);
        checkMissTipShot5A.setName("checkMissTipShot5A");
        checkMissTipShot5A.setDependentActions(goToMissTipShot5, liftMissTipShot5);
        missDecideShot3Down.addAction(checkMissTipShot5A);

        PickByHiveAction missTipDecideShot5 = new PickByHiveAction(Cell.A, buildMissTipDecideShot5Up(), buildMissTipDecideShot5Down());
        missTipDecideShot5.setName("missTipDecideShot5");
        missTipDecideShot5.setDependentActions(checkMissTipShot5A);
        missDecideShot3Down.addAction(missTipDecideShot5);
        return missDecideShot3Down;
    }

    private KActionSet buildMissTipDecideShot5Up() {
        KActionSet missTipDecideShot5Up = new KActionSet();
        missTipDecideShot5Up.setName("missTipDecideShot5Up");

        ShootAllAction missTipShot5A = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missTipShot5A.setName("missTipShot5A");
        missTipShot5A.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        missTipShot5A.setShootTimeMs(1020);
        missTipDecideShot5Up.addAction(missTipShot5A);
        return missTipDecideShot5Up;
    }

    private KActionSet buildMissTipDecideShot5Down() {
        KActionSet missTipDecideShot5Down = new KActionSet();
        missTipDecideShot5Down.setName("missTipDecideShot5Down");

        FollowPathAction goToMissTipShot5B = new FollowPathAction(follower);
        goToMissTipShot5B.setName("goToMissTipShot5B");
        goToMissTipShot5B.addPoint(573, 2983, 90);
        goToMissTipShot5B.addPoint(720, 1177, 90);
        goToMissTipShot5B.addPoint(1191, 487, 90);
        goToMissTipShot5B.setTimeoutMs(5000);
        missTipDecideShot5Down.addAction(goToMissTipShot5B);

        KServoAutoAction liftMissTipShot5B = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS, 1000, 0);
        liftMissTipShot5B.setName("liftMissTipShot5B");
        missTipDecideShot5Down.addAction(liftMissTipShot5B);

        ShootAllAction missTipShot5B = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        missTipShot5B.setName("missTipShot5B");
        missTipShot5B.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        missTipShot5B.setShootTimeMs(1020);
        missTipShot5B.setDependentActions(goToMissTipShot5B, liftMissTipShot5B);
        missTipDecideShot5Down.addAction(missTipShot5B);
        return missTipDecideShot5Down;
    }

    /** Aim the turret at the target from the start pose during init, so the first shot doesn't wait on the turret. */
    @Override
    protected void initLoop() {
        turretAutoAlign.updateCheckDone();
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
        SharedData.stopHiveLook(); // a wait cut off by the park must not leave vision reading "no tags" as "down"
        KLog.d("ThreeTipSoloAuto", "stopped shooter, intake and turret before parking");
    }
}
