package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.PickBySideAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.CheckHiveThenShootAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;

/**
 * ShootSecondAuto, but every shot after the preload first checks the Hive (CheckHiveThenShootAction):
 * look at the near Cell (in place, or from the check spot under it); near Cell up -> shoot it (in place, or from the
 * near wall); otherwise cross under the Hive, wait out any swing, and shoot the far Cell from the far wall.
 * Same intake trips as ShootSecondAuto. Moves keep the robot's heading except the cross (see CheckHiveThenShootAction).
 *
 * Assumes the alliance partner shoots first and tips Cell A, so Cell B is up for the preload (no check).
 * A check can end at either wall, so every move after one is built from both walls (PickBySideAction).
 */
@Autonomous
public class ShootSecondCheckAuto extends KOpMode {
    KActionSet auto;
    public DriveTrain driveTrain;
    Shooter shooter = null;
    Intake intake = null;
    Stopper stopper = null;
    Turret turret = null;
    FlowerMech flowerMech = null;
    TurretAutoAlign turretAutoAlign = null;
    BallVision ballVision = null;

    final double flowerIntakeMS = 2500;            // TODO-measure: longest the intake runs on a flower trip (it also stops once backed out)
    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE; // or COLOR_BLOB (tune its HSV first)
    public static final Position ROBOT_START_POS = ShootSecondAuto.ROBOT_START_POS;
    final Point PARK_POINT = new Point(275, 775);
    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true; // the checks need it; with it off every check falls back to the last known state
    final double FORCE_PARK_MS_LEFT = 3000;   // TODO-check: enough time to drive to PARK_POINT from anywhere?
    /** Partner shoots first and tips Cell A: Cell B is up when we start. */
    static final Cell UP_AT_START = Cell.B;

    // ===================== PRESET PATHS (tune these) =====================
    // Cell A is always checked (and shot) at the garden; Cell B from where flower 1 ends.
    // Keep clear of the partner, which may sit at (1479, 3286) or (865, 3294).
    private static Position p(double x, double y, double headingDeg) {
        return CheckHiveThenShootAction.deg(x, y, headingDeg);
    }
    private static final Position[] NONE = {}; // look in place

    /** Cell A check spot: look at Cell A and shoot it from here. */
    static final Position GARDEN_CHECK = p(260, 3150, 100);
    /** End of the garden sweep. */
    static final Position GARDEN_END = p(200, 3300, 95);

    // Trip 1: looks in place after flower 1 (Cell B). If Cell B is down: up the lane to the garden check spot.
    static final Position[] TRIP1_TO_LOOK = NONE;
    static final Position[] TRIP1_CROSS = {p(1500, 900, 270), p(1500, 2650, 270), p(260, 2800, 105), GARDEN_CHECK};

    // Trip 2 garden sweep, from where trip 1 shot: the B side (shot Cell B) or the garden check spot (shot Cell A).
    static final Position[] TRIP2_GARDEN_FROM_B = {p(1500, 900, 90), p(1500, 2650, 90), p(260, 2650, 105), p(260, 2800, 105), GARDEN_END};
    static final Position[] TRIP2_GARDEN_FROM_A = {GARDEN_END};

    // Trip 2: looks in place at the end of the sweep (Cell A). If Cell A is down: back down the lane to the B side.
    static final Position[] TRIP2_TO_LOOK = NONE;
    static final Position[] TRIP2_CROSS = {p(260, 2800, 105), p(1500, 2650, 270), p(1500, 700, 270)};

    // Trip 3: from flower 2 to the garden check spot (Cell A). If Cell A is down: down the lane to the B side.
    static final Position[] TRIP3_TO_LOOK = {p(260, 2800, 105), GARDEN_CHECK};
    static final Position[] TRIP3_CROSS = {p(260, 2800, 105), p(1500, 2650, 270), p(1500, 700, 270)};
    // (After a cross to the B side the robot shoots from the B wall spot, CheckHiveThenShootAction.wallSpot.)
    // =======================================================================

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
        auto.setName("shootSecondCheckAuto");
        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret);
        SharedData.resetHiveState(); // statics outlive an OpMode: never start with the last match's up Cell
        if (USE_LIMELIGHT) startAprilTagDetection(turret);

        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, ballDetector, false);
    }

    /** After every flower: drive this far forward out of it (6 in), then raise the Flower arm. TODO-measure */
    static final double FLOWER_EXIT_MM = 6 * 25.4;

    /**
     * Where the robot is after a flower trip: FullFlowerAction pushes PUSH_IN_MM back, then (exited = true)
     * exitAndRaise drives FLOWER_EXIT_MM out again.
     */
    private static Position flowerEnd(Position flowerIntake, boolean exited) {
        double h = flowerIntake.getTheta();
        double back = FullFlowerAction.PUSH_IN_MM - (exited ? FLOWER_EXIT_MM : 0);
        return new Position(flowerIntake.getX() - back * Math.cos(h), flowerIntake.getY() - back * Math.sin(h), h);
    }

    /**
     * Out of the flower (forward: the flower is behind the robot), then the Flower arm all the way up, so neither
     * catches the flower or anything else on the next drive. Returns the raise: the next move waits on it.
     */
    private Action exitAndRaise(String name, Action flowerTrip) {
        MoveStraightPIDAction exit = new MoveStraightPIDAction(driveTrain, FLOWER_EXIT_MM);
        exit.setTimeoutMS(900); // TODO-measure
        exit.setName(name + "Exit");
        exit.setDependentActions(flowerTrip);
        auto.addAction(exit);

        KServoAutoAction raise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        raise.setName(name + "Raise");
        raise.setDependentActions(exit);
        auto.addAction(raise);
        return raise;
    }

    private CheckHiveThenShootAction checkThenShoot(String name, Cell nearCell, Position startPose, Position[] toLook,
                                                    Position[] cross, CheckHiveThenShootAction.HiveMemory memory, ShooterRun shooterRun) {
        return new CheckHiveThenShootAction(name, nearCell, startPose, toLook, cross, memory, driveTrain, turret, stopper,
                intake, shooter, shooterRun, turretAutoAlign);
    }

    private static void addPoints(IPurePursuitAction path, Position[] points) {
        for (Position point : points) path.addPosition(point.getX(), point.getY(), Math.toDegrees(point.getTheta()));
    }

    private FullFlowerAction flowerTrip(String name, Position intakePos, Position exitPos, Position planStart) {
        FullFlowerAction trip = new FullFlowerAction(stopper, intake, flowerIntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, intakePos, exitPos);
        trip.setName(name);
        trip.getGoToFlower().setPlanStartPosition(planStart);
        return trip;
    }

    private IPurePursuitAction park(String name, Position planStart) {
        IPurePursuitAction park = new AdaptivePurePursuitAction(driveTrain);
        park.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        park.setName(name);
        park.setPlanStartPosition(planStart);
        park.addPosition(PARK_POINT.getX(), PARK_POINT.getY(), 180); // TODO-check: park heading
        return park;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        CheckHiveThenShootAction.HiveMemory hive = new CheckHiveThenShootAction.HiveMemory(UP_AT_START);

        //============================TRIP 0: preload into Cell B, no check==========================
        WaitAction delayBeforeStart = new WaitAction(5000);
        delayBeforeStart.setName("delayBeforeStart");
        auto.addAction(delayBeforeStart);

        ShooterRun shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_2, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions();
        auto.addAction(shooterRun);

        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(new Point(ShooterConfig.TARGET_POINT_2.getX(), ShooterConfig.TARGET_POINT_2.getY() - 50)); // Cell B
        trip0Shoot.setDependentActions(delayBeforeStart);
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        auto.addAction(trip0Shoot);
//
//        IntakeModuleLower intakeModuleLowerFront = new IntakeModuleLower(intake.getModule(IntakeSide.FRONT));
//        intakeModuleLowerFront.setName("intakeModuleLowerFront");
//        intakeModuleLowerFront.setDependentActions(delayBeforeStart);
//        auto.addAction(intakeModuleLowerFront);
//
//        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
//        intakeModuleLowerBack.setName("intakeModuleLowerBack");
//        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
//        auto.addAction(intakeModuleLowerBack);
//
//        //============================TRIP 1: flower 1, check from the Cell B end==========================
//        KServoAutoAction flowerLowerTrip1 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
//        flowerLowerTrip1.setName("flowerLowerTrip1");
//        flowerLowerTrip1.setDependentActions(trip0Shoot);
//        auto.addAction(flowerLowerTrip1);
//
//        FullFlowerAction trip1FlowerIntake = flowerTrip("trip1FlowerIntake", ShootSecondAuto.FLOWER_INTAKE_POSITION_1,
//                ShootSecondAuto.FLOWER_EXIT_POSITION_1, ROBOT_START_POS);
//        trip1FlowerIntake.setDependentActions(trip0Shoot);
//        auto.addAction(trip1FlowerIntake);
//        // No drive out of flower 1 and no raise here: the robot checks (and, Cell B up, shoots) right where
//        // FullFlowerAction leaves it. flowerRaiseTrip2 raises the arm once the robot is on its way to the garden.
//
//        CheckHiveThenShootAction trip1Check = checkThenShoot("trip1Check", Cell.B,
//                flowerEnd(ShootSecondAuto.FLOWER_INTAKE_POSITION_1, false), TRIP1_TO_LOOK, TRIP1_CROSS, hive, shooterRun);
//        trip1Check.setDependentActions(trip1FlowerIntake);
//        auto.addAction(trip1Check);
//
//        //============================TRIP 2: garden, check from the Cell A end==========================
//        WaitAction waitBeforeRaise = new WaitAction(1200);
//        waitBeforeRaise.setName("waitBeforeRaise");
//        waitBeforeRaise.setDependentActions(trip1Check);
//        auto.addAction(waitBeforeRaise);
//
//        KServoAutoAction flowerRaiseTrip2 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
//        flowerRaiseTrip2.setName("flowerRaiseTrip2");
//        flowerRaiseTrip2.setDependentActions(waitBeforeRaise);
//        auto.addAction(flowerRaiseTrip2);
//
//        // Trip 1 ended on the Cell B side (shot Cell B) or at the garden check spot (crossed, shot Cell A).
//        IPurePursuitAction gardenFromB = new AdaptivePurePursuitAction(driveTrain);
//        gardenFromB.setMaxTimeOutMS(11000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
//        gardenFromB.setName("trip2GardenFromB");
//        gardenFromB.setPlanStartPosition(trip1Check.getNearEndPose());
//        addPoints(gardenFromB, TRIP2_GARDEN_FROM_B);
//        IPurePursuitAction gardenFromA = new AdaptivePurePursuitAction(driveTrain);
//        gardenFromA.setMaxTimeOutMS(5000); // TODO-measure
//        gardenFromA.setName("trip2GardenFromA");
//        gardenFromA.setPlanStartPosition(trip1Check.getFarEndPose());
//        addPoints(gardenFromA, TRIP2_GARDEN_FROM_A);
//
//        PickBySideAction trip2GoToGarden = new PickBySideAction(gardenFromB, gardenFromA);
//        trip2GoToGarden.setName("trip2GoToGarden");
//        trip2GoToGarden.setDependentActions(trip1Check);
//        auto.addAction(trip2GoToGarden);
//
//        MoveStraightPIDAction moveStraightToIntake = new MoveStraightPIDAction(driveTrain, 150); // negative = backward: at 90 deg the flower is behind the robot (lower y)
//        moveStraightToIntake.setTimeoutMS(900);
//        moveStraightToIntake.setName("moveStraightToIntake");
//        moveStraightToIntake.setDependentActions(trip2GoToGarden);
//        auto.addAction(moveStraightToIntake);
//
//        IntakeFullAction trip2IntakeFullAction = new IntakeFullAction(stopper, intake, 1_000_000, IntakeConfig.intakePower);
//        trip2IntakeFullAction.setName("trip2IntakeFullAction");
//        trip2IntakeFullAction.setDependentActions(trip1Check);
//        auto.addAction(trip2IntakeFullAction);
//
//        IntakeStop trip2StopIntake = new IntakeStop(trip2IntakeFullAction);
//        trip2StopIntake.setName("trip2StopIntake");
//        trip2StopIntake.setDependentActions(trip2GoToGarden);
//        auto.addAction(trip2StopIntake);
//
//        CheckHiveThenShootAction trip2Check = checkThenShoot("trip2Check", Cell.A, GARDEN_END, TRIP2_TO_LOOK, TRIP2_CROSS, hive, shooterRun);
//        trip2Check.setDependentActions(moveStraightToIntake);
//        auto.addAction(trip2Check);
//
//        //============================TRIP 3: flower 2, check from the Cell A end==========================
//        KServoAutoAction flowerLowerTrip3 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
//        flowerLowerTrip3.setName("flowerLowerTrip3");
//        flowerLowerTrip3.setDependentActions(trip2Check);
//        auto.addAction(flowerLowerTrip3);
//
//        FullFlowerAction flower2FromA = flowerTrip("trip3FlowerFromA", ShootSecondAuto.FLOWER_INTAKE_POSITION_2,
//                ShootSecondAuto.FLOWER_EXIT_POSITION_2, trip2Check.getNearEndPose()); // trip 2 ended on the Cell A side
//        FullFlowerAction flower2FromB = flowerTrip("trip3FlowerFromB", ShootSecondAuto.FLOWER_INTAKE_POSITION_2,
//                ShootSecondAuto.FLOWER_EXIT_POSITION_2, trip2Check.getFarEndPose());  // trip 2 crossed to the Cell B side
//        PickBySideAction trip3FlowerIntake = new PickBySideAction(flower2FromB, flower2FromA);
//        trip3FlowerIntake.setName("trip3FlowerIntake");
//        trip3FlowerIntake.setDependentActions(trip2Check);
//        auto.addAction(trip3FlowerIntake);
//        Action trip3FlowerOut = exitAndRaise("trip3Flower", trip3FlowerIntake);
//
//        CheckHiveThenShootAction trip3Check = checkThenShoot("trip3Check", Cell.A,
//                flowerEnd(ShootSecondAuto.FLOWER_INTAKE_POSITION_2, true), TRIP3_TO_LOOK, TRIP3_CROSS, hive, shooterRun);
//        trip3Check.setDependentActions(trip3FlowerOut);
//        auto.addAction(trip3Check);

        //============================PARK==========================
//        PickBySideAction trip4Park = new PickBySideAction(park("trip4ParkFromB", trip3Check.getFarEndPose()),
//                park("trip4ParkFromA", trip3Check.getNearEndPose())); // trip 3's near Cell is A
//        trip4Park.setName("trip4Park");
//        trip4Park.setDependentActions(trip3Check);
//        auto.addAction(trip4Park);

        IPurePursuitAction trip4Park = new AdaptivePurePursuitAction(driveTrain);
        trip4Park.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip4Park.setName("trip4Park");
        trip4Park.addPosition(PARK_POINT.getX(), PARK_POINT.getY(), 180); // TODO-check: park heading
        trip4Park.setDependentActions(trip0Shoot);
        auto.addAction(trip4Park);

        // FORCE PARK: with FORCE_PARK_MS_LEFT left in the match, drop everything and park (plans from wherever it is)
        IPurePursuitAction forcePark = new AdaptivePurePursuitAction(driveTrain);
        forcePark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        forcePark.setName("forcePark");
        forcePark.addPosition(PARK_POINT.getX(), PARK_POINT.getY(), 180); // TODO-check: park heading

        // Pick the start delay. Plan the paths meanwhile: if START is pressed here, a path left unplanned
        // gets planned during the match, and the robot sits still until it is done.
        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1, 5000);
        setAutoDelayAction.setName("setAutoDelayAction");
        while (!setAutoDelayAction.getIsDone() && opModeInInit()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            telemetry.addLine(AdaptivePurePursuitAction.precomputeStatus());
            addGoalStateTelemetry(); // test the goal-state tracking before the match starts
            setAutoDelayAction.updateCheckDone();
            initLoop();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        waitForStartPrecomputingPaths();
        ElapsedTime matchTimer = new ElapsedTime();   // starts when the match starts
        boolean forceParking = false;

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while its action is updated

            boolean timeToPark = matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            if (timeToPark && !forceParking) {
                forceParking = true;
                stopEverythingButDrive();
                KLog.d("shootSecondCheckAuto", "force park at " + matchTimer.milliseconds() + " ms");
            }

            if (forceParking) {
                forcePark.updateCheckDone();
            } else {
                auto.updateCheckDone();
            }
            KLog.d("Odometry", () -> "Position: " + SharedData.getOdometryWheelIMUPosition());
            addGoalStateTelemetry(); // up Cell changes also log as Vision_Limelight event=goalState; checks as Auto_HiveCheck
            telemetry.update();
        }
        shooter.stop();
        ballVision.close();
        cleanupRobot();
    }

    /** Aim the turret at the target from the start pose during init, so trip 0 shoots without waiting on the turret. */
    @Override
    protected void initLoop() {
        turretAutoAlign.updateCheckDone();
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
        KLog.d("shootSecondCheckAuto", "stopped shooter, intake and turret before parking");
    }
}
