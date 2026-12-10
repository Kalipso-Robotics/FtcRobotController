package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.PickBySideAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.PickByHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.WaitForHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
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
 * ShootSecondAuto, but every shot checks the Hive first. Vision and movement are separate:
 *   - vision (AprilTagDetectionAction, its own thread) keeps SharedData.getHiveUpCell() at its best answer;
 *   - WaitForHiveAction waits until vision has looked (or times out), moving nothing;
 *   - PickByHiveAction reads SharedData and runs one of two plain action sets built here.
 * One check = wait (the turret, and the camera on it, already follows the near Cell) -> near Cell up ? shoot it : go
 * shoot the far Cell.
 *
 * Trip 0 waits for the partner to tip Cell A (Cell B up), or times out, then shoots Cell B.
 * A check can end at either end of the Hive, so every move after one is built from both (PickBySideAction).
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
    ShooterRun shooterRun = null;
    BallVision ballVision = null;

    final double flowerIntakeMS = 2500;            // TODO-measure: longest the intake runs on a flower trip (it also stops once backed out)
    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE; // or COLOR_BLOB (tune its HSV first)
    public static final Position ROBOT_START_POS = ShootSecondAuto.ROBOT_START_POS;
    final Point PARK_POINT = new Point(275, 775);
    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true; // the checks need it; with it off every check goes by the start assumption
    final double FORCE_PARK_MS_LEFT = 3000;   // TODO-check: enough time to drive to PARK_POINT from anywhere?

    // ===================== HIVE WAITS (tune these) =====================
    /** Longest trip 0 waits for the partner to tip Cell A before shooting Cell B anyway. TODO-measure */
    static final double TRIP0_WAIT_FOR_B_MS = 10000;
    /**
     * After vision sees the tip finish, wait this long before the trip 0 shot (skipped if the wait timed out).
     * "Tipping" clears only 300 ms after the last swinging frame (HIVE_WINDOW_MAX_AGE_MS), which can be mid-swing
     * if the tags drop out. TODO-measure: how long Cell B takes to stop swinging.
     */
    static final double TRIP0_AFTER_TIP_MS = 1000;
    /** Longest a check looks at the near Cell before deciding with vision's best answer. A seen tip decides at once. TODO-measure */
    static final double CHECK_LOOK_MS = 5000;
    /** Longest a shot after a check waits out a swing (and lets vision look) before shooting anyway. TODO-measure */
    static final double SETTLE_MS = 5000;

    // ===================== PRESET PATHS (tune these) =====================
    // Cell A is always checked (and shot) at the garden; Cell B from where flower 1 ends.
    // Keep clear of the partner, which may sit at (1479, 3286) or (865, 3294).
    private static Position p(double x, double y, double headingDeg) {
        return new Position(x, y, Math.toRadians(headingDeg));
    }
    private static final Position[] NONE = {}; // no drive: look / shoot in place

    /** Cell A check spot: look at Cell A and shoot it from here. */
    static final Position GARDEN_CHECK = p(260, 3150, 100);
    /** End of the garden sweep. */
    static final Position GARDEN_END = p(200, 3300, 95);
    /** Where the robot shoots Cell B after crossing to the B side. */
    static final Position B_WALL_SPOT = FieldConfig.wallSpotB(Math.toRadians(270));

    // Trip 1: looks in place after flower 1 (Cell B). Cell B down: shoot Cell A from right here (TRIP1_TO_A = NONE).
    // To cross to the garden instead, set TRIP1_TO_A = TRIP1_CROSS.
    static final Position[] TRIP1_CROSS = {p(1500, 900, 270), p(1500, 2650, 270), p(260, 2800, 105), GARDEN_CHECK};
    static final Position[] TRIP1_TO_A = NONE;

    // Trip 2 garden sweep, from where trip 1 shot: the B side (shot Cell B) or the garden check spot (crossed, shot Cell A).
    static final Position[] TRIP2_GARDEN_FROM_B = {p(1500, 900, 90), p(1500, 2650, 90), p(260, 2650, 105), p(260, 2800, 105), GARDEN_END};
    static final Position[] TRIP2_GARDEN_FROM_A = {GARDEN_END};

    // Trip 2: looks in place at the end of the sweep (Cell A). Cell A down: back down the lane to the B wall spot.
    static final Position[] TRIP2_CROSS = {p(260, 2800, 105), p(1500, 2650, 270), p(1500, 700, 270), B_WALL_SPOT};

    // Trip 3: from flower 2 to the garden check spot (Cell A). Cell A down: down the lane to the B wall spot.
    static final Position[] TRIP3_TO_LOOK = {p(260, 2800, 105), GARDEN_CHECK};
    static final Position[] TRIP3_CROSS = {p(260, 2800, 105), p(1500, 2650, 270), p(1500, 700, 270), B_WALL_SPOT};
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
        // Statics outlive an OpMode: never start with the last match's up Cell. The partner has not shot yet, so A is up.
        SharedData.resetHiveState(Cell.A);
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

    /** Last point of a drive, or where it started if there is no drive. */
    private static Position endOf(Position from, Position[] to) {
        return to.length == 0 ? from : to[to.length - 1];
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

    // ===================== CHECK BUILDING BLOCKS =====================

    private IPurePursuitAction path(String name, Position from, double timeoutMs, Position... to) {
        IPurePursuitAction path = new AdaptivePurePursuitAction(driveTrain);
        path.setName(name);
        path.setMaxTimeOutMS(timeoutMs); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        path.setPlanStartPosition(from);
        for (Position point : to) path.addPosition(point.getX(), point.getY(), Math.toDegrees(point.getTheta()));
        return path;
    }

    private ShootAllAction shoot(String name, Cell cell) {
        ShootAllAction shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shoot.setName(name);
        shoot.setTargetPoint(ShooterConfig.targetPoint(cell));
        return shoot;
    }

    /**
     * Optional drive, then wait out any swing (camera on lookCell, the Cell on the robot's end once there), then shoot
     * shootCell whatever vision says (no back and forth).
     */
    private KActionSet settleThenShoot(String name, Position from, Position[] to, Cell lookCell, Cell shootCell) {
        KActionSet set = new KActionSet();
        set.setName(name);

        Action arrived = null;
        if (to.length > 0) {
            IPurePursuitAction drive = path(name + "Drive", from, 8000, to);
            set.addAction(drive);
            arrived = drive;
        }

        WaitForHiveAction settle = WaitForHiveAction.untilSettled(lookCell, SETTLE_MS);
        settle.setName(name + "Settle");
        if (arrived != null) settle.setDependentActions(arrived);
        set.addAction(settle);

        ShootAllAction shoot = shoot(name + "Shoot", shootCell);
        shoot.setDependentActions(settle);
        set.addAction(shoot);
        return set;
    }

    /**
     * The "near Cell down" branch: shoot the far Cell.
     *   - to = NONE: from right here, once any swing is over (the camera still points at the near Cell).
     *   - otherwise: cross right away (even mid-swing), then on the far end, where the turret (camera) follows the far
     *     Cell by itself, wait out any swing and shoot.
     */
    private KActionSet goShootFar(String name, Cell nearCell, Cell farCell, Position from, Position[] to) {
        return settleThenShoot(name, from, to, to.length == 0 ? nearCell : farCell, farCell);
    }

    /**
     * One check: drive to the look spot (toLook, none = look in place), look until vision knows which Cell is up
     * (a tip counts: vision already says where it ends), then go at once: near Cell up = wait out any swing here and
     * shoot it; down = whenDown. Returns the pick: the next move waits on it.
     * The camera rides on the turret, which follows the Cell on the robot's end (SharedData.getTargetPoint(); a shot
     * puts it back on that afterwards), so at a look spot it already points at nearCell.
     */
    private PickByHiveAction check(String name, Cell nearCell, Action after, Position from, Position[] toLook, Action whenDown) {
        Action arrived = after;
        if (toLook.length > 0) {
            IPurePursuitAction drive = path(name + "ToLook", from, 5000, toLook);
            drive.setDependentActions(after);
            auto.addAction(drive);
            arrived = drive;
        }

        WaitForHiveAction look = WaitForHiveAction.untilKnown(nearCell, CHECK_LOOK_MS);
        look.setName(name + "Look");
        look.setDependentActions(arrived);
        auto.addAction(look);

        PickByHiveAction pick = new PickByHiveAction(nearCell,
                settleThenShoot(name + "Near", from, NONE, nearCell, nearCell), whenDown);
        pick.setName(name + "Pick");
        pick.setDependentActions(look);
        auto.addAction(pick);
        return pick;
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

        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_2, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions();
        auto.addAction(shooterRun);

        //============================TRIP 0: preload into Cell B, once the partner has tipped Cell A==========================
        WaitAction delayBeforeStart = new WaitAction(5000);
        delayBeforeStart.setName("delayBeforeStart");
        auto.addAction(delayBeforeStart);

        // The turret already points at Cell B from the start pose. Timed out = shoot B anyway.
        WaitForHiveAction trip0WaitForB = WaitForHiveAction.untilUp(Cell.B, TRIP0_WAIT_FOR_B_MS);
        trip0WaitForB.setName("trip0WaitForB");
        trip0WaitForB.setDependentActions(delayBeforeStart);
        auto.addAction(trip0WaitForB);

        // Let Cell B stop swinging. No tip seen (timed out) = nothing to wait out, shoot at once.
        WaitAction trip0AfterTip = new WaitAction(TRIP0_AFTER_TIP_MS) {
            @Override
            public void update() {
                if (!hasStarted && trip0WaitForB.timedOut()) setWaitTimeMS(0);
                super.update();
            }
        };
        trip0AfterTip.setName("trip0AfterTip");
        trip0AfterTip.setDependentActions(trip0WaitForB);
        auto.addAction(trip0AfterTip);

        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(new Point(ShooterConfig.TARGET_POINT_2.getX(), ShooterConfig.TARGET_POINT_2.getY() - 50)); // Cell B
        trip0Shoot.setDependentActions(trip0AfterTip);
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        auto.addAction(trip0Shoot);

        IntakeModuleLower intakeModuleLowerFront = new IntakeModuleLower(intake.getModule(IntakeSide.FRONT));
        intakeModuleLowerFront.setName("intakeModuleLowerFront");
        intakeModuleLowerFront.setDependentActions(delayBeforeStart);
        auto.addAction(intakeModuleLowerFront);

        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
        auto.addAction(intakeModuleLowerBack);

        //============================TRIP 1: flower 1, check Cell B from where the flower ends==========================
        KServoAutoAction flowerLowerTrip1 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        flowerLowerTrip1.setName("flowerLowerTrip1");
        flowerLowerTrip1.setDependentActions(trip0Shoot);
        auto.addAction(flowerLowerTrip1);

        FullFlowerAction trip1FlowerIntake = flowerTrip("trip1FlowerIntake", ShootSecondAuto.FLOWER_INTAKE_POSITION_1,
                ShootSecondAuto.FLOWER_EXIT_POSITION_1, ROBOT_START_POS);
        trip1FlowerIntake.setDependentActions(trip0Shoot);
        auto.addAction(trip1FlowerIntake);
        // No drive out of flower 1 and no raise here: the robot checks (and, Cell B up, shoots) right where
        // FullFlowerAction leaves it. flowerRaiseTrip2 raises the arm once the robot is on its way to the garden.

        Position trip1Start = flowerEnd(ShootSecondAuto.FLOWER_INTAKE_POSITION_1, false);
        PickByHiveAction trip1 = check("trip1", Cell.B, trip1FlowerIntake, trip1Start, NONE,
                goShootFar("trip1ToA", Cell.B, Cell.A, trip1Start, TRIP1_TO_A));
        Position trip1EndB = trip1Start;                        // shot Cell B in place
        Position trip1EndA = endOf(trip1Start, TRIP1_TO_A);     // shot Cell A (from here, or the garden if it crossed)

//        //============================TRIP 2: garden, check Cell A from the end of the sweep==========================
//        WaitAction waitBeforeRaise = new WaitAction(1200);
//        waitBeforeRaise.setName("waitBeforeRaise");
//        waitBeforeRaise.setDependentActions(trip1);
//        auto.addAction(waitBeforeRaise);
//
//        KServoAutoAction flowerRaiseTrip2 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
//        flowerRaiseTrip2.setName("flowerRaiseTrip2");
//        flowerRaiseTrip2.setDependentActions(waitBeforeRaise);
//        auto.addAction(flowerRaiseTrip2);
//
//        // Trip 1 ended on the Cell B side or (if it crossed) at the garden check spot. If TRIP1_TO_A is NONE both are low y.
//        PickBySideAction trip2GoToGarden = new PickBySideAction(
//                path("trip2GardenFromB", trip1EndB, 11000, TRIP2_GARDEN_FROM_B),
//                path("trip2GardenFromA", trip1EndA, 5000, TRIP2_GARDEN_FROM_A));
//        trip2GoToGarden.setName("trip2GoToGarden");
//        trip2GoToGarden.setDependentActions(trip1);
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
//        trip2IntakeFullAction.setDependentActions(trip1);
//        auto.addAction(trip2IntakeFullAction);
//
//        IntakeStop trip2StopIntake = new IntakeStop(trip2IntakeFullAction);
//        trip2StopIntake.setName("trip2StopIntake");
//        trip2StopIntake.setDependentActions(trip2GoToGarden);
//        auto.addAction(trip2StopIntake);
//
//        PickByHiveAction trip2 = check("trip2", Cell.A, moveStraightToIntake, GARDEN_END, NONE,
//                goShootFar("trip2ToB", Cell.A, Cell.B, GARDEN_END, TRIP2_CROSS));
//        Position trip2EndA = GARDEN_END;
//        Position trip2EndB = endOf(GARDEN_END, TRIP2_CROSS);
//
//        //============================TRIP 3: flower 2, check Cell A from the garden check spot==========================
//        KServoAutoAction flowerLowerTrip3 = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
//        flowerLowerTrip3.setName("flowerLowerTrip3");
//        flowerLowerTrip3.setDependentActions(trip2);
//        auto.addAction(flowerLowerTrip3);
//
//        PickBySideAction trip3FlowerIntake = new PickBySideAction(
//                flowerTrip("trip3FlowerFromB", ShootSecondAuto.FLOWER_INTAKE_POSITION_2, ShootSecondAuto.FLOWER_EXIT_POSITION_2, trip2EndB),
//                flowerTrip("trip3FlowerFromA", ShootSecondAuto.FLOWER_INTAKE_POSITION_2, ShootSecondAuto.FLOWER_EXIT_POSITION_2, trip2EndA));
//        trip3FlowerIntake.setName("trip3FlowerIntake");
//        trip3FlowerIntake.setDependentActions(trip2);
//        auto.addAction(trip3FlowerIntake);
//        Action trip3FlowerOut = exitAndRaise("trip3Flower", trip3FlowerIntake);
//
//        Position trip3Start = flowerEnd(ShootSecondAuto.FLOWER_INTAKE_POSITION_2, true);
//        PickByHiveAction trip3 = check("trip3", Cell.A, trip3FlowerOut, trip3Start, TRIP3_TO_LOOK,
//                goShootFar("trip3ToB", Cell.A, Cell.B, GARDEN_CHECK, TRIP3_CROSS));
//        Position trip3EndA = GARDEN_CHECK;
//        Position trip3EndB = endOf(GARDEN_CHECK, TRIP3_CROSS);

        //============================PARK==========================
//        PickBySideAction trip4Park = new PickBySideAction(park("trip4ParkFromB", trip3EndB), park("trip4ParkFromA", trip3EndA));
//        trip4Park.setName("trip4Park");
//        trip4Park.setDependentActions(trip3);
//        auto.addAction(trip4Park);

        IPurePursuitAction trip4Park = new AdaptivePurePursuitAction(driveTrain);
        trip4Park.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip4Park.setName("trip4Park");
        trip4Park.addPosition(PARK_POINT.getX(), PARK_POINT.getY(), 180); // TODO-check: park heading
        trip4Park.setDependentActions(trip1);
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
            addGoalStateTelemetry(); // logs: Vision_Limelight event=goalState, Vision_WaitForHive, Auto_PickByHive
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
        SharedData.stopHiveLook(); // a wait cut off by the park must not leave vision reading "no tags" as "down"
        KLog.d("shootSecondCheckAuto", "stopped shooter, intake and turret before parking");
    }
}
