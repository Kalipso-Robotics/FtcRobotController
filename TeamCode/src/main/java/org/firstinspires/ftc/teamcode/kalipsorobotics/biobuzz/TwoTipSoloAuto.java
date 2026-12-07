package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.PickByHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.WaitForHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModuleConfig;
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
 * Preload at Cell A (TARGET_POINT_1), then a Hive check at the garden:
 *   - Cell A still up (not tipped): shoot the garden balls at Cell A again to tip it, then flower 2 and flower 1 at
 *     Cell B (2 at A, 2 at B).
 *   - Cell A tipped (Cell B up): cross with the garden balls and shoot Cell B, then flower 1 (on the B side) and
 *     flower 2, both at Cell B (1 at A, 3 at B).
 * Vision (AprilTagDetectionAction) keeps SharedData.getHiveUpCell() at its best answer; WaitForHiveAction waits on it
 * and PickByHiveAction picks the branch. Both branches are built, and their paths planned, during init.
 *
 * Tuning: the public static fields below show up in FTC Dashboard (Config tab, "TwoTipSoloAuto"). They are read when
 * the actions are built, so change them before pressing INIT. Detection thresholds (frames for tipping / up Cell,
 * no-tags time) are in AprilTagConfig. Logs: Vision_WaitForHive, Auto_PickByHive, Vision_Limelight event=goalState.
 */
@Config
@Autonomous
public class TwoTipSoloAuto extends KOpMode {
    // ===================== HIVE CHECK (Dashboard-tunable) =====================
    /** Least time from the end of the preload shot to the decision: the slow tip must have started by then. TODO-measure */
    public static double TIP_GRACE_MS = 2500;
    /** Longest the garden check looks at Cell A before going with vision's best answer. A seen tip decides at once. TODO-measure */
    public static double LOOK_MS = 2000;
    /** Longest the second Cell A shot (not tipped) waits for the Hive to be still before shooting anyway. TODO-measure */
    public static double SETTLE_A_MS = 3000;
    /** Longest the first Cell B shot (either branch) waits for the Hive to be still before shooting anyway. TODO-measure */
    public static double SETTLE_B_MS = 2000;
    /** Tipped branch: after the arm is raised for the long flower 1 -> flower 2 drive, lower it this long into the drive. TODO-measure */
    public static double TIPPED_FLOWER2_LOWER_MS = 1500;
    /** Tipped branch: longest the garden -> Cell B drive may take before giving up. TODO-measure */
    public static double TIPPED_CROSS_TIMEOUT_MS = 5000;

    KActionSet redThreeTipSoloAuto;
    public DriveTrain driveTrain;
    Shooter shooter = null;
    Intake intake = null;
    Stopper stopper = null;
    Turret turret = null;
    FlowerMech flowerMech = null;
    TurretAutoAlign turretAutoAlign = null;
    BallVision ballVision = null;
    ShooterRun shooterRun = null; // shared by every shot; built at the start of runOpMode

    final double waitForShooterRunMS = 0.0;
    final double flowerIntakeMS = 2500;            // TODO-measure: longest the intake runs on a flower trip (it also stops once backed out)
    final double visionPickupTimeoutMS = 6000;     // TODO-measure: trip 4 gives up picking up after this, to leave time to shoot and park
    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE; // or COLOR_BLOB (tune its HSV first)
    public static final Position ROBOT_START_POS = new Position(768.9, 3251.205, Math.toRadians(0)); // faces -y (into the field); theta is RADIANS. -90 confirmed from 2026-11-26 TeleOp drive log
    final Position PARK_POSITION = new Position(300, 1160, Math.toRadians(180)); // theta is RADIANS

    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true; // goal-state tracking only (up Cell / tipping); autos never rezero odometry
    final double FORCE_PARK_MS_LEFT = 3000;// TODO-check: enough time to drive to PARK_POINT from anywhere?



    // Flowers sit 63.5 mm off the wall, so the robot stops on the field side (+), not past the wall (-).
    static final private double FLOWER_INTAKE_OFFSET_MM = 442.5;
    static final private double FLOWER_EXIT_OFFSET_MM = 400;
    static public final Position FLOWER_INTAKE_POSITION_1 = new Position(FieldConfig.FLOWER_1_POINT.getX(), FieldConfig.FLOWER_1_POINT.getY() + FLOWER_INTAKE_OFFSET_MM, Math.toRadians(90));
    final static public Position FLOWER_EXIT_POSITION_1 = new Position(FieldConfig.FLOWER_1_POINT.getX(), FieldConfig.FLOWER_1_POINT.getY() + FLOWER_EXIT_OFFSET_MM, Math.toRadians(90));
    static public final Position FLOWER_INTAKE_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_INTAKE_OFFSET_MM, FieldConfig.FLOWER_2_POINT.getY() - 100, Math.toRadians(0));
    public final static Position FLOWER_EXIT_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_EXIT_OFFSET_MM, FieldConfig.FLOWER_2_POINT.getY() - 100, Math.toRadians(0));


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
        redThreeTipSoloAuto = new KActionSet();
        redThreeTipSoloAuto.setName("redThreeTipSoloAuto");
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
        // No BeamBreakCountAction: the beam breaks are not on the robot yet (V2), and building it needs their sensors in the
        // hardware map. Trip 4 knows the intake is full from the intake motor current instead (VisionPickupAction).

        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        // Camera for trip 4: every ball it sees goes into SharedData.getBallInformation() (field mm).
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, ballDetector, false);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        //============================TRIP 0==========================
        // The delay is picked below, after every path is built, so the paths can plan while the driver picks it.
        WaitAction delayBeforeStart = new WaitAction(0);
        delayBeforeStart.setName("delayBeforeStart");
        redThreeTipSoloAuto.addAction(delayBeforeStart);


        // Preload goes into the up Cell, the one with the 3 nectar (Cell A). From the start pose the turret also picks Cell A (SharedData.getTargetPoint).
        // Each ShootAllAction picks its own Hive Cell with setTargetPoint (TARGET_POINT_1 = Cell A, TARGET_POINT_2 = Cell B)
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions(delayBeforeStart);
        redThreeTipSoloAuto.addAction(shooterRun);

        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
//        trip0Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip0Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip0Shoot.setDependentActions(delayBeforeStart);
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        redThreeTipSoloAuto.addAction(trip0Shoot);

//        FlowerLower flowerLowerTrip1 = new FlowerLower(flowerMech, IntakeConfig.FLOWER_TIMEOUT_MS);
//        flowerLowerTrip1.setName("flowerLowerTrip1");
//        flowerLowerTrip1.setDependentActions(delayBeforeStart);
//        redThreeTipSoloAuto.addAction(flowerLowerTrip1);

        IntakeModuleRaise intakeModuleRaiseFront = new IntakeModuleRaise(intake.getModule(IntakeSide.FRONT));
        intakeModuleRaiseFront.setName( "intakeModuleRaiseFront");
        intakeModuleRaiseFront.setDependentActions(delayBeforeStart);
        redThreeTipSoloAuto.addAction(intakeModuleRaiseFront);

        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
        redThreeTipSoloAuto.addAction(intakeModuleLowerBack);
        //END OF TRIP 0


        //TRIP 1
        IPurePursuitAction trip1GoToGarden = new AdaptivePurePursuitAction(driveTrain);
        trip1GoToGarden.setMaxTimeOutMS(1500); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip1GoToGarden.setName("trip3GoToGarden");
//        trip1GoToGarden.addPosition(800, 543, 102.6);
//        trip1GoToGarden.addPosition(300, 2949, 102.6);
        trip1GoToGarden.addPosition(250,3426,0);
        trip1GoToGarden.setFinalSearchRadiusMM(50);
        trip1GoToGarden.setFinalAngleLockingThresholdDeg(5);
        trip1GoToGarden.setDependentActions(trip0Shoot);
        redThreeTipSoloAuto.addAction(trip1GoToGarden);
//
//        MoveStraightPIDAction trip1MoveStraightToIntake = new MoveStraightPIDAction(driveTrain, -800); // negative = backward: at 90 deg the flower is behind the robot (lower y)
//        trip1MoveStraightToIntake.setTimeoutMS(1500);
//        trip1MoveStraightToIntake.setName("trip1MoveStraightToIntake");
//        trip1MoveStraightToIntake.setDependentActions(trip0Shoot);
//        redThreeTipSoloAuto.addAction(trip1MoveStraightToIntake);

        IntakeFullAction trip1IntakeFullAction = new IntakeFullAction(stopper, intake.getModule(IntakeSide.BACK), 1_000_000, IntakeConfig.intakePower);
        trip1IntakeFullAction.setName("trip3IntakeFullAction");
        trip1IntakeFullAction.setDependentActions(trip0Shoot);
        redThreeTipSoloAuto.addAction(trip1IntakeFullAction);
//
//        IPurePursuitAction trip1IntakeSweepGarden = new AdaptivePurePursuitAction(driveTrain);
//        trip1IntakeSweepGarden.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
//        trip1IntakeSweepGarden.setName("trip3IntakeGarden");
//        trip1IntakeSweepGarden.addPosition(195, 3309, 90.0);
//        trip1IntakeSweepGarden.addPosition(240, 3200, 95.0);
//        trip1IntakeSweepGarden.addPosition(195, 3309, 90.0);
//        trip1IntakeSweepGarden.setDependentActions(trip1GoToGarden);
//        redThreeTipSoloAuto.addAction(trip1IntakeSweepGarden);

        // Sweep done: stop the intake now, so its timer does not keep it running into the shot (same as FullFlowerAction).
        IntakeStop trip1StopIntake = new IntakeStop(trip1IntakeFullAction);
        trip1StopIntake.setName("trip3StopIntake");
        trip1StopIntake.setDependentActions(trip1GoToGarden);
        redThreeTipSoloAuto.addAction(trip1StopIntake);

//        IPurePursuitAction trip1GoToShoot = new AdaptivePurePursuitAction(driveTrain);
//        trip1GoToShoot.setMaxTimeOutMS(1500); // give up if blocked, so the robot never keeps pushing (TODO-measure)
//        trip1GoToShoot.setName("trip3GoToShoot");
//        trip1GoToShoot.addPosition(941, 3089, 155.9);
//        trip1GoToShoot.setDependentActions(trip1IntakeSweepGarden);
//        redThreeTipSoloAuto.addAction(trip1GoToShoot);

        // ---- Hive check: did the preload tip Cell A? ----
        // The tip is slow, so never decide before TIP_GRACE_MS after the preload shot. It runs during the garden
        // drive and intake, so it usually costs nothing.
        WaitAction trip1TipGrace = new WaitAction(TIP_GRACE_MS);
        trip1TipGrace.setName("trip1TipGrace");
        trip1TipGrace.setDependentActions(trip0Shoot);
        redThreeTipSoloAuto.addAction(trip1TipGrace);

        // At the garden the turret (and the camera on it) already follows Cell A. A tip seen = decided at once
        // (vision already says where the swing ends); otherwise decide on vision's best answer after LOOK_MS.
        WaitForHiveAction trip1Look = WaitForHiveAction.untilKnown(Cell.A, LOOK_MS);
        trip1Look.setName("trip1Look");
        trip1Look.setDependentActions(trip1GoToGarden, trip1TipGrace);
        redThreeTipSoloAuto.addAction(trip1Look);

        // Cell A still up: shoot it again to tip it, then 2 at Cell B (flower 2, then flower 1).
        // Cell A tipped: carry the garden balls to Cell B, then flower 1 (B side) first, then flower 2: 3 at Cell B.
        PickByHiveAction trip1Pick = new PickByHiveAction(Cell.A, buildNotTippedBranch(), buildTippedBranch());
        trip1Pick.setName("trip1Pick");
        trip1Pick.setDependentActions(trip1Look);
        redThreeTipSoloAuto.addAction(trip1Pick);

        // FORCE PARK: with FORCE_PARK_MS_LEFT left in the match, drop everything and park
        IPurePursuitAction forcePark = new AdaptivePurePursuitAction(driveTrain);
        forcePark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        forcePark.setName("forcePark");
        forcePark.addPosition(PARK_POSITION); // TODO-check: park heading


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

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while its action is updated

            boolean timeToPark = matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            if (timeToPark && !forceParking) {
                forceParking = true;
                stopEverythingButDrive();   // the auto actions are not updated any more, so nothing turns them back on
                KLog.d("RedThreeTipSoloAuto", "force park at " + matchTimer.milliseconds() + " ms");
            }

            if (forceParking) {
                forcePark.updateCheckDone();   // the auto actions are not updated any more
            } else {
                redThreeTipSoloAuto.updateCheckDone();
            }
            KLog.d("Odometry", () -> "Position: " + SharedData.getOdometryWheelIMUPosition());
            addGoalStateTelemetry(); // up Cell changes also log as Vision_Limelight event=goalState
            telemetry.update();
        }
        shooter.stop();
        ballVision.close();
        cleanupRobot();
    }

    // ===================== BRANCHES =====================
    // Every path sets its own plan start: both branches are built at init, so "the path built just before" (the
    // default plan start) is often the other branch's path.

    private static Position p(double x, double y, double headingDeg) {
        return new Position(x, y, Math.toRadians(headingDeg));
    }

    /** Where trip 1 intakes, and where the Hive check looks at Cell A from. */
    static final Position GARDEN_POS = p(250, 3426, 0);
    /** Where every Cell B shot after flower 2 is taken (the old trip 2 shooting spot). */
    static final Position B_SHOOT_POS = p(863.6, 250, 90);
    /** Drive to B_SHOOT_POS from the garden / flower 2 side (the old trip2GoToShoot route). */
    static final Position[] TO_B_SHOOT = {p(448, 1635, 90), p(863.6, 500, 90), p(863.6, 300, 90), B_SHOOT_POS};

    /** Where the robot is after a FullFlowerAction: PUSH_IN_MM backward from the intake position. */
    private static Position flowerEnd(Position flowerIntake) {
        double h = flowerIntake.getTheta();
        return new Position(flowerIntake.getX() - FullFlowerAction.PUSH_IN_MM * Math.cos(h),
                flowerIntake.getY() - FullFlowerAction.PUSH_IN_MM * Math.sin(h), h);
    }

    /**
     * Cell A still up: shoot the garden balls at Cell A again (tips it), then flower 2 -> Cell B, flower 1 -> Cell B,
     * park. Same trips 2 and 3 as before the Hive check was added.
     */
    private KActionSet buildNotTippedBranch() {
        KActionSet set = new KActionSet();
        set.setName("notTipped");

        // Robot is still at the garden: wait out any swing, then Cell A.
        ShootAllAction gardenShoot = settleThenShoot(set, "nt1GardenShoot", Cell.A, SETTLE_A_MS);

        // Trip 2: flower 2, cross to the B spot, Cell B (the Hive may still be tipping from the shot above).
        IPurePursuitAction toB = flower2Trip(set, "nt2", gardenShoot, gardenShoot, 1000);
        ShootAllAction trip2Shoot = settleThenShoot(set, "nt2Shoot", Cell.B, SETTLE_B_MS, toB);

        // Trip 3: flower 1, Cell B in place.
        FullFlowerAction flower1 = flower1Trip(set, "nt3", trip2Shoot);
        ShootAllAction trip3Shoot = shoot("nt3Shoot", Cell.B);
        trip3Shoot.setDependentActions(flower1);
        set.addAction(trip3Shoot);
        raiseFlower(set, "nt3", trip3Shoot, 1200);

        park(set, "ntPark", flowerEnd(FLOWER_INTAKE_POSITION_1), trip3Shoot);
        return set;
    }

    /**
     * Cell A tipped: cross to the B spot with the garden balls -> Cell B, flower 1 -> Cell B in place, flower 2 ->
     * back to the B spot -> Cell B, park. Flower 1 goes first because the robot is already on the B side.
     */
    private KActionSet buildTippedBranch() {
        KActionSet set = new KActionSet();
        set.setName("tipped");

        // Cross right away (even mid-swing): the drive covers most of a slow tip. Then wait out what's left.
        IPurePursuitAction cross = path("t1Cross", GARDEN_POS, TIPPED_CROSS_TIMEOUT_MS, TO_B_SHOOT);
        set.addAction(cross);
        ShootAllAction crossShoot = settleThenShoot(set, "t1Shoot", Cell.B, SETTLE_B_MS, cross);

        // Flower 1 (B side), Cell B in place.
        FullFlowerAction flower1 = flower1Trip(set, "t2", crossShoot);
        ShootAllAction flower1Shoot = shoot("t2Shoot", Cell.B);
        flower1Shoot.setDependentActions(flower1);
        set.addAction(flower1Shoot);

        // Long drive to flower 2: arm up first, then down partway (TIPPED_FLOWER2_LOWER_MS) like the old trip 2.
        Action armUp = raiseFlower(set, "t3ArmUp", flower1Shoot, 0);
        IPurePursuitAction backToB = flower2Trip(set, "t3", flower1Shoot, armUp, TIPPED_FLOWER2_LOWER_MS,
                flowerEnd(FLOWER_INTAKE_POSITION_1));
        ShootAllAction flower2Shoot = shoot("t3Shoot", Cell.B);
        flower2Shoot.setDependentActions(backToB);
        set.addAction(flower2Shoot);

        park(set, "tPark", B_SHOOT_POS, flower2Shoot);
        return set;
    }

    // ===================== BUILDING BLOCKS =====================

    private IPurePursuitAction path(String name, Position from, double timeoutMs, Position... to) {
        IPurePursuitAction path = new AdaptivePurePursuitAction(driveTrain);
        path.setName(name);
        path.setMaxTimeOutMS(timeoutMs); // give up if blocked, so the robot never keeps pushing
        path.setPlanStartPosition(from);
        for (Position point : to) path.addPosition(point);
        path.setFinalSearchRadiusMM(50);
        path.setFinalAngleLockingThresholdDeg(5);
        return path;
    }

    private ShootAllAction shoot(String name, Cell cell) {
        ShootAllAction shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shoot.setName(name);
        shoot.setTargetPoint(ShooterConfig.targetPoint(cell));
        return shoot;
    }

    /**
     * Wait until the Hive is still and vision has looked (at most settleMs; the camera follows the Cell on the robot's
     * end, which is the Cell shot here), then shoot that Cell.
     */
    private ShootAllAction settleThenShoot(KActionSet set, String name, Cell cell, double settleMs, Action... after) {
        WaitForHiveAction settle = WaitForHiveAction.untilSettled(cell, settleMs);
        settle.setName(name + "Settle");
        settle.setDependentActions(after);
        set.addAction(settle);

        ShootAllAction shoot = shoot(name, cell);
        shoot.setDependentActions(settle);
        set.addAction(shoot);
        return shoot;
    }

    /** Flower arm up, delayMs after `after`. Returns the raise. */
    private Action raiseFlower(KActionSet set, String name, Action after, double delayMs) {
        WaitAction wait = new WaitAction(delayMs);
        wait.setName(name + "WaitBeforeRaise");
        wait.setDependentActions(after);
        set.addAction(wait);

        KServoAutoAction raise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        raise.setName(name + "FlowerRaise");
        raise.setDependentActions(wait);
        set.addAction(raise);
        return raise;
    }

    /** Flower 1 from the B spot (the old trip 3): arm down 200 ms after `after`, then the flower trip. */
    private FullFlowerAction flower1Trip(KActionSet set, String name, Action after) {
        WaitAction waitBeforeLower = new WaitAction(200);
        waitBeforeLower.setName(name + "WaitBeforeLower");
        waitBeforeLower.setDependentActions(after);
        set.addAction(waitBeforeLower);

        KServoAutoAction lower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        lower.setName(name + "FlowerLower");
        lower.setDependentActions(waitBeforeLower);
        set.addAction(lower);

        FullFlowerAction flower = new FullFlowerAction(stopper, intake, flowerIntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_1, FLOWER_EXIT_POSITION_1);
        flower.setName(name + "Flower1Intake");
        flower.getGoToFlower().setPlanStartPosition(B_SHOOT_POS);
        flower.setIntakeTime(800);
        flower.setDependentActions(after);
        set.addAction(flower);
        return flower;
    }

    private IPurePursuitAction flower2Trip(KActionSet set, String name, Action after, Action lowerAfter, double lowerDelayMs) {
        return flower2Trip(set, name, after, lowerAfter, lowerDelayMs, GARDEN_POS);
    }

    /**
     * Flower 2, then drive to the B spot (the old trip 2): the flower trip starts after `after`; the arm goes down
     * lowerDelayMs after `lowerAfter`; once out of the flower the intake keeps running 2.5 s and the arm goes up 1 s
     * later for the drive. Returns the drive to the B spot.
     */
    private IPurePursuitAction flower2Trip(KActionSet set, String name, Action after, Action lowerAfter, double lowerDelayMs,
                                           Position from) {
        WaitAction waitBeforeLower = new WaitAction(lowerDelayMs);
        waitBeforeLower.setName(name + "WaitBeforeLower");
        waitBeforeLower.setDependentActions(lowerAfter);
        set.addAction(waitBeforeLower);

        KServoAutoAction lower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        lower.setName(name + "FlowerLower");
        lower.setDependentActions(waitBeforeLower);
        set.addAction(lower);

        FullFlowerAction flower = new FullFlowerAction(stopper, intake, flowerIntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_2, FLOWER_EXIT_POSITION_2);
        flower.setName(name + "Flower2Intake");
        flower.getGoToFlower().setPlanStartPosition(from);
        flower.setDependentActions(after);
        set.addAction(flower);

        IntakeFullAction keepIntaking = new IntakeFullAction(stopper, intake, 2500, IntakeConfig.intakePower);
        keepIntaking.setName(name + "IntakeFullAction");
        keepIntaking.setDependentActions(flower);
        set.addAction(keepIntaking);

        raiseFlower(set, name, flower, 1000);

        IPurePursuitAction toB = path(name + "GoToShoot", flowerEnd(FLOWER_INTAKE_POSITION_2), 4001, TO_B_SHOOT);
        toB.setDependentActions(flower);
        set.addAction(toB);
        return toB;
    }

    private void park(KActionSet set, String name, Position from, Action after) {
        IPurePursuitAction park = path(name, from, 3000, p(800, 965, 180), PARK_POSITION); // TODO-check: park heading
        park.setDependentActions(after);
        set.addAction(park);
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
        KLog.d("RedThreeTipSoloAuto", "stopped shooter, intake and turret before parking");
    }
}
