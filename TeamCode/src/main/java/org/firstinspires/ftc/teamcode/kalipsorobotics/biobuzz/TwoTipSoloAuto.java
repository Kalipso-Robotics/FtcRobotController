package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.PickByHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.WaitForHiveAction;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModuleConfig;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;

/**
 * Preload at Cell A (TARGET_POINT_1), then a Hive check at the garden:
 *   - Cell A still up (not tipped): shoot the garden balls at Cell A again to tip it, then flower 2 and flower 1 at
 *     Cell B (2 at A, 2 at B).
 *   - Cell A tipped (Cell B up): cross with the garden balls and shoot Cell B, then flower 1 (on the B side) and
 *     flower 2, both at Cell B (1 at A, 3 at B).
 * Vision (AprilTagDetectionAction) keeps SharedData.getHiveUpCell() at its best answer; WaitForHiveAction waits on it
 * once, at the garden after the preload, and PickByHiveAction picks the branch. After that no shot waits on the Hive. Both branches are built, and their paths planned, during init.
 *
 * Tuning: the public static fields below show up in FTC Dashboard (Config tab, "TwoTipSoloAuto"). They are read when
 * the actions are built, so change them before pressing INIT. Detection thresholds (frames for tipping / up Cell,
 * no-tags time) are in AprilTagConfig. Logs: Vision_WaitForHive, Auto_PickByHive, Vision_Limelight event=goalState.
 */
@Config
@Autonomous
public class TwoTipSoloAuto extends KOpMode {
    // ===================== HIVE CHECK (Dashboard-tunable) =====================

    /** Longest the garden check looks at Cell A before going with vision's best answer. Ends on a real reading (LOOK_ENDS_ON_TIP: or on a tip). TODO-measure */
    /**
     * false = no Hive check: always the not-tipped branch (2 at Cell A, then 2 at Cell B). true = look at Cell A from
     * the garden and pick the branch (needs the camera to see the tags from there, see AprilTagConfig.HIVE_NO_TAGS_MAX_DIST_MM).
     */
    public static boolean USE_HIVE_CHECK = false;
    public static double LOOK_MS = 2000;
    /** true = a seen tip ends the garden check at once. false = wait for tags (or no tags) to say which Cell is up. */
    public static boolean LOOK_ENDS_ON_TIP = false;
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
// 127.78 in in the Y + half the robot 13.25in, 22.75in in the X + half the robot
    final double waitForShooterRunMS = 0.0;
    // Intake wait after the push-in, per flower, shared by the tipped and not-tipped branches (TODO-measure)
    final double flower1IntakeMS = 1000;            // nt3, t2
    final double flower2IntakeMS = 800;            // nt2, t3
    // true = flower trips lower and run only the flower-side intake; the other side stays up
    static final boolean FLOWER_SIDE_ONLY = true;
    final double visionPickupTimeoutMS = 6000;     // TODO-measure: trip 4 gives up picking up after this, to leave time to shoot and park
    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE; // or COLOR_BLOB (tune its HSV first)
    public static final Position ROBOT_START_POS = new Position(787, 3417.5, Math.toRadians(0)); // faces -y (into the field); theta is RADIANS. -90 confirmed from 2026-11-26 TeleOp drive log
    final Position PARK_POSITION = new Position(309.12, 1271.89, Math.toRadians(180)); // theta is RADIANS

    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true; // goal-state tracking only (up Cell / tipping); autos never rezero odometry
    final double FORCE_PARK_MS_LEFT = 2700;// TODO-check: enough time to drive to PARK_POINT from anywhere?



    // Flowers sit 63.5 mm off the wall, so the robot stops on the field side (+), not past the wall (-).
    static final private double FLOWER_INTAKE_OFFSET_MM = 400;
    static final private double FLOWER_EXIT_OFFSET_MM = 400;
    // The flower spots were tuned with the old, wrong start pose (777.88, 3245.61); this is how far the start pose moved when
    // it was corrected to (787, 3417.5), so the robot still drives to the same real spots.
    static final private double START_SHIFT_X_MM = 787 - 777.88;
    static final private double START_SHIFT_Y_MM = 3417.5 - 3245.61;
    static public final Position FLOWER_INTAKE_POSITION_1 = new Position(FieldConfig.FLOWER_1_POINT.getX() + START_SHIFT_X_MM, FieldConfig.FLOWER_1_POINT.getY() + FLOWER_INTAKE_OFFSET_MM + START_SHIFT_Y_MM, Math.toRadians(90));
    final static public Position FLOWER_EXIT_POSITION_1 = new Position(FieldConfig.FLOWER_1_POINT.getX() + START_SHIFT_X_MM, FieldConfig.FLOWER_1_POINT.getY() + FLOWER_EXIT_OFFSET_MM + START_SHIFT_Y_MM, Math.toRadians(90));
    static public final Position FLOWER_INTAKE_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_INTAKE_OFFSET_MM + START_SHIFT_X_MM, FieldConfig.FLOWER_2_POINT.getY() - 200 + START_SHIFT_Y_MM, Math.toRadians(0));
    public final static Position FLOWER_EXIT_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_EXIT_OFFSET_MM + START_SHIFT_X_MM, FieldConfig.FLOWER_2_POINT.getY() - 200 + START_SHIFT_Y_MM, Math.toRadians(0));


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

        // Side B (back) goes down for the garden; side A (front) stays raised.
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
        trip1GoToGarden.addPosition(GARDEN_POS);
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

        // At the garden the turret (and the camera on it) already follows Cell A. Decided once vision gives a real
        // reading (tags seen, or no Cell A tags for HIVE_NO_TAGS_MS); a "tipping" blip alone no longer decides it
        // (LOOK_ENDS_ON_TIP). Otherwise go with vision's best answer after LOOK_MS.
        if (USE_HIVE_CHECK) {
            WaitForHiveAction trip1Look = WaitForHiveAction.untilKnown(Cell.A, LOOK_MS).setKnownEndsOnTip(LOOK_ENDS_ON_TIP);
            trip1Look.setName("trip1Look");
            trip1Look.setDependentActions(trip1GoToGarden);
            redThreeTipSoloAuto.addAction(trip1Look);

            // Cell A still up: shoot it again to tip it, then 2 at Cell B (flower 2, then flower 1).
            // Cell A tipped: carry the garden balls to Cell B, then flower 1 (B side) first, then flower 2: 3 at Cell B.
            PickByHiveAction trip1Pick = new PickByHiveAction(Cell.A, buildNotTippedBranch(), buildTippedBranch());
            trip1Pick.setName("trip1Pick");
            trip1Pick.setDependentActions(trip1Look);
            redThreeTipSoloAuto.addAction(trip1Pick);
        } else {
            // No Hive check: always the not-tipped plan, 2 at Cell A (preload + garden), then 2 at Cell B (flower 2,
            // flower 1). No look at the garden, so no wait there; the tipped branch is not built (nor its paths planned).
            KActionSet notTipped = buildNotTippedBranch();
            notTipped.setDependentActions(trip1GoToGarden);
            redThreeTipSoloAuto.addAction(notTipped);
        }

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
    // The Hive is only checked once (trip1Look, at the garden). After that the branch is known, so every shot goes
    // right away: no waiting for the Hive to settle.
    // Every path sets its own plan start: both branches are built at init, so "the path built just before" (the
    // default plan start) is often the other branch's path.

    /** Where trip 1 intakes, and where the Hive check looks at Cell A from. */
    // y just off the back wall (the robot starts against it at y=3417.5). Aiming behind the wall: the drive only ended
    // on its timeout, and a path planned from a point behind the wall stalls against it (ThreeTip, 2026-12-06 log).
    static final Position GARDEN_POS = new Position(259.12, 3401.89, Math.toRadians(0));
    /** Where every Cell B shot after flower 2 is taken (the old trip 2 shooting spot). */
    static final Position B_SHOOT_POS = new Position(722.72, 321.89, Math.toRadians(90));
    /** Where the robot is after a FullFlowerAction at flower 1 / flower 2: PUSH_IN_MM backward from the intake position. */
    static final Position FLOWER_1_END = new Position(FLOWER_INTAKE_POSITION_1.getX(),
            FLOWER_INTAKE_POSITION_1.getY() - FullFlowerAction.PUSH_IN_MM, Math.toRadians(90));
    static final Position FLOWER_2_END = new Position(FLOWER_INTAKE_POSITION_2.getX() - FullFlowerAction.PUSH_IN_MM,
            FLOWER_INTAKE_POSITION_2.getY(), Math.toRadians(0));

    /**
     * Cell A still up: shoot the garden balls at Cell A again (tips it), then flower 2 -> Cell B, flower 1 -> Cell B,
     * park.
     */
    private KActionSet buildNotTippedBranch() {
        KActionSet notTipped = new KActionSet();
        notTipped.setName("notTipped");

        //------------------- GARDEN SHOT: robot is still at the garden, Cell A again -------------------
        ShootAllAction ntGardenShoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        ntGardenShoot.setName("ntGardenShoot");
        ntGardenShoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        notTipped.addAction(ntGardenShoot);

        //------------------- TRIP 2: flower 2, then Cell B -------------------
        WaitAction nt2WaitBeforeLower = new WaitAction(1000);
        nt2WaitBeforeLower.setName("nt2WaitBeforeLower");
        nt2WaitBeforeLower.setDependentActions(ntGardenShoot);
        notTipped.addAction(nt2WaitBeforeLower);

        // LIFT_POS, not DOWN_POS: a fully lowered arm catches flower 2's side on the way in. FullFlowerAction drops it at the flower.
        KServoAutoAction nt2FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.LIFT_POS);
        nt2FlowerLower.setName("nt2FlowerLower");
        nt2FlowerLower.setDependentActions(nt2WaitBeforeLower);
        notTipped.addAction(nt2FlowerLower);

        FullFlowerAction nt2Flower2Intake = new FullFlowerAction(stopper, intake, flower2IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_2, FLOWER_EXIT_POSITION_2, FLOWER_SIDE_ONLY);
        nt2Flower2Intake.setName("nt2Flower2Intake");
        nt2Flower2Intake.getGoToFlower().setPlanStartPosition(GARDEN_POS);
        nt2Flower2Intake.setDependentActions(ntGardenShoot);
        nt2Flower2Intake.setLiftAtEnd(false);
        notTipped.addAction(nt2Flower2Intake);

        IntakeFullAction nt2IntakeFullAction = FLOWER_SIDE_ONLY
                ? new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 1000, IntakeConfig.intakePower)
                : new IntakeFullAction(stopper, intake, 1000, IntakeConfig.intakePower);
        nt2IntakeFullAction.setName("nt2IntakeFullAction");
        nt2IntakeFullAction.setDependentActions(nt2Flower2Intake);
        notTipped.addAction(nt2IntakeFullAction);

        WaitAction nt2WaitBeforeRaise = new WaitAction(1200);
        nt2WaitBeforeRaise.setName("nt2WaitBeforeRaise");
        nt2WaitBeforeRaise.setDependentActions(nt2Flower2Intake);
        notTipped.addAction(nt2WaitBeforeRaise);

        KServoAutoAction nt2FlowerRaise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        nt2FlowerRaise.setName("nt2FlowerRaise");
        nt2FlowerRaise.setDependentActions(nt2WaitBeforeRaise);
        notTipped.addAction(nt2FlowerRaise);

        MoveStraightPIDAction nt2Flower2BackUp = new MoveStraightPIDAction(driveTrain, 180);
        nt2Flower2BackUp.setTimeoutMS(350);
        nt2Flower2BackUp.setName("nt2Flower2BackUp");
        nt2Flower2BackUp.setDependentActions(nt2Flower2Intake);
        notTipped.addAction(nt2Flower2BackUp);

        WaitAction waitForAlliance = new WaitAction(4000);
        waitForAlliance.setName("waitForAlliance");
        waitForAlliance.setDependentActions(nt2Flower2BackUp);
        notTipped.addAction(waitForAlliance);

        IPurePursuitAction nt2GoToShoot = new AdaptivePurePursuitAction(driveTrain);
        nt2GoToShoot.setName("nt2GoToShoot");
        nt2GoToShoot.setMaxTimeOutMS(4000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        nt2GoToShoot.setPlanStartPosition(FLOWER_2_END);
        nt2GoToShoot.addPosition(559.12, 1771.89, 105);
        nt2GoToShoot.addPosition(809.12, 596.89, 105);
        nt2GoToShoot.addPosition(B_SHOOT_POS);
        nt2GoToShoot.setFinalSearchRadiusMM(50);
        nt2GoToShoot.setFinalAngleLockingThresholdDeg(5);
        nt2GoToShoot.setDependentActions(nt2Flower2BackUp, waitForAlliance);
        notTipped.addAction(nt2GoToShoot);

        ShootAllAction nt2Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        nt2Shoot.setName("nt2Shoot");
        nt2Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        nt2Shoot.setDependentActions(nt2GoToShoot);
        notTipped.addAction(nt2Shoot);

        //------------------- TRIP 3: flower 1, Cell B in place -------------------
        WaitAction nt3WaitBeforeLower = new WaitAction(200);
        nt3WaitBeforeLower.setName("nt3WaitBeforeLower");
        nt3WaitBeforeLower.setDependentActions(nt2Shoot);
        notTipped.addAction(nt3WaitBeforeLower);

        KServoAutoAction nt3FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        nt3FlowerLower.setName("nt3FlowerLower");
        nt3FlowerLower.setDependentActions(nt3WaitBeforeLower);
        notTipped.addAction(nt3FlowerLower);

        FullFlowerAction nt3Flower1Intake = new FullFlowerAction(stopper, intake, flower1IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_1, FLOWER_EXIT_POSITION_1, FLOWER_SIDE_ONLY);
        nt3Flower1Intake.setName("nt3Flower1Intake");
        nt3Flower1Intake.getGoToFlower().setPlanStartPosition(B_SHOOT_POS);
        nt3Flower1Intake.setDependentActions(nt2Shoot);
        notTipped.addAction(nt3Flower1Intake);

        ShootAllAction nt3Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        nt3Shoot.setName("nt3Shoot");
        nt3Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        nt3Shoot.setDependentActions(nt3Flower1Intake);
        notTipped.addAction(nt3Shoot);

        WaitAction nt3WaitBeforeRaise = new WaitAction(1200);
        nt3WaitBeforeRaise.setName("nt3WaitBeforeRaise");
        nt3WaitBeforeRaise.setDependentActions(nt3Shoot);
        notTipped.addAction(nt3WaitBeforeRaise);

        KServoAutoAction nt3FlowerRaise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        nt3FlowerRaise.setName("nt3FlowerRaise");
        nt3FlowerRaise.setDependentActions(nt3WaitBeforeRaise);
        notTipped.addAction(nt3FlowerRaise);

        //------------------- PARK -------------------
        IPurePursuitAction ntPark = new AdaptivePurePursuitAction(driveTrain);
        ntPark.setName("ntPark");
        ntPark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        ntPark.setPlanStartPosition(FLOWER_1_END);
        ntPark.addPosition(809.12, 1136.89, 180);
        ntPark.addPosition(PARK_POSITION);
        ntPark.setFinalSearchRadiusMM(50);
        ntPark.setFinalAngleLockingThresholdDeg(5);
        ntPark.setDependentActions(nt3Shoot);
        notTipped.addAction(ntPark);

        return notTipped;
    }

    /**
     * Cell A tipped: cross to the B spot with the garden balls -> Cell B, flower 1 -> Cell B in place, flower 2 ->
     * back to the B spot -> Cell B, park. Flower 1 goes first because the robot is already on the B side.
     */
    private KActionSet buildTippedBranch() {
        KActionSet tipped = new KActionSet();
        tipped.setName("tipped");

        //------------------- CROSS: garden balls to Cell B -------------------
        IPurePursuitAction t1Cross = new PurePursuitAction(driveTrain);
        t1Cross.setName("t1Cross");
        t1Cross.setMaxTimeOutMS(TIPPED_CROSS_TIMEOUT_MS); // give up if blocked, so the robot never keeps pushing
        t1Cross.setPlanStartPosition(GARDEN_POS);
//        t1Cross.addPosition(448, 1635, 90);
        t1Cross.addPosition(609.12, 1871.89, 100);
//        t1Cross.addPosition(1063.6, 500, 90);
        t1Cross.addPosition(873.12, 571.89, 100);
//        t1Cross.addPosition(900, 300, 90);
//        t1Cross.addPosition(B_SHOOT_POS);
        t1Cross.setFinalSearchRadiusMM(50);
        t1Cross.setFinalAngleLockingThresholdDeg(5);
        tipped.addAction(t1Cross);

        ShootAllAction t1Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        t1Shoot.setName("t1Shoot");
        t1Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        t1Shoot.setDependentActions(t1Cross);
        tipped.addAction(t1Shoot);

        //------------------- TRIP 2: flower 1, Cell B in place -------------------
        WaitAction t2WaitBeforeLower = new WaitAction(200);
        t2WaitBeforeLower.setName("t2WaitBeforeLower");
        t2WaitBeforeLower.setDependentActions(t1Shoot);
        tipped.addAction(t2WaitBeforeLower);

        KServoAutoAction t2FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        t2FlowerLower.setName("t2FlowerLower");
        t2FlowerLower.setDependentActions(t2WaitBeforeLower);
        tipped.addAction(t2FlowerLower);

        FullFlowerAction t2Flower1Intake = new FullFlowerAction(stopper, intake, flower1IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_1, FLOWER_EXIT_POSITION_1, FLOWER_SIDE_ONLY);
        t2Flower1Intake.setName("t2Flower1Intake");
        t2Flower1Intake.getGoToFlower().setPlanStartPosition(B_SHOOT_POS);
        t2Flower1Intake.setDependentActions(t1Shoot);
        tipped.addAction(t2Flower1Intake);

        ShootAllAction t2Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        t2Shoot.setName("t2Shoot");
        t2Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        t2Shoot.setDependentActions(t2Flower1Intake);
        tipped.addAction(t2Shoot);

        //------------------- TRIP 3: flower 2, back to the B spot, Cell B -------------------
        // Long drive to flower 2: arm up first, then down partway (TIPPED_FLOWER2_LOWER_MS) into the drive.
        KServoAutoAction t3ArmUp = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        t3ArmUp.setName("t3ArmUp");
        t3ArmUp.setDependentActions(t2Shoot);
        tipped.addAction(t3ArmUp);

        WaitAction t3WaitBeforeLower = new WaitAction(TIPPED_FLOWER2_LOWER_MS);
        t3WaitBeforeLower.setName("t3WaitBeforeLower");
        t3WaitBeforeLower.setDependentActions(t3ArmUp);
        tipped.addAction(t3WaitBeforeLower);

        KServoAutoAction t3FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        t3FlowerLower.setName("t3FlowerLower");
        t3FlowerLower.setDependentActions(t3WaitBeforeLower);
        tipped.addAction(t3FlowerLower);

        FullFlowerAction t3Flower2Intake = new FullFlowerAction(stopper, intake, flower2IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_2, FLOWER_EXIT_POSITION_2, FLOWER_SIDE_ONLY);
        t3Flower2Intake.setName("t3Flower2Intake");
        t3Flower2Intake.getGoToFlower().setPlanStartPosition(FLOWER_1_END);
        t3Flower2Intake.getGoToFlower().clearPoints();
        t3Flower2Intake.getGoToFlower().addPosition(609.12, 1071.89, Math.toRadians(0));
        t3Flower2Intake.getGoToFlower().addPosition(FLOWER_INTAKE_POSITION_2);
        t3Flower2Intake.setDependentActions(t2Shoot);
        tipped.addAction(t3Flower2Intake);

        IntakeFullAction t3IntakeFullAction = FLOWER_SIDE_ONLY
                ? new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 2500, IntakeConfig.intakePower)
                : new IntakeFullAction(stopper, intake, 2500, IntakeConfig.intakePower);
        t3IntakeFullAction.setName("t3IntakeFullAction");
        t3IntakeFullAction.setDependentActions(t3Flower2Intake);
        tipped.addAction(t3IntakeFullAction);

        WaitAction t3WaitBeforeRaise = new WaitAction(1000);
        t3WaitBeforeRaise.setName("t3WaitBeforeRaise");
        t3WaitBeforeRaise.setDependentActions(t3Flower2Intake);
        tipped.addAction(t3WaitBeforeRaise);

        KServoAutoAction t3FlowerRaise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        t3FlowerRaise.setName("t3FlowerRaise");
        t3FlowerRaise.setDependentActions(t3WaitBeforeRaise);
        tipped.addAction(t3FlowerRaise);

        IPurePursuitAction t3GoToShoot = new AdaptivePurePursuitAction(driveTrain);
        t3GoToShoot.setName("t3GoToShoot");
        t3GoToShoot.setMaxTimeOutMS(4001); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        t3GoToShoot.setPlanStartPosition(FLOWER_2_END);
        t3GoToShoot.addPosition(457.12, 1806.89, 90);
        t3GoToShoot.addPosition(872.72, 671.89, 90);
        t3GoToShoot.addPosition(872.72, 471.89, 90);
        t3GoToShoot.addPosition(B_SHOOT_POS);
        t3GoToShoot.setFinalSearchRadiusMM(50);
        t3GoToShoot.setFinalAngleLockingThresholdDeg(5);
        t3GoToShoot.setDependentActions(t3Flower2Intake);
        tipped.addAction(t3GoToShoot);

        ShootAllAction t3Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        t3Shoot.setName("t3Shoot");
        t3Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        t3Shoot.setDependentActions(t3GoToShoot);
        tipped.addAction(t3Shoot);

        //------------------- PARK -------------------
        IPurePursuitAction tPark = new AdaptivePurePursuitAction(driveTrain);
        tPark.setName("tPark");
        tPark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        tPark.setPlanStartPosition(B_SHOOT_POS);
        tPark.addPosition(909.12, 1136.89, 180);
        tPark.addPosition(PARK_POSITION);
        tPark.setFinalSearchRadiusMM(50);
        tPark.setFinalAngleLockingThresholdDeg(5);
        tPark.setDependentActions(t3Shoot);
        tipped.addAction(tPark);

        return tipped;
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
