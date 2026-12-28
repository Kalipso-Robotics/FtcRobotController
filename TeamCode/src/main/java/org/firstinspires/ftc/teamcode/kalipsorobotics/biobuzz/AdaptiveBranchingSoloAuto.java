package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.PARK_POSITION;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.ROBOT_START_POS;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DecideBranchAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagCalibrationAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.CheckHiveStateAction;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFrame;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * Solo auto (Red) that follows the makes / tips chart: 5 shots, always at the Cell that is up.
 *
 *   0 tips -> shoot Cell A   (1 make tips it, it starts with 3 nectar)
 *   1 tip  -> shoot Cell B   (2 makes tip it, it starts empty)
 *   2 tips -> shoot Cell A   (2 makes tip it again)
 *
 * The camera cannot see a make, only a tip, so every decision asks "which Cell is up now?".
 * The first load into an empty Cell can never tip it, so there is no decision after that shot.
 *
 *   shot 1: A  (preload), Garden
 *   |- A still up -> shot 2: A, Flower 2
 *   |                |- A still up -> shot 3: A, park zone
 *   |                |                |- A still up -> shot 4: A, Flower 1, decide -> shot 5: A or B
 *   |                |                '- tipped     -> shot 4: B, Flower 1         -> shot 5: B
 *   |                '- tipped     -> shot 3: B, Flower 1, shot 4: B, park zone, decide -> shot 5: A or B
 *   '- tipped     -> shot 2: B, Flower 1, shot 3: B, park zone
 *                    |- B still up -> shot 4: B, Flower 2, decide -> shot 5: A or B
 *                    '- tipped     -> shot 4: A, Flower 2         -> shot 5: A
 *
 * The "park zone" balls above are the teammate's preload, waiting in the park zone.
 * Parks after shot 5. With FORCE_PARK on, also when only FORCE_PARK_MS_LEFT is left, whichever comes first.
 *
 * ThreeTipSoloAuto is this auto with a different start (it overrides addShot1), so tuning a point here tunes both.
 */
@Autonomous(name = "AdaptiveBranchingSoloAuto", group = "Auto")
public class AdaptiveBranchingSoloAuto extends KOpMode {
    private static final String TAG = "AdaptiveBranchingSoloAuto";

    // ===================== HIVE DETECTION =====================
    // true  = look at the Hive with the Limelight, and pick each branch by which Cell is up.
    // false = never look and never wait for it: act as if every shot went in. Always the same route:
    //         A, B, B, A, A (preload, Garden, Flower 1, teammate's balls, Flower 2).
    static final boolean USE_HIVE_DETECTION = false;

    // ===================== FIELD SPOTS (mm, theta in RADIANS) =====================
    static final Position GARDEN_POS = new Position(210, 3378, Math.toRadians(180));
    // 50 mm farther from the Flower than TwoTipSoloAuto's spot, so the push in has more room
    static final Position FLOWER_1_POS = new Position(FLOWER_INTAKE_POSITION_1.getX(), FLOWER_INTAKE_POSITION_1.getY() + 50, FLOWER_INTAKE_POSITION_1.getTheta());
    static final Position FLOWER_2_POS = new Position(532, 2392, Math.toRadians(180)); // the Flower arm is on the front, so face the Flower
    static final double FLOWER_PUSH_IN_MM = 300; // from the Flower spot, straight forward into the Flower

    // Where we shoot from
    static final Position GARDEN_SHOOT_POS = new Position(ROBOT_START_POS.getX() + 100, ROBOT_START_POS.getY(), Math.toRadians(180));
    static final Position A_SHOOT_POS = new Position(787, 3300, Math.toRadians(90)); // TODO-measure: 300 mm off the back wall
    // From Flower 2: the robot already faces 180 there. Turning to 90 takes the aim past straight behind the robot, and the
    // turret would swing all the way round just before the shot.
    static final Position A_SHOOT_FROM_FLOWER_2_POS = new Position(A_SHOOT_POS.getX(), A_SHOOT_POS.getY(), Math.toRadians(180));
    static final Position B_SHOOT_POS = new Position(1191, 487, Math.toRadians(90));
    // From Flower 2: already facing Flower 1, the next stop
    static final Position B_SHOOT_FROM_FLOWER_2_POS = new Position(B_SHOOT_POS.getX(), B_SHOOT_POS.getY(), Math.toRadians(-90));

    // Points on the way, so the robot does not hit anything.
    // Their headings also keep the aim from crossing straight behind the robot, where the turret swings all the way round.
    static final Position BEFORE_FLOWER_1 = new Position(FLOWER_INTAKE_POSITION_1.getX(), FLOWER_INTAKE_POSITION_1.getY() + 100, FLOWER_INTAKE_POSITION_1.getTheta());
    // From B_SHOOT_POS (facing 90), turn to Flower 1 through 0 deg, not through 180. This far from the Flower, so there is room to turn.
    static final Position TURN_TO_FLOWER_1_FROM_B = new Position(FLOWER_INTAKE_POSITION_1.getX(), FLOWER_INTAKE_POSITION_1.getY() + 140, Math.toRadians(20));
    static final Position BEFORE_FLOWER_2 = new Position(482, 2492, Math.toRadians(180));
    // From B to Flower 2, turning through 0 and -90 deg
    static final Position LEAVE_B_TO_FLOWER_2 = new Position(609, 1072, 0);
    static final Position BEFORE_FLOWER_2_FROM_B = new Position(540, 2000, Math.toRadians(-110));
    static final Position A_TO_ALLIANCE_BALLS = new Position(560, 2300, Math.toRadians(150)); // from A_SHOOT_FROM_FLOWER_2_POS
    static final Position HIVE_CLEAR_POS = new Position(809, 1037, Math.toRadians(90)); // goes around the Hive leg
    static final Position FLOWER_2_BACK_OUT = new Position(500, 2400, Math.toRadians(180)); // straight out of Flower 2, then turn

    // Where we intake the teammate's preload, front intake facing the wall. Starts as the park point: tune it here.
    // The manual puts the balls against the wall at the middle of the park zone, about y = 900.
    static final Position ALLIANCE_BALLS_POS = new Position(309, 1272, Math.toRadians(180)); // TODO-measure

    // ===================== TIMING (ms) =====================
    static final boolean FORCE_PARK = false;           // false = proof of concept: finish every shot, even past 30 s. Turn on for matches!
    static final double AUTO_LENGTH_MS = 30000;
    static final double FORCE_PARK_MS_LEFT = 2000;     // TODO-check: enough time to park from anywhere?
    static final double FIRST_SHOT_READY_MS = 4000;    // the shooter starts from a stop, so it gets longer
    static final double GARDEN_TIMEOUT_MS = 1500;
    static final double GARDEN_SPEED_SCALE = 0.5;      // into the Garden at half speed
    static final double GARDEN_INTAKE_AFTER_MS = 800;  // keep the intake on this long while driving away from the Garden
    static final double GO_TO_TIMEOUT_MS = 5000;       // give up if blocked, so the robot never keeps pushing
    static final double GARDEN_TIP_WAIT_MS = 500;      // the Garden trip is short: give the Hive time to start tipping
    static final double CHECK_HIVE_TIMEOUT_MS = 1000;
    static final double CHECK_AT_BALLS_DELAY_MS = 250; // at the teammate's balls: let the robot stop rolling before it looks
    static final double FLOWER_PUSH_IN_TIMEOUT_MS = 1000;
    static final double FLOWER_LOWER_WAIT_MS = 500;    // lower the arm once the robot is close to the Flower
    static final double FLOWER_INTAKE_MS = 800;
    static final double FLOWER_INTAKE_MS_SHOOTING = 0; // the shot taken inside the Flower keeps both intakes on, so don't wait first
    static final double ALLIANCE_BALLS_INTAKE_MS = 700; // TODO-measure: keep the intake on this long at the balls
    static final double FLOWER_LIFT_WAIT_MS = 1000;    // drive out of the Flower first, then lift the arm
    static final double INTAKE_UNTIL_STOPPED_MS = 1_000_000;

    // ===================== ROBOT PARTS =====================
    DriveTrain driveTrain;
    Follower follower;               // follows the paths, every goTo shares it
    Intake intake;
    Shooter shooter;
    Stopper stopper;
    Turret turret;
    TurretAutoAlign turretAutoAlign; // keeps the turret pointed at the target Cell
    AprilTagCalibrationAction limelightCalibration; // finds the best camera exposure during init

    KActionSet auto;                                 // every action of every branch
    final List<Action> lastShots = new ArrayList<>(); // shot 5 of every branch: when one is done, park

    @Override
    protected void initializeRobotConfig() {
        super.initializeRobotConfig();
        this.allianceColor = AllianceColor.RED;
        SharedData.setAllianceColor(allianceColor);
    }

    @Override
    protected void initializeRobot() {
        super.initializeRobot();

        DriveTrain.setInstanceNull(); // never reuse the last OpMode's drivetrain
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

        SharedData.resetHiveState(Cell.A); // nothing shot yet, so Cell A is up
        if (USE_HIVE_DETECTION) {
            startAprilTagDetection(turret);    // the Limelight watches which Cell is up
            limelightCalibration = new AprilTagCalibrationAction(
                    hardwareMap.get(Limelight3A.class, "limelight"), allianceColor, Cell.A); // Cell A is the one we start next to
        }

        intake.getFlower().getServo().setPosition(FlowerMech.UP_POS); // fits in the starting box
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        auto = new KActionSet();
        auto.setName(getClass().getSimpleName());

        WaitAction startDelay = add(new WaitAction(0), "startDelay"); // the driver picks the real time below

        // One ShooterRun for the whole auto: every shot shares it.
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        add(shooterRun, "shooterRun", startDelay);

        addShot1(startDelay); // builds the whole chart: each decision calls the methods of its two branches

        // Not in the action set: the match loop runs it instead of the auto.
        FollowPathAction goToPark = newGoTo(PARK_POSITION);
        goToPark.setName("goToPark");

        // Init: aim the turret, calibrate the Limelight, and let the driver pick the start delay.
        SetAutoDelayAction pickStartDelay = new SetAutoDelayAction(opModeUtilities, gamepad1);
        pickStartDelay.setName("pickStartDelay");
        pickStartDelay.setShowTelemetry(false); // shown below, on the same screen as the rest
        while (opModeInInit()) {
            turretAutoAlign.updateCheckDone();
            if (USE_HIVE_DETECTION) limelightCalibration.updateCheckDone();
            pickStartDelay.updateCheckDone();

            telemetry.addData("Limelight calibration", USE_HIVE_DETECTION
                    ? limelightCalibration.getStatus() // wait for DONE
                    : "OFF, always takes the hit route");
            telemetry.addData("Start delay (DPAD L/R, LB+RB = ok)", pickStartDelay.getTimeMS() + " ms"
                    + (pickStartDelay.getIsDone() ? " CONFIRMED" : ""));
            addGoalStateTelemetry();
            addOdometryTelemetry();
            telemetry.update();
        }
        startDelay.setWaitTimeMS(pickStartDelay.getTimeMS());
        if (USE_HIVE_DETECTION) stopCalibrationIfUnfinished();

        ElapsedTime matchTimer = new ElapsedTime();
        boolean parking = false;

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while this is updated

            boolean almostOutOfTime = FORCE_PARK && matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            boolean allShotsDone = lastShots.stream().anyMatch(Action::getIsDone); // only one branch ever runs
            if (!parking && (almostOutOfTime || allShotsDone)) {
                parking = true;
                stopEverythingButDrive();
                KLog.d(TAG, "parking at " + matchTimer.milliseconds() + " ms, allShotsDone=" + allShotsDone);
            }

            if (parking) {
                goToPark.updateCheckDone(); // the auto's actions are not updated any more
            } else {
                auto.updateCheckDone();
            }

            telemetry.addData("Time", "%.1f s%s", matchTimer.seconds(), parking ? "  PARKING" : "");
            addGoalStateTelemetry();
            addOdometryTelemetry();
            telemetry.update();
        }
        shooter.stop();
        cleanupRobot();
    }

    // ===================== THE CHART =====================
    // Each method runs from one decision to the next, and returns its first action so the decision can start or skip it.

    /** 0 tips. Preload at Cell A, then the Garden. */
    protected void addShot1(Action after) {
        ShootAllAction shot1 = add(newShot(Cell.A), "shot1_A", after);
        shot1.setShooterReadyTimeoutMs(FIRST_SHOT_READY_MS);
        Action garden = addGardenPickup(shot1);
        if (USE_HIVE_DETECTION) garden = add(new WaitAction(GARDEN_TIP_WAIT_MS), "waitForGardenTip", garden);

        addDecision("decideShot2", garden, Cell.A,
                addShot2AtA(),  // still up: missed
                addShot2AtB()); // tipped: 1 tip
    }

    /** 0 tips. Garden balls at Cell A, then Flower 2. */
    protected Action addShot2AtA() {
        Action shot2 = add(newShot(Cell.A), "shot2_A"); // from where the robot is
        Action flower2 = addFlowerPickup("flower2", shot2, BEFORE_FLOWER_2, FLOWER_2_POS);

        addDecision("decideShot3", flower2, Cell.A,
                addShot3AtA(),  // still up: missed
                addShot3AtB()); // tipped: 1 tip
        return shot2;
    }

    /** 1 tip. Garden balls at Cell B (its first load), Flower 1, shoot again, then the teammate's balls. */
    private Action addShot2AtB() {
        Action goToB = add(newGoToBFromGarden(), "goToShot2_B");
        addShot2AtBFromHere().setDependentActions(goToB);
        return goToB;
    }

    /** Same as addShot2AtB, but the robot is already at B_SHOOT_POS. */
    protected Action addShot2AtBFromHere() {
        Action shot2 = add(newShot(Cell.B), "shot2_B");
        Action flower1 = addFlowerPickupThenShootThere("flower1", shot2, BEFORE_FLOWER_1, FLOWER_1_POS);
        Action shot3 = add(newShot(Cell.B), "shot3_B", flower1);
        FollowPathAction goToBalls = newGoToBallsAlongWall();
        Action allianceBalls = addAllianceBallsPickup(shot3, goToBalls);

        addDecisionDuringPickup("decideShot4", goToBalls, allianceBalls, Cell.B,
                addShot4AtB(),              // still up: missed at least one
                addShot4AtAAfterTwoTips()); // tipped: 2 tips
        return shot2;
    }

    /** 0 tips. Flower 2 balls at Cell A, then the teammate's balls. */
    private Action addShot3AtA() {
        Action goToA = add(newGoToAFromFlower2(), "goToShot3_A");
        Action shot3 = add(newShot(Cell.A), "shot3_A", goToA);
        FollowPathAction goToBalls = newGoTo(A_TO_ALLIANCE_BALLS, ALLIANCE_BALLS_POS);
        Action allianceBalls = addAllianceBallsPickup(shot3, goToBalls);

        addDecisionDuringPickup("decideShot4", goToBalls, allianceBalls, Cell.B,
                addShot4AtBFirstLoad(), // tipped: 1 tip
                addShot4AtA());         // A still up: missed
        return goToA;
    }

    /** 1 tip. Flower 2 balls at Cell B (its first load), Flower 1, shoot again, then the teammate's balls. */
    private Action addShot3AtB() {
        Action goToB = add(newGoToBFromFlower2(), "goToShot3_B");
        Action shot3 = add(newShot(Cell.B), "shot3_B", goToB);
        Action flower1 = addFlowerPickupThenShootThere("flower1", shot3, BEFORE_FLOWER_1, FLOWER_1_POS);
        Action shot4 = add(newShot(Cell.B), "shot4_B", flower1);
        FollowPathAction goToBalls = newGoToBallsFromFlower1();
        Action allianceBalls = addAllianceBallsPickup(shot4, goToBalls);

        addDecisionDuringPickup("decideShot5", goToBalls, allianceBalls, Cell.B,
                addShot5(Cell.B, newGoToShoot(B_SHOOT_POS)),
                addShot5(Cell.A, newGoToShoot(A_SHOOT_POS)));
        return goToB;
    }

    /** 0 tips. Teammate's balls at Cell A, then Flower 1. */
    private Action addShot4AtA() {
        Action goToA = add(newGoToShoot(A_SHOOT_POS), "goToShot4_A");
        Action shot4 = add(newShot(Cell.A), "shot4_A", goToA);
        Action flower1 = addFlowerPickup("flower1", shot4, HIVE_CLEAR_POS, BEFORE_FLOWER_1, FLOWER_1_POS);

        addDecision("decideShot5", flower1, Cell.B,
                addLastShot(Cell.B), // already in range at Flower 1
                addShot5(Cell.A, newGoToShoot(HIVE_CLEAR_POS, A_SHOOT_POS)));
        return goToA;
    }

    /** 1 tip. Teammate's balls at Cell B, then Flower 1. The first load can't tip it, so shot 5 goes to Cell B too. */
    private Action addShot4AtBFirstLoad() {
        Action goToB = add(newGoToShoot(B_SHOOT_POS), "goToShot4_B");
        Action shot4 = add(newShot(Cell.B), "shot4_B", goToB);
        Action flower1 = addFlowerPickupThenShootThere("flower1", shot4, TURN_TO_FLOWER_1_FROM_B, FLOWER_1_POS);

        addLastShot(Cell.B, flower1); // already in range at Flower 1
        return goToB;
    }

    /** 1 tip. Teammate's balls at Cell B, which already got two loads but did not tip. Then Flower 2. */
    private Action addShot4AtB() {
        Action goToB = add(newGoToShoot(B_SHOOT_POS), "goToShot4_B");
        Action shot4 = add(newShot(Cell.B), "shot4_B", goToB);
        Action flower2 = addFlowerPickup("flower2", shot4, LEAVE_B_TO_FLOWER_2, BEFORE_FLOWER_2_FROM_B, FLOWER_2_POS);

        addDecision("decideShot5", flower2, Cell.A,
                addShot5(Cell.A, newGoToAFromFlower2()),
                addShot5(Cell.B, newGoToBFromFlower2()));
        return goToB;
    }

    /** 2 tips. Teammate's balls at Cell A, empty again, then Flower 2. The first load can't tip it, so shot 5 goes to Cell A too. */
    private Action addShot4AtAAfterTwoTips() {
        Action goToA = add(newGoToShoot(newLineTo(A_SHOOT_POS)), "goToShot4_A");
        Action shot4 = add(newShot(Cell.A), "shot4_A", goToA);
        Action flower2 = addFlowerPickup("flower2", shot4, BEFORE_FLOWER_2, FLOWER_2_POS);

        addShot5(Cell.A, newGoToABackwardFromFlower2()).setDependentActions(flower2);
        return goToA;
    }

    /** Drives to the last shot and takes it. Returns the drive. */
    private Action addShot5(Cell cell, KActionSet goToShoot) {
        add(goToShoot, "goToShot5_" + cell);
        addLastShot(cell, goToShoot);
        return goToShoot;
    }

    /** The last shot, from where the robot is. The match loop parks when it is done. */
    private Action addLastShot(Cell cell, Action... after) {
        ShootAllAction shot5 = add(newShot(cell), "shot5_" + cell, after);
        lastShots.add(shot5);
        return shot5;
    }

    /**
     * Looks at lookCell, then runs ifUp if that Cell is up, or ifDown if the other one is.
     * lookCell is the Cell on the robot's side of the field: the camera can only check that one.
     *
     * With USE_HIVE_DETECTION off it does not look: it always runs ifDown. On the route where every shot goes in,
     * lookCell is the Cell we just filled, so "down" means it tipped.
     */
    private void addDecision(String name, Action after, Cell lookCell, Action ifUp, Action ifDown) {
        addDecision(name, after, 0, after, lookCell, ifUp, ifDown);
    }

    /** Same, but looks while the balls are still coming in: from when the robot is at the balls. Decides once the pickup is done too. */
    private void addDecisionDuringPickup(String name, Action atBalls, Action pickup, Cell lookCell, Action ifUp, Action ifDown) {
        addDecision(name, atBalls, CHECK_AT_BALLS_DELAY_MS, pickup, lookCell, ifUp, ifDown);
    }

    private void addDecision(String name, Action lookAfter, double lookDelayMs, Action after, Cell lookCell, Action ifUp, Action ifDown) {
        if (!USE_HIVE_DETECTION) {
            DecideBranchAction alwaysHit = add(new DecideBranchAction(() -> false, ifUp, ifDown), name, after);
            ifUp.setDependentActions(alwaysHit);
            ifDown.setDependentActions(alwaysHit);
            return;
        }

        CheckHiveStateAction checkHive = add(CheckHiveStateAction.untilKnown(lookCell, CHECK_HIVE_TIMEOUT_MS).setDelayMS(lookDelayMs),
                name + "_check", lookAfter);
        DecideBranchAction decide = add(new DecideBranchAction(
                () -> checkHive.getActionResult().get() == lookCell, ifUp, ifDown), name, checkHive, after);
        ifUp.setDependentActions(decide);
        ifDown.setDependentActions(decide);
    }

    // ===================== PICKUPS =====================
    // Each one returns its last action: when that is done, the balls are in and the intake is off.

    /**
     * Into the Garden with the intake on. With USE_HIVE_DETECTION it then backs out to GARDEN_SHOOT_POS to look at Cell A.
     * Without it the next drive starts right away, and the intake stops on the way.
     */
    protected Action addGardenPickup(Action after) {
        IntakeFullAction intakeGarden = add(newIntakeBothSides(), "intakeGarden", after);

        Action goToGarden = add(newGoTo(GARDEN_POS).setTimeoutMs(GARDEN_TIMEOUT_MS).setSpeedScale(GARDEN_SPEED_SCALE),
                "goToGarden", after);
        if (!USE_HIVE_DETECTION) {
            Action keepIntaking = add(new WaitAction(GARDEN_INTAKE_AFTER_MS), "keepIntakingGarden", goToGarden);
            add(new IntakeStop(intakeGarden), "stopIntakeGarden", keepIntaking);
            return goToGarden;
        }
        Action goToGardenShoot = add(newGoTo(GARDEN_SHOOT_POS).setTimeoutMs(GARDEN_TIMEOUT_MS), "goToGardenShoot", goToGarden);

        return add(new IntakeStop(intakeGarden), "stopIntakeGarden", goToGardenShoot);
    }

    /**
     * Drives through the points to a Flower with the Flower's intake side on, pushes in, and lowers the arm.
     * Same steps as FullFlowerAction, which still drives with the old pure pursuit.
     */
    private Action addFlowerPickup(String name, Action after, Position... points) {
        return addFlowerPickup(name, FLOWER_INTAKE_MS, after, points);
    }

    /** Done as soon as the robot is in the Flower and the arm is down: the next shot takes the balls in while it shoots. */
    private Action addFlowerPickupThenShootThere(String name, Action after, Position... points) {
        return addFlowerPickup(name, FLOWER_INTAKE_MS_SHOOTING, after, points);
    }

    private Action addFlowerPickup(String name, double intakeMs, Action after, Position... points) {
        KActionSet flower = add(new KActionSet(), name, after);

        IntakeFullAction intakeFlower = addTo(flower, new IntakeFullAction(stopper,
                intake.getModule(ModuleConfig.FLOWER_SIDE), INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower), "intakeFlower");
        Action goToFlower = addTo(flower, newGoTo(points), "goToFlower");
        Action pushIn = addTo(flower, newFlowerPushIn(), "pushIn", goToFlower);
        Action waitForBalls = addTo(flower, new WaitAction(intakeMs), "waitForBalls", pushIn);
        addTo(flower, new IntakeStop(intakeFlower), "stopIntake", waitForBalls);

        // Down, up a little, and down again: shakes the balls loose.
        Action lower = addTo(flower, new FlowerMoveAction(intake, FLOWER_LOWER_WAIT_MS, FlowerMech.DOWN_POS), "lowerFlower");
        Action hover = addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.HOVER_POS), "hoverFlower", lower);
        addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "lowerFlowerAgain", hover);
        return flower;
    }

    /** The teammate's preload: drive to it with the intake on, and stay there until the balls are in. */
    private Action addAllianceBallsPickup(Action after, FollowPathAction pathToBalls) {
        add(new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS), "liftFlower", after);
        IntakeFullAction intakeAllianceBalls = add(newIntakeBothSides(), "intakeAllianceBalls", after);
        Action goToAllianceBalls = add(pathToBalls, "goToAllianceBalls", after);
        Action waitForBalls = add(new WaitAction(ALLIANCE_BALLS_INTAKE_MS), "waitForAllianceBalls", goToAllianceBalls);
        return add(new IntakeStop(intakeAllianceBalls), "stopIntakeAllianceBalls", waitForBalls);
    }

    // ===================== BUILDING BLOCKS =====================

    /** Names the action, makes it wait for 'after' (nothing = a decision sets that later), and adds it to the auto. */
    protected <T extends Action> T add(T action, String name, Action... after) {
        return addTo(auto, action, name, after);
    }

    /** Same as add, but into a smaller set of actions. */
    private <T extends Action> T addTo(KActionSet set, T action, String name, Action... after) {
        action.setName(name);
        action.setDependentActions(after);
        set.addAction(action);
        return action;
    }

    protected ShootAllAction newShot(Cell cell) {
        ShootAllAction shot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shot.setTargetPoint(ShooterConfig.targetPoint(cell));
        return shot;
    }

    /** A path from wherever the robot is when it starts, through the points. */
    private FollowPathAction newGoTo(Position... points) {
        FollowPathAction goTo = new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS);
        for (Position point : points) {
            goTo.addPoint(point.getX(), point.getY(), Math.toDegrees(point.getTheta()));
        }
        return goTo;
    }

    /** A Bezier curve from wherever the robot is when it starts to the end, pulled toward one or two points it does not touch. */
    private FollowPathAction newCurveTo(Heading heading, Position end, Position... pullToward) {
        List<Vector2d> points = new ArrayList<>();
        for (Position point : pullToward) points.add(KalipsoFrame.toPedro(point).position());
        points.add(KalipsoFrame.toPedro(end).position());
        return new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS).setPath(robot -> Path.from(robot)
                .bezierTo(heading, points.toArray(new Vector2d[0])));
    }

    /** A path to a shooting spot that also lifts the Flower arm on the way. */
    protected KActionSet newGoToShoot(Position... points) {
        return newGoToShoot(newGoTo(points));
    }

    private KActionSet newGoToShoot(FollowPathAction path) {
        KActionSet goToShoot = new KActionSet();
        addTo(goToShoot, path, "goTo");
        addTo(goToShoot, new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS), "liftFlower");
        return goToShoot;
    }

    protected KActionSet newGoToBFromGarden() {
        // Drives forward, so it reaches B facing Flower 1. Backward, the turret swung all the way round on the way.
        if (USE_HIVE_DETECTION) return newGoToShoot(newCurveTo(Heading.tangent(), B_SHOOT_POS, new Position(215.7, 1803.4, 0)));
        // Right from the Garden: straight back off the wall first, then around Flower 2 and the Hive leg.
        return newGoToShoot(newCurveTo(Heading.tangent(), B_SHOOT_POS, new Position(750, 3378, 0), new Position(500, 1800, 0)));
    }

    private KActionSet newGoToAFromFlower2() {
        return newGoToShoot(FLOWER_2_BACK_OUT, A_SHOOT_FROM_FLOWER_2_POS);
    }

    /** Backs out of Flower 2 and all the way to Cell A's spot along two straight lines, with its back to where it drives. */
    private KActionSet newGoToABackwardFromFlower2() {
        Heading backward = Heading.tangent().plus(Math.PI);
        return newGoToShoot(new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS).setPath(robot -> Path.from(robot)
                .lineTo(backward, KalipsoFrame.toPedro(FLOWER_2_BACK_OUT).position())
                .lineTo(backward, KalipsoFrame.toPedro(A_SHOOT_POS).position())));
    }

    private KActionSet newGoToBFromFlower2() {
        return newGoToShoot(FLOWER_2_BACK_OUT, new Position(437, 2060, Math.toRadians(-90)), B_SHOOT_FROM_FLOWER_2_POS);
    }

    /** Done turning halfway: the aim crosses straight behind the robot once, early. Turning all the way along crossed it up to three times. */
    private FollowPathAction newGoToBallsFromFlower1() {
        return newCurveTo(turnTo(180, 2), ALLIANCE_BALLS_POS, new Position(1133.6, 1327.8, 0));
    }

    /** Curves into the corner and then drives along the wall, always facing the way it drives, so it takes in the balls parallel to the wall. */
    private FollowPathAction newGoToBallsAlongWall() {
        return newCurveTo(Heading.tangent(), new Position(191.6, 1291.8, 0), new Position(173.7, 237.4, 0));
    }

    /** A straight line from wherever the robot is when it starts, facing the way it drives. The heading of 'end' is not used. */
    private FollowPathAction newLineTo(Position end) {
        return new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS).setPath(robot -> Path.from(robot)
                .lineTo(Heading.tangent(), KalipsoFrame.toPedro(end).position()));
    }

    /** Turns the short way to our heading, done after 1/speedUp of the path. Path headings are the other way round from ours. */
    private static Heading turnTo(double headingDeg, double speedUp) {
        return (progress, start, onPath) ->
                Heading.linearTo(Math.toRadians(-headingDeg)).at(Math.min(1, progress * speedUp), start, onPath);
    }

    /** Straight forward into the Flower. */
    private MoveStraightPIDAction newFlowerPushIn() {
        MoveStraightPIDAction pushIn = new MoveStraightPIDAction(driveTrain, FLOWER_PUSH_IN_MM);
        pushIn.setTimeoutMS(FLOWER_PUSH_IN_TIMEOUT_MS);
        pushIn.setFinishOnPass(true); // going too deep is fine: driving back would pull the robot out
        return pushIn;
    }

    private IntakeFullAction newIntakeBothSides() {
        return new IntakeFullAction(stopper, intake, INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower);
    }

    /** START came before the calibration was done: stop it, and put the last saved camera settings back. */
    private void stopCalibrationIfUnfinished() {
        if (limelightCalibration.getIsDone()) return;

        limelightCalibration.cancel();
        File savedSettings = LimelightAprilTagCamera.latestExposureFile();
        if (savedSettings == null) {
            KLog.d(TAG, "calibration unfinished at START, no saved settings to go back to");
            return;
        }
        // On its own thread: talking to the Limelight is slow, and the auto must not wait for it.
        new Thread(() -> {
            try {
                LimelightAprilTagCamera.applyCameraFile(savedSettings);
                KLog.d(TAG, "calibration unfinished at START, camera back to " + savedSettings.getName());
            } catch (Exception e) {
                KLog.d(TAG, "calibration unfinished at START, could not set the camera back: " + e);
            }
        }).start();
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
        SharedData.stopHiveLook(); // a Hive check cut off by the park must not keep looking
    }
}
