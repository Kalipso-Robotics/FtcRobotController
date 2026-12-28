package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.PARK_POSITION;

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
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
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
import java.util.function.Function;

/**
 * AdaptiveBranchingSoloAuto with the same chart, but faster paths.
 *
 * PLACE THE ROBOT THE OTHER WAY ROUND: the back (the side without the Flower arm) faces the Garden.
 *
 * USE_HIVE_DETECTION is off, so this is a rigid auto: it never looks at the Hive and always drives the same route.
 * The chart below is what it does with detection on.
 *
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
 */
@Autonomous(name = "FastAdaptiveSoloAuto", group = "Auto")
public class FastAdaptiveSoloAuto extends KOpMode {
    private static final String TAG = "FastAdaptiveSoloAuto";

    // ===================== HIVE DETECTION =====================
    // true  = look at the Hive with the Limelight, and pick each branch by which Cell is up.
    // false = never look and never wait for it: act as if every shot went in. Always the same route:
    //         A, B, B, A, A (preload, Garden, Flower 1, teammate's balls, Flower 2).
    static final boolean USE_HIVE_DETECTION = false;

    // ===================== FIELD SPOTS (mm, theta in RADIANS) =====================
    static final Position ROBOT_START_POS = new Position(TwoTipSoloAuto.ROBOT_START_POS.getX(), TwoTipSoloAuto.ROBOT_START_POS.getY(), 0);
    static final Position GARDEN_POS = new Position(210, 3378, 0); // drives in backward
    // 50 mm farther from the Flower than TwoTipSoloAuto's spot, so the push in has more room
    static final Position FLOWER_1_POS = new Position(FLOWER_INTAKE_POSITION_1.getX(), FLOWER_INTAKE_POSITION_1.getY() + 50, FLOWER_INTAKE_POSITION_1.getTheta());
    static final Position FLOWER_2_POS = new Position(532, 2392, Math.toRadians(180)); // the Flower arm is on the front, so face the Flower
    static final double FLOWER_PUSH_IN_MM = 300; // from the Flower spot, straight forward into the Flower
    // Where we intake the teammate's preload. The manual puts the balls against the wall at the middle of the park zone, about y = 900.
    static final Position ALLIANCE_BALLS_POS = new Position(309, 1272, Math.toRadians(180)); // TODO-measure

    // Where we shoot from. The turret aims, so no path has to end at a heading. Cell B is also shot from FLOWER_1_POS.
    // Keep them 900 mm or more from the Cell (the lookup table starts at 847) and less than 40 deg off its front.
    static final Position LOOK_POS = new Position(780, 3020, 0); // looks at Cell A after the Garden, and shoots again from here if it missed // TODO-measure
    static final Position A_SHOOT_POS = new Position(917, 2884, 0); // TODO-measure
    static final Position A_SHOOT_FROM_FLOWER_2_POS = new Position(913, 2888, 0); // TODO-measure
    static final Position B_SHOOT_POS = new Position(900, 750, 0); // TODO-measure
    static final Position B_SHOOT_FROM_FLOWER_2_POS = new Position(710, 534, 0); // TODO-measure

    // ===================== PATHS =====================
    // Each starts wherever the robot is. at(x, y) are points that pull the curve and are never touched.
    // Found by timing the real follower in simulation. // TODO-measure
    // The Hive has metal supports on the floor: the robot's body stays 90 mm or more from them on every path. Check that again after moving a point.
    static final Heading BACKWARD = Heading.tangent().plus(Math.PI); // the back points along the path
    static final double FLOWER_2_OUT_X = 450; // straight back out of Flower 2 to here before turning

    static final Function<Pose2d, Path> GARDEN_TO_LOOK = curve(Heading.tangent(), LOOK_POS, at(800, 3425));
    static final Function<Pose2d, Path> LOOK_TO_FLOWER_1 = curve(Heading.tangent(), FLOWER_1_POS, at(410, 1400), at(1209, 862));
    static final Function<Pose2d, Path> LOOK_TO_FLOWER_2 = curve(Heading.tangent(), FLOWER_2_POS, at(782, 2452), at(689, 2392));
    static final Function<Pose2d, Path> GARDEN_TO_FLOWER_1 = curve(Heading.tangent(), FLOWER_1_POS, at(901, 2254), at(660, 500), at(1234, 1266));

    // The front faces the balls, so the robot can back up to Cell A and then drive forward into Flower 2.
    // -168 and 172, not 180: facing the wall squarely, the turret aims at Cell B right at its limit and can swing all the way round.
    static final Function<Pose2d, Path> FLOWER_1_TO_BALLS = curve(turnTo(-168, 1.3), ALLIANCE_BALLS_POS, at(1209, 931), at(954, 700), at(300, 1561));
    static final Function<Pose2d, Path> A_TO_BALLS = curve(turnTo(172, 1.5), ALLIANCE_BALLS_POS, at(650, 2200));

    static final Function<Pose2d, Path> BALLS_TO_A = curve(BACKWARD, A_SHOOT_POS, at(598, 1300), at(635, 1900));
    static final Function<Pose2d, Path> A_TO_FLOWER_2 = curve(Heading.tangent(), FLOWER_2_POS, at(801, 2521), at(834, 2392));
    static final Function<Pose2d, Path> BALLS_TO_B = curve(turnTo(90, 1.5), B_SHOOT_POS, at(362, 698), at(1091, 640));
    static final Function<Pose2d, Path> B_TO_FLOWER_2 = curve(Heading.tangent(), FLOWER_2_POS, at(819, 1808), at(788, 2392));
    static final Function<Pose2d, Path> BALLS_TO_LAST_B = curve(BACKWARD, B_SHOOT_POS, at(418, 1246), at(300, 1305));

    static final Function<Pose2d, Path> BALLS_TO_FLOWER_1 = curve(turnTo(-90, 1.25), FLOWER_1_POS, at(1300, 365), at(1209, 978));
    static final Function<Pose2d, Path> A_TO_FLOWER_1 = curve(Heading.tangent(), FLOWER_1_POS, at(595, 900), at(1209, 962));

    // Out of a Flower, backward
    static final Function<Pose2d, Path> FLOWER_1_TO_A = curve(Heading.hold(), A_SHOOT_POS, at(1209, 815), at(526, 700), at(900, 1708));
    static final Function<Pose2d, Path> FLOWER_2_TO_A = curve(BACKWARD, A_SHOOT_FROM_FLOWER_2_POS, at(705, 2392), at(677, 2338));
    static final Function<Pose2d, Path> FLOWER_2_TO_B = outOfFlower2Then(Heading.hold(), B_SHOOT_FROM_FLOWER_2_POS, at(882, 2309));
    static final Function<Pose2d, Path> FLOWER_2_TO_FLOWER_1 = outOfFlower2Then(Heading.tangent(), FLOWER_1_POS, at(532, 1490), at(1207, 825));

    // After FLOWER_2_TO_A the robot already faces the park zone, so holding its heading is driving straight ahead.
    static final Function<Pose2d, Path> TO_PARK = curve(Heading.hold(), PARK_POSITION);

    /** A Bezier curve to the end, pulled toward the points it does not touch. */
    private static Function<Pose2d, Path> curve(Heading heading, Position end, Position... pullToward) {
        return robot -> Path.from(robot).bezierTo(heading, curvePoints(end, pullToward));
    }

    /** Straight back out of Flower 2 first, so the robot does not turn inside it. */
    private static Function<Pose2d, Path> outOfFlower2Then(Heading heading, Position end, Position... pullToward) {
        return robot -> Path.from(robot)
                .lineTo(Heading.hold(), KalipsoFrame.toPedro(at(FLOWER_2_OUT_X, FLOWER_2_POS.getY())).position())
                .bezierTo(heading, curvePoints(end, pullToward));
    }

    private static Vector2d[] curvePoints(Position end, Position... pullToward) {
        List<Vector2d> points = new ArrayList<>();
        for (Position point : pullToward) points.add(KalipsoFrame.toPedro(point).position());
        points.add(KalipsoFrame.toPedro(end).position());
        return points.toArray(new Vector2d[0]);
    }

    private static Position at(double x, double y) {
        return new Position(x, y, 0);
    }

    /** Turns the short way to our heading, done after 1/speedUp of the path. Path headings are the other way round from ours. */
    private static Heading turnTo(double headingDeg, double speedUp) {
        return (progress, start, onPath) ->
                Heading.linearTo(Math.toRadians(-headingDeg)).at(Math.min(1, progress * speedUp), start, onPath);
    }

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
    static final double FLOWER_LOWER_WAIT_MS = 1000;   // lower the arm once the robot is close to the Flower
    static final double FLOWER_LOWER_AT_FLOWER_MS = 400; // same, when the robot shot from the Flower spot and is already there // TODO-measure
    static final double FLOWER_INTAKE_MS = 800;
    static final double ALLIANCE_BALLS_INTAKE_MS = 500; // TODO-measure: keep the intake on this long at the balls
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
        FollowPathAction goToPark = newGoTo(TO_PARK);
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
    private void addShot1(Action after) {
        ShootAllAction shot1 = add(newShot(Cell.A), "shot1_A", after);
        shot1.setShooterReadyTimeoutMs(FIRST_SHOT_READY_MS);
        Action garden = addGardenPickup(shot1);
        if (USE_HIVE_DETECTION) garden = add(new WaitAction(GARDEN_TIP_WAIT_MS), "waitForGardenTip", garden);

        addDecision("decideShot2", garden, Cell.A,
                addShot2AtA(),  // still up: missed
                addShot2AtB()); // tipped: 1 tip
    }

    /** 0 tips. Garden balls at Cell A, then Flower 2. */
    private Action addShot2AtA() {
        Action shot2 = add(newShot(Cell.A), "shot2_A"); // from where the robot is
        Action flower2 = addFlowerPickup("flower2", shot2, newGoTo(LOOK_TO_FLOWER_2), FLOWER_LOWER_WAIT_MS);

        addDecision("decideShot3", flower2, Cell.A,
                addShot3AtA(),  // still up: missed
                addShot3AtB()); // tipped: 1 tip
        return shot2;
    }

    /** 1 tip. Garden balls at Cell B (its first load) from the Flower 1 spot, Flower 1, shoot again, then the teammate's balls. */
    private Action addShot2AtB() {
        Action leave = addLeave("leaveForShot2");
        Action shot2 = addShotAfterDrive("shot2", Cell.B, leave, USE_HIVE_DETECTION ? LOOK_TO_FLOWER_1 : GARDEN_TO_FLOWER_1);
        Action flower1 = addFlowerPickup("flower1", shot2, newGoToFlower1Spot(), FLOWER_LOWER_AT_FLOWER_MS);
        Action shot3 = add(newShot(Cell.B), "shot3_B", flower1);
        FollowPathAction goToBalls = newGoTo(FLOWER_1_TO_BALLS);
        Action allianceBalls = addAllianceBallsPickup(shot3, goToBalls);

        addDecisionDuringPickup("decideShot4", goToBalls, allianceBalls, Cell.B,
                addShot4AtB(),              // still up: missed at least one
                addShot4AtAAfterTwoTips()); // tipped: 2 tips
        return leave;
    }

    /** 0 tips. Flower 2 balls at Cell A, then the teammate's balls. */
    private Action addShot3AtA() {
        Action leave = addLeave("leaveForShot3_A");
        Action shot3 = addShotAfterDrive("shot3", Cell.A, leave, FLOWER_2_TO_A);
        FollowPathAction goToBalls = newGoTo(A_TO_BALLS);
        Action allianceBalls = addAllianceBallsPickup(shot3, goToBalls);

        addDecisionDuringPickup("decideShot4", goToBalls, allianceBalls, Cell.B,
                addShot4AtBFirstLoad(), // tipped: 1 tip
                addShot4AtA());         // A still up: missed
        return leave;
    }

    /** 1 tip. Flower 2 balls at Cell B (its first load) from the Flower 1 spot, Flower 1, shoot again, then the teammate's balls. */
    private Action addShot3AtB() {
        Action leave = addLeave("leaveForShot3_B");
        Action shot3 = addShotAfterDrive("shot3", Cell.B, leave, FLOWER_2_TO_FLOWER_1);
        Action flower1 = addFlowerPickup("flower1", shot3, newGoToFlower1Spot(), FLOWER_LOWER_AT_FLOWER_MS);
        Action shot4 = add(newShot(Cell.B), "shot4_B", flower1);
        FollowPathAction goToBalls = newGoTo(FLOWER_1_TO_BALLS);
        Action allianceBalls = addAllianceBallsPickup(shot4, goToBalls);

        addDecisionDuringPickup("decideShot5", goToBalls, allianceBalls, Cell.B,
                addShot5(Cell.B, BALLS_TO_LAST_B),
                addShot5(Cell.A, BALLS_TO_A));
        return leave;
    }

    /** 0 tips. Teammate's balls at Cell A, then Flower 1. */
    private Action addShot4AtA() {
        Action leave = addLeave("leaveForShot4_A");
        Action shot4 = addShotAfterDrive("shot4", Cell.A, leave, BALLS_TO_A);
        Action flower1 = addFlowerPickup("flower1", shot4, newGoTo(A_TO_FLOWER_1), FLOWER_LOWER_WAIT_MS);

        addDecision("decideShot5", flower1, Cell.B,
                addLastShot(Cell.B), // already in range at Flower 1
                addShot5(Cell.A, FLOWER_1_TO_A));
        return leave;
    }

    /** 1 tip. Teammate's balls at Cell B from the Flower 1 spot, then Flower 1. The first load can't tip it, so shot 5 goes to Cell B too. */
    private Action addShot4AtBFirstLoad() {
        Action leave = addLeave("leaveForShot4_B");
        Action shot4 = addShotAfterDrive("shot4", Cell.B, leave, BALLS_TO_FLOWER_1);
        Action flower1 = addFlowerPickup("flower1", shot4, newGoToFlower1Spot(), FLOWER_LOWER_AT_FLOWER_MS);

        addLastShot(Cell.B, flower1); // already in range at Flower 1
        return leave;
    }

    /** 1 tip. Teammate's balls at Cell B, which already got two loads but did not tip. Then Flower 2. */
    private Action addShot4AtB() {
        Action leave = addLeave("leaveForShot4_B");
        Action shot4 = addShotAfterDrive("shot4", Cell.B, leave, BALLS_TO_B);
        Action flower2 = addFlowerPickup("flower2", shot4, newGoTo(B_TO_FLOWER_2), FLOWER_LOWER_WAIT_MS);

        addDecision("decideShot5", flower2, Cell.A,
                addShot5(Cell.A, FLOWER_2_TO_A),
                addShot5(Cell.B, FLOWER_2_TO_B));
        return leave;
    }

    /** 2 tips. Teammate's balls at Cell A, empty again, then Flower 2. The first load can't tip it, so shot 5 goes to Cell A too. */
    private Action addShot4AtAAfterTwoTips() {
        Action leave = addLeave("leaveForShot4_A");
        Action shot4 = addShotAfterDrive("shot4", Cell.A, leave, BALLS_TO_A);
        Action flower2 = addFlowerPickup("flower2", shot4, newGoTo(A_TO_FLOWER_2), FLOWER_LOWER_WAIT_MS);

        addShot5(Cell.A, FLOWER_2_TO_A).setDependentActions(flower2);
        return leave;
    }

    /** Drives to the last shot and takes it. Returns the first action. */
    private Action addShot5(Cell cell, Function<Pose2d, Path> path) {
        Action leave = addLeave("leaveForShot5_" + cell);
        lastShots.add(addShotAfterDrive("shot5", cell, leave, path));
        return leave;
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
     * Backward into the Garden with the intake on. With USE_HIVE_DETECTION it then drives to LOOK_POS to look at Cell A.
     * Without it the next drive starts right away, and the intake stops on the way.
     */
    private Action addGardenPickup(Action after) {
        IntakeFullAction intakeGarden = add(newIntakeBothSides(), "intakeGarden", after);

        Action goToGarden = add(newGoToPoint(GARDEN_POS).setTimeoutMs(GARDEN_TIMEOUT_MS).setSpeedScale(GARDEN_SPEED_SCALE),
                "goToGarden", after);
        if (!USE_HIVE_DETECTION) {
            Action keepIntaking = add(new WaitAction(GARDEN_INTAKE_AFTER_MS), "keepIntakingGarden", goToGarden);
            add(new IntakeStop(intakeGarden), "stopIntakeGarden", keepIntaking);
            return goToGarden;
        }
        Action goToLook = add(newGoTo(GARDEN_TO_LOOK), "goToLook", goToGarden);

        return add(new IntakeStop(intakeGarden), "stopIntakeGarden", goToLook);
    }

    /**
     * Drives to a Flower with the Flower's intake side on, pushes in, and lowers the arm lowerWaitMs after the start.
     * Same steps as FullFlowerAction, which still drives with the old pure pursuit.
     */
    private Action addFlowerPickup(String name, Action after, FollowPathAction pathToFlower, double lowerWaitMs) {
        KActionSet flower = add(new KActionSet(), name, after);

        IntakeFullAction intakeFlower = addTo(flower, new IntakeFullAction(stopper,
                intake.getModule(ModuleConfig.FLOWER_SIDE), INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower), "intakeFlower");
        Action goToFlower = addTo(flower, pathToFlower, "goToFlower");
        Action pushIn = addTo(flower, newFlowerPushIn(), "pushIn", goToFlower);
        Action waitForBalls = addTo(flower, new WaitAction(FLOWER_INTAKE_MS), "waitForBalls", pushIn);
        addTo(flower, new IntakeStop(intakeFlower), "stopIntake", waitForBalls);

        // Down, up a little, and down again: shakes the balls loose.
        Action lower = addTo(flower, new FlowerMoveAction(intake, lowerWaitMs, FlowerMech.DOWN_POS), "lowerFlower");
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
    private <T extends Action> T add(T action, String name, Action... after) {
        return addTo(auto, action, name, after);
    }

    /** Same as add, but into a smaller set of actions. */
    private <T extends Action> T addTo(KActionSet set, T action, String name, Action... after) {
        action.setName(name);
        action.setDependentActions(after);
        set.addAction(action);
        return action;
    }

    private ShootAllAction newShot(Cell cell) {
        ShootAllAction shot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shot.setTargetPoint(ShooterConfig.targetPoint(cell));
        return shot;
    }

    private FollowPathAction newGoTo(Function<Pose2d, Path> path) {
        return new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS).setPath(path);
    }

    /** Straight to a point, turning on the way. */
    private FollowPathAction newGoToPoint(Position point) {
        return new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS)
                .addPoint(point.getX(), point.getY(), Math.toDegrees(point.getTheta()));
    }

    /** We shoot at Cell B from the Flower 1 spot, so this is done right away unless the robot got pushed off it. */
    private FollowPathAction newGoToFlower1Spot() {
        return newGoToPoint(FLOWER_1_POS);
    }

    /** The first action of a branch: the decision before it starts it, and the drive and the arm start after it. */
    private Action addLeave(String name) {
        return add(new WaitAction(0), name);
    }

    /** Drives the path and shoots. The Flower arm lifts on the way, and the shot does not wait for it. */
    private ShootAllAction addShotAfterDrive(String name, Cell cell, Action leave, Function<Pose2d, Path> path) {
        add(new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS), name + "_" + cell + "_liftFlower", leave);
        Action drive = add(newGoTo(path), name + "_" + cell + "_goTo", leave);
        return add(newShot(cell), name + "_" + cell, drive);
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
