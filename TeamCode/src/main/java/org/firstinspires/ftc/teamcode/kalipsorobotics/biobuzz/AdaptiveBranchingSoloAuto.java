package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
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
 *   |                |- A still up -> shot 3: A, Flower 1
 *   |                |                |- A still up -> shot 4: A, decide, alliance balls -> shot 5: A or B
 *   |                |                '- tipped     -> shot 4: B, alliance balls         -> shot 5: B
 *   |                '- tipped     -> shot 3: B, Flower 1, shot 4: B, decide, alliance balls -> shot 5: A or B
 *   '- tipped     -> shot 2: B, Flower 1, shot 3: B, Flower 2
 *                    |- B still up -> shot 4: B, decide, alliance balls -> shot 5: A or B
 *                    '- tipped     -> shot 4: A, alliance balls         -> shot 5: A
 *
 * The alliance balls are always last: the teammate's preload, in front of the teammate's robot. We intake them, then give
 * that robot a short push: into the high-y end of the park zone, and off the wall. Every path after that goes around it,
 * and we park in the open low-y end.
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
    //         A, B, B, A, A (preload, Garden, Flower 1, Flower 2, alliance balls).
    static final boolean USE_HIVE_DETECTION = true;

    // ===================== FIELD SPOTS (mm, theta in RADIANS) =====================
    static final Position GARDEN_POS = new Position(240, 3378, Math.toRadians(0)); // the robot touches the Garden at about x 252. At 210 it never got within 50 mm, and waited for the timeout
    // 50 mm farther from the Flower than TwoTipSoloAuto's spot, so the push in has more room
    // Not straight at the Flower (-90): the turret stops at about 164 deg, and Cell B needs about 168 from there, so every shot
    // waited 3 s for the turret and then missed to the side. At -80 it needs about 156.
    static final double FLOWER_1_HEADING_DEG = -80; // TODO-check on the robot: does the arm still get the balls out at this angle?
    static final Position FLOWER_1_POS = beforeFlower1(0);
    static final Position FLOWER_2_POS = new Position(532, 2392, Math.toRadians(180)); // the Flower arm is on the front, so face the Flower
    static final double FLOWER_PUSH_IN_MM = 300; // from the Flower spot, straight forward into the Flower

    // Where we shoot from
    static final Position GARDEN_SHOOT_POS = new Position(ROBOT_START_POS.getX() + 100, ROBOT_START_POS.getY(), Math.toRadians(180));
    static final Position A_SHOOT_POS = new Position(787, 3300, Math.toRadians(90)); // TODO-measure: 300 mm off the back wall
    // From Flower 2: the robot already faces 180 there. Turning to 90 takes the aim past straight behind the robot, and the
    // turret would swing all the way round just before the shot.
    static final Position A_SHOOT_FROM_FLOWER_2_POS = new Position(A_SHOOT_POS.getX(), A_SHOOT_POS.getY(), Math.toRadians(180));
    // From the alliance balls: still facing -90 like there, so neither the robot nor the turret has to turn round
    static final Position A_SHOOT_FROM_BALLS_POS = new Position(A_SHOOT_POS.getX(), A_SHOOT_POS.getY(), Math.toRadians(-90));
    // On the route where every shot goes in (KAutos V13): where it ends up when it drives forward in one line after its push
    static final Position A_SHOOT_AFTER_SIDEWAYS_PUSH_POS = new Position(660.9, 3184.9, Math.toRadians(76));
    // Every shot at Cell B before Flower 1: on the line into Flower 1 and already facing it, so from here it is straight forward.
    // 2026-12-27: y 100 mm lower than it was (651), so negative: 51.5 mm past FLOWER_1_POS.
    static final double B_SHOOT_TO_FLOWER_1_MM = 50 - 100 / Math.sin(Math.toRadians(-FLOWER_1_HEADING_DEG));
    static final Position B_SHOOT_FACING_FLOWER_1_POS = beforeFlower1(B_SHOOT_TO_FLOWER_1_MM);

    // The curve from the Garden to B, drawn in KAutos (V11): three points that pull it, then where it ends (their headings are
    // not used). The robot faces along it, so it ends straight in front of Flower 1 (-90).
    static final Position[] GARDEN_TO_B = {new Position(750, 3378, 0), new Position(529.8, 1278.1, 0),
            new Position(1202.3, 1242.6, 0), new Position(1202.3, 432.6, 0)};
    // From there straight into Flower 1, as deep as from B_SHOOT_FACING_FLOWER_1_POS
    static final double GARDEN_TO_B_PUSH_IN_MM = GARDEN_TO_B[3].getY() - (FLOWER_INTAKE_POSITION_1.getY() + 50 - FLOWER_PUSH_IN_MM);
    static final Position B_SHOOT_FROM_GARDEN_POS = new Position(GARDEN_TO_B[3].getX(), GARDEN_TO_B[3].getY(), Math.toRadians(-90));
    // Where the robot really stands when it shoots inside Flower 1: it can't get all the way in, and the Flower squares it up
    static final Position IN_FLOWER_1_POS = new Position(1185, 365, Math.toRadians(-90)); // from the 2026-12-27 runs
    // With USE_HIVE_DETECTION the curve is another one, which does not end at -90 by itself: turn to it bit by bit.
    static final Heading GARDEN_SHOOT_TO_B_HEADING = (progress, start, onPath) ->
            onPath.heading + progress * Heading.turn(onPath.heading, Math.PI / 2); // path headings are the other way round from ours

    // Points on the way, so the robot does not hit anything.
    // Their headings also keep the aim from crossing straight behind the robot, where the turret swings all the way round.
    static final Position BEFORE_FLOWER_1 = beforeFlower1(50);
    static final Position FLOWER_1_BACK_OUT = FLOWER_1_POS; // straight out of Flower 1 first
    static final Position BEFORE_FLOWER_2 = new Position(482, 2492, Math.toRadians(180));
    static final Position HIVE_CLEAR_POS = new Position(809, 1037, Math.toRadians(-90)); // between the Hive leg and the teammate's robot
    static final Position FLOWER_2_BACK_OUT = new Position(500, 2400, Math.toRadians(180)); // straight out of Flower 2, then turn

    // Alliance balls: x 8 in, y 77 in, facing the park zone along the wall. From here on with the intake on.
    static final Position ALLIANCE_BALLS_POS = new Position(8 * 25.4, 77 * 25.4, Math.toRadians(-90));
    // The push: from close to the wall, forward and away from it while the front turns away from it. That drags the teammate's
    // robot off the wall; straight forward leaves it there. In a 2D contact model (robots of 400 and 457 mm, our spots up to
    // 25 mm and 4 deg off) it ends 60 to 150 mm off the wall, about 100 on average, and still partly in the park zone.
    // More: lower the END's y, or turn its heading back toward -50. That also pushes it farther toward PARK_POS.
    static final Position ALLIANCE_PUSH_START_POS = new Position(215, 1800, Math.toRadians(-85)); // TODO-tune on the robot
    static final Position ALLIANCE_PUSH_END_POS = new Position(400, 1540, Math.toRadians(-10));   // TODO-tune on the robot
    static final Position ALLIANCE_PUSH_BACK_OUT = new Position(450, 1800, Math.toRadians(-10)); // away from that robot first, then turn
    // After shot 4 at Cell A with 2 tips (KAutos V13), facing 90 all the way: down beside the balls, sideways to the wall, then
    // backward along the wall, which also pushes the teammate's robot. Then forward in one line to Cell A.
    static final Position[] BALLS_SIDEWAYS_FROM_A = {new Position(771.5, 1895.3, Math.toRadians(90)),
            new Position(208.8, 1977, Math.toRadians(90)), new Position(208.8, 1429.6, Math.toRadians(90))};
    // Go in and out sideways through here: clear of Flower 2 and of the teammate's robot.
    static final Position BESIDE_ALLIANCE_BALLS = new Position(690, 2060, Math.toRadians(-90));

    // Parking from the Hive side of Cell A: away from the Hive leg first. Straight to PAST_ALLIANCE_START hits it.
    static final Position HIVE_LEG_CLEAR_FROM_A = new Position(880, 2700, Math.toRadians(-90));
    // Past the pushed robot (it reaches x 675 at most in the model), between it and the Hive leg (x 1175)
    static final Position PAST_ALLIANCE_START = new Position(910, 1900, Math.toRadians(-90));
    static final Position PAST_ALLIANCE_END = new Position(910, 1000, Math.toRadians(-90));

    // The park zone is x 0 to 305, y 610 to 1219. The pushed robot fills it from about y 800 up, so we go in sideways below it,
    // without turning, and are partly in.
    static final Position BEFORE_PARK = new Position(910, 430, Math.toRadians(-90));
    static final Position PARK_POS = new Position(200, 500, Math.toRadians(-90)); // TODO-measure
    // From shot 5 on the route where every shot goes in (KAutos V13): one curve, driving backward. The first point only pulls it.
    static final Position PARK_CURVE_PULL = new Position(1202.3, 1454.6, 0);
    static final Position PARK_CURVE_END = new Position(334.2, 538.7, 0);
    static final double PARK_CURVE_WITHIN_MM = 100; // only from this close to that spot, elsewhere the curve could hit something

    // ===================== TIMING (ms) =====================
    static final boolean FORCE_PARK = false;           // false = proof of concept: finish every shot, even past 30 s. Turn on for matches!
    static final double AUTO_LENGTH_MS = 30000;
    static final double FORCE_PARK_MS_LEFT = 4000;     // TODO-check: the simulator needs up to 3.4 s to park from anywhere
    static final double FIRST_SHOT_READY_MS = 2500;    // the shooter starts from a stop, so it gets longer
    static final double SHOT_FEED_MS = 1000;           // stopper open and intake feeding this long
    static final double SHOTS_1_AND_2_FEED_MS = 650;   // video 2026-12-28: their balls are out after 0.5 s. Shot 5 needs 0.9 s
    static final double GARDEN_TIMEOUT_MS = 1800;      // 530 mm: about 1.4 s at speed scale 0.3. At 0.5 it took 0.93 s
    static final double GARDEN_SHOOT_TIMEOUT_MS = 1500;
    static final double GARDEN_SPEED_SCALE = 0.3;      // into the Garden slowly
    static final double GARDEN_INTAKE_AFTER_MS = 1500;  // keep the intake on this long while driving away from the Garden
    static final double GO_TO_TIMEOUT_MS = 5000;       // give up if blocked, so the robot never keeps pushing
    static final double GARDEN_TIP_WAIT_MS = 500;      // the Garden trip is short: give the Hive time to start tipping
    static final double CHECK_HIVE_TIMEOUT_MS = 1000;
    static final double SHOT_TIP_WAIT_MS = 500;        // same, after a shot we check from where we shot
    static final double ALLIANCE_PUSH_TIMEOUT_MS = 1500; // TODO-measure: don't keep pushing if the teammate's robot does not move
    static final double ALLIANCE_SIDEWAYS_TIMEOUT_MS = 4500; // 2026-12-28 21:35 run: 3 s just to reach the wall, before backing through the balls
    static final double FLOWER_PUSH_IN_TIMEOUT_MS = 1000;
    static final double GARDEN_LOWER_ARM_MS = 1000;    // after the Garden: lower the Flower arm this long into the drive to B
    static final double TURRET_TOLERANCE_DEG = 5;      // straight in Flower 1 the turret stops 3.3 deg short: shoot, waiting does not help
    static final double FLOWER_LOWER_WAIT_MS = 500;    // lower the arm once the robot is close to the Flower
    static final double FLOWER_INTAKE_MS = 800;        // keep the intake on this long once the robot is in and the arm has shaken
    // Shooting inside Flower 1: the shot itself takes the balls in. In the 21:29 run the robot was in after 0.6 s, and the
    // balls came in 1.1 to 1.8 s after it started to drive.
    static final double FLOWER_1_SHOT_PUSH_IN_MS = 1300; // keeps pushing while the balls come in, like at Flower 2. Then the shot starts
    static final double FLOWER_1_SHOT_FEED_MS = 1200; // 2026-12-28 22:23 run: the wheel had recovered after 0.9 s. TODO-check on the robot
    // Flower 2: 1800 ms was too long and 800 ms too short. The intake also stays on while leaving.
    static final double FLOWER_2_PUSH_IN_MS = 1300;
    static final double FLOWER_2_INTAKE_AFTER_MS = 1000;
    static final double ALLIANCE_STAY_MS = 500;          // after the push: stand there with both intakes on. TODO-tune on the robot
    static final double ALLIANCE_INTAKE_AFTER_MS = 1000; // then leave, with the intakes still on this long
    // From Flower 1 to Flower 2 the arm goes up on the way, and down again before the push in (it needs 0.4 s for that).
    static final double FLOWER_1_TO_2_LIFT_WAIT_MS = 500;
    static final double FLOWER_2_LOWER_WITHIN_MM = 700; // in simulation 0.9 s before the robot is at Flower 2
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
    final List<Action> lastShots = new ArrayList<>(); // the end of shot 5's feed, of every branch: when one is done, park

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
        turretAutoAlign.setToleranceDeg(TURRET_TOLERANCE_DEG);

        SharedData.resetHiveState(Cell.A); // nothing shot yet, so Cell A is up
        if (USE_HIVE_DETECTION) {
            startAprilTagDetection(turret);    // the Limelight watches which Cell is up
            limelightCalibration = new AprilTagCalibrationAction(
                    hardwareMap.get(Limelight3A.class, "limelight"), allianceColor, Cell.A); // Cell A is the one we start next to
        }

        intake.getFlower().getServo().setPosition(FlowerMech.UP_POS); // fits in the starting box
        intake.getFlower().getServo().hold(); // left up by the last OpMode = the line above is never sent, and the arm is limp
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
        FollowPathAction goToPark = null; // made when parking starts: the way there depends on where the robot is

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
                goToPark = newGoToPark(SharedData.getOdometryWheelIMUPosition());
                goToPark.setName("goToPark");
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

    /** 0 tips. Preload at Cell A, then the Garden. Like every shot it raises both intakes to hover (pivotUpPos), here from the init position. */
    protected void addShot1(Action after) {
        ShootAllAction shot1 = add(newShot(Cell.A), "shot1_A", after);
        shot1.setShooterReadyTimeoutMs(FIRST_SHOT_READY_MS);
        shot1.setShootTimeMs(SHOTS_1_AND_2_FEED_MS);
        addSpinUp("shot2", Cell.B, B_SHOOT_FROM_GARDEN_POS, shot1);
        Action garden = addGardenPickup(shot1);
        if (USE_HIVE_DETECTION) garden = add(new WaitAction(GARDEN_TIP_WAIT_MS), "waitForGardenTip", garden);

        addDecision("decideShot2", garden, Cell.A, false,
                addShot2AtA(),  // still up: missed
                addShot2AtB()); // tipped: 1 tip
    }

    /** 0 tips. Garden balls at Cell A, then Flower 2. */
    protected Action addShot2AtA() {
        ShootAllAction shot2 = add(newShot(Cell.A), "shot2_A"); // from where the robot is
        shot2.setShootTimeMs(SHOTS_1_AND_2_FEED_MS);
        addSpinUp("shot3", Cell.B, B_SHOOT_FACING_FLOWER_1_POS, shot2);
        Action flower2 = addFlower2Pickup(false, shot2, BEFORE_FLOWER_2, FLOWER_2_POS);

        addDecision("decideShot3", flower2, Cell.A, false,
                addShot3AtA(),  // still up: missed
                addShot3AtB()); // tipped: 1 tip
        return shot2;
    }

    /** 1 tip. Garden balls at Cell B (its first load), Flower 1, shoot again, then Flower 2. */
    private Action addShot2AtB() {
        Action goToB = add(newGoToBFromGarden(), "goToShot2_B");
        addShot2AtBFromHere().setDependentActions(goToB);
        return goToB;
    }

    /** Same as addShot2AtB, but the robot is already at the end of GARDEN_TO_B. */
    protected Action addShot2AtBFromHere() {
        ShootAllAction shot2 = add(keepFrontDown(newShot(Cell.B)), "shot2_B");
        shot2.setShootTimeMs(SHOTS_1_AND_2_FEED_MS);
        Action shot3 = addFlower1AndShot("shot3_B", GARDEN_TO_B_PUSH_IN_MM, shot2);
        addSpinUp("shot4", Cell.A, A_SHOOT_FROM_FLOWER_2_POS, shot3);
        Action flower2 = addFlower2Pickup(true, shot3, FLOWER_1_BACK_OUT, HIVE_CLEAR_POS, BESIDE_ALLIANCE_BALLS, FLOWER_2_POS);

        // Flower 2 is at Cell A's end, so look at Cell A: here "up" means Cell B tipped.
        addDecision("decideShot4", flower2, Cell.A, true,
                addShot4AtAAfterTwoTips(), // tipped: 2 tips
                addShot4AtB());            // B still up: missed at least one
        return shot2;
    }

    /** 0 tips. Flower 2 balls at Cell A, then Flower 1. */
    private Action addShot3AtA() {
        Action goToA = add(newGoToAFromFlower2(), "goToShot3_A");
        Action shot3 = add(newShot(Cell.A), "shot3_A", goToA);
        addSpinUp("shot4", Cell.B, FLOWER_1_POS, shot3);
        Action flower1 = addFlower1Pickup(shot3, HIVE_CLEAR_POS, BEFORE_FLOWER_1, FLOWER_1_POS);

        // Flower 1 is at Cell B's end, so look at Cell B: here "up" means Cell A tipped.
        addDecision("decideShot4", flower1, Cell.B, true,
                addShot4AtBFirstLoad(), // tipped: 1 tip
                addShot4AtA());         // A still up: missed
        return goToA;
    }

    /** 1 tip. Flower 2 balls at Cell B (its first load), Flower 1, shoot again, then the alliance balls. */
    private Action addShot3AtB() {
        Action goToB = add(newGoToBFromFlower2(), "goToShot3_B");
        Action shot3 = add(keepFrontDown(newShot(Cell.B)), "shot3_B", goToB);
        Action shot4 = addFlower1AndShot("shot4_B", B_SHOOT_TO_FLOWER_1_MM + FLOWER_PUSH_IN_MM, shot3);

        addDecisionThenBallsAndShot5(shot4, Cell.B, newGoToBallsFromFlower1());
        return goToB;
    }

    /** 0 tips. Flower 1 balls at Cell A, then the alliance balls. */
    private Action addShot4AtA() {
        Action goToA = add(newGoToShoot(Cell.A, FLOWER_1_BACK_OUT, HIVE_CLEAR_POS, A_SHOOT_FROM_BALLS_POS), "goToShot4_A");
        Action shot4 = add(newShot(Cell.A), "shot4_A", goToA);

        addDecisionThenBallsAndShot5(shot4, Cell.A, newGoToBallsFromA());
        return goToA;
    }

    /** 1 tip. Flower 1 balls at Cell B from inside the Flower, then the alliance balls. The first load can't tip it, so shot 5 goes to Cell B too. */
    private Action addShot4AtBFirstLoad() {
        Action shot4 = add(keepFrontDown(newShot(Cell.B)), "shot4_B"); // already in range at Flower 1
        addSpinUp("shot5", Cell.B, B_SHOOT_FACING_FLOWER_1_POS, shot4);
        Action allianceBalls = addAllianceBallsPickup(shot4, newGoToBallsFromFlower1());

        addShot5(Cell.B).setDependentActions(allianceBalls);
        return shot4;
    }

    /** 1 tip. Flower 2 balls at Cell B, which already got two loads but did not tip. Then the alliance balls. */
    private Action addShot4AtB() {
        Action goToB = add(newGoToBFromFlower2(), "goToShot4_B");
        Action shot4 = add(newShot(Cell.B), "shot4_B", goToB);

        addDecisionThenBallsAndShot5(shot4, Cell.B, newGoToBallsFromB());
        return goToB;
    }

    /** 2 tips. Flower 2 balls at Cell A, empty again, then the alliance balls. The first load can't tip it, so shot 5 goes to Cell A too. */
    private Action addShot4AtAAfterTwoTips() {
        Action goToA = add(newGoToAFromFlower2(), "goToShot4_A");
        Action shot4 = add(newShot(Cell.A), "shot4_A", goToA);
        addSpinUp("shot5", Cell.A, A_SHOOT_AFTER_SIDEWAYS_PUSH_POS, shot4);
        Action allianceBalls = addAllianceBallsPickup(shot4, newGoTo(BALLS_SIDEWAYS_FROM_A).setTimeoutMs(ALLIANCE_SIDEWAYS_TIMEOUT_MS), null);

        addShot5(Cell.A, newGoToShoot(Cell.A, A_SHOOT_AFTER_SIDEWAYS_PUSH_POS,
                new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS).setPath(AdaptiveBranchingSoloAuto::forwardToA)))
                .setDependentActions(allianceBalls);
        return goToA;
    }

    /**
     * Looks whether shot 4 tipped its Cell, gets the alliance balls, and takes shot 5 at the Cell that is up.
     * It looks before it leaves: at the alliance balls the robot is level with the middle of the Hive and can't check a Cell.
     */
    private void addDecisionThenBallsAndShot5(Action shot4, Cell shot4Cell, FollowPathAction goToBalls) {
        if (shot4Cell == Cell.A) addSpinUp("shot5", Cell.B, B_SHOOT_FACING_FLOWER_1_POS, shot4);
        else addSpinUp("shot5", Cell.A, A_SHOOT_FROM_BALLS_POS, shot4);
        Action afterShot = USE_HIVE_DETECTION ? add(new WaitAction(SHOT_TIP_WAIT_MS), "waitForShot4Tip", shot4) : shot4;
        Action sameCell = addShot5(shot4Cell);
        Action otherCell = addShot5(shot4Cell == Cell.A ? Cell.B : Cell.A);
        Action decide = addDecision("decideShot5", afterShot, shot4Cell, false, sameCell, otherCell);

        Action allianceBalls = addAllianceBallsPickup(decide, goToBalls);
        sameCell.setDependentActions(allianceBalls);
        otherCell.setDependentActions(allianceBalls);
    }

    /** Drives from the alliance balls to the last shot and takes it. The match loop parks when it is done. Returns the drive. */
    private Action addShot5(Cell cell) {
        return addShot5(cell, cell == Cell.A
                ? newGoToShoot(Cell.A, ALLIANCE_PUSH_BACK_OUT, BESIDE_ALLIANCE_BALLS, A_SHOOT_FROM_BALLS_POS)
                : newGoToShoot(Cell.B, ALLIANCE_PUSH_BACK_OUT, PAST_ALLIANCE_START, PAST_ALLIANCE_END, B_SHOOT_FACING_FLOWER_1_POS));
    }

    private Action addShot5(Cell cell, KActionSet goToShoot) {
        add(goToShoot, "goToShot5_" + cell);
        lastShots.add(addFeedOver(add(newShot(cell), "shot5_" + cell, goToShoot)));
        return goToShoot;
    }

    /**
     * Looks at lookCell, then runs ifUp if that Cell is up, or ifDown if the other one is.
     * lookCell is the Cell on the robot's side of the field: the camera can only check that one.
     *
     * With USE_HIVE_DETECTION off it does not look: it runs the branch for "every shot went in".
     * That is ifUp when hitMeansUp, else ifDown.
     */
    private Action addDecision(String name, Action after, Cell lookCell, boolean hitMeansUp, Action ifUp, Action ifDown) {
        DecideBranchAction decide;
        if (USE_HIVE_DETECTION) {
            CheckHiveStateAction checkHive = add(CheckHiveStateAction.untilKnown(lookCell, CHECK_HIVE_TIMEOUT_MS), name + "_check", after);
            decide = add(new DecideBranchAction(() -> checkHive.getActionResult().get() == lookCell, ifUp, ifDown), name, checkHive);
        } else {
            decide = add(new DecideBranchAction(() -> hitMeansUp, ifUp, ifDown), name, after);
        }
        ifUp.setDependentActions(decide);
        ifDown.setDependentActions(decide);
        return decide;
    }

    // ===================== PICKUPS =====================
    // The drive starts when the feed of the shot before it ends, and the stopper closes on the way. The intakes wait for the
    // whole shot: with the stopper still open, a new ball could go straight out. (Not in addFlower1AndShot, see there.)
    // Each one returns the action after which the robot may drive on. The intake can still be on for a moment then.

    /**
     * Backs into the Garden with only the back intake (side B) on. With USE_HIVE_DETECTION it then backs out to GARDEN_SHOOT_POS to look at Cell A.
     * Without it the next drive starts right away, and the intake stops on the way.
     */
    protected Action addGardenPickup(Action after) {
        IntakeFullAction intakeGarden = add(newIntake(IntakeSide.BACK), "intakeGarden", after);

        Action goToGarden = add(newGoTo(GARDEN_POS).setTimeoutMs(GARDEN_TIMEOUT_MS).setSpeedScale(GARDEN_SPEED_SCALE),
                "goToGarden", addFeedOver(after));
        if (!USE_HIVE_DETECTION) {
            Action keepIntaking = add(new WaitAction(GARDEN_INTAKE_AFTER_MS), "keepIntakingGarden", goToGarden);
            add(new IntakeStop(intakeGarden), "stopIntakeGarden", keepIntaking);
            return goToGarden;
        }
        Action goToGardenShoot = add(newGoTo(GARDEN_SHOOT_POS).setTimeoutMs(GARDEN_SHOOT_TIMEOUT_MS), "goToGardenShoot", goToGarden);

        return add(new IntakeStop(intakeGarden), "stopIntakeGarden", goToGardenShoot);
    }

    /** Flower 1, for a shot somewhere else: stays until the balls are in. */
    private Action addFlower1Pickup(Action after, Position... points) {
        Action flower = addFlowerPushIn("flower1", FLOWER_PUSH_IN_MM, FLOWER_PUSH_IN_TIMEOUT_MS, FLOWER_INTAKE_MS, false, after, points);
        return addFlowerIntakeStop("flower1", addFlowerIntake("flower1", after), flower);
    }

    /**
     * Flower 2: leaves early. The intake stays on for the first part of the drive to the next shot.
     * armIsDown: the arm is still down from Flower 1, so lift it for the drive.
     */
    Action addFlower2Pickup(boolean armIsDown, Action after, Position... points) {
        Action flower = addFlowerPushIn("flower2", FLOWER_PUSH_IN_MM, FLOWER_2_PUSH_IN_MS, 0, armIsDown, after, points);
        addFlowerIntakeStop("flower2", addFlowerIntake("flower2", after),
                add(new WaitAction(FLOWER_2_INTAKE_AFTER_MS), "keepIntakingFlower2", flower));
        return flower;
    }

    /**
     * Already facing Flower 1: keeps pushing into Flower 1 with the intake on for FLOWER_1_SHOT_PUSH_IN_MS,
     * and then shoots at Cell B from there. The intake stays on, so balls that come in during the shot go out too. Returns the shot.
     *
     * The robot is already right in front of the Flower, so the intake does not wait for the stopper to close like at the other
     * pickups: it stays on after the feed of the shot before. In the 2026-12-28 log it came on 0.2 s into the drive, with
     * about 15 mm left to the Flower.
     */
    Action addFlower1AndShot(String shotName, double pushInMM, Action after) {
        addSpinUp(shotName, Cell.B, IN_FLOWER_1_POS, after);
        Action feedOver = addFeedOver(after);
        Action flower = addFlowerPushIn("flower1", pushInMM, FLOWER_1_SHOT_PUSH_IN_MS, 0, false, feedOver);
        ShootAllAction shot = keepFrontDown(newShot(Cell.B));
        shot.setShootTimeMs(FLOWER_1_SHOT_FEED_MS);
        // Hands the intake over once the stopper is open. Added before the shot, so the shot has the last word in that loop
        // and the wheels never stop.
        addFlowerIntakeStop("flower1", addFlowerIntake("flower1", feedOver), shot.getOpenStopper());
        return add(shot, shotName, flower);
    }

    /** The Flower's intake side, on until addFlowerIntakeStop. */
    private IntakeFullAction addFlowerIntake(String name, Action after) {
        return add(newIntake(ModuleConfig.FLOWER_SIDE), name + "_intake", after);
    }

    private Action addFlowerIntakeStop(String name, IntakeFullAction intakeFlower, Action until) {
        return add(new IntakeStop(intakeFlower), name + "_stopIntake", until);
    }

    /**
     * Drives through the points to a Flower (no points = already in front of it), pushes in, and shakes the arm. Done waitMs
     * after both. Same steps as FullFlowerAction, which still drives with the old pure pursuit.
     * liftOnTheWay (needs points): the arm goes up during the drive, comes down close to the Flower, and the push in waits for it.
     */
    private Action addFlowerPushIn(String name, double pushInMM, double pushInMs, double waitMs, boolean liftOnTheWay, Action after, Position... points) {
        KActionSet flower = add(new KActionSet(), name, addFeedOver(after));

        Action pushIn = newPushForward(pushInMM, pushInMs);
        Action goToFlower = null;
        if (points.length == 0) {
            addTo(flower, pushIn, "pushIn");
        } else {
            goToFlower = addTo(flower, newGoTo(points), "goToFlower");
            addTo(flower, pushIn, "pushIn", goToFlower);
        }

        // Down, up a little, and down again: shakes the balls loose.
        Action lower;
        if (liftOnTheWay) {
            Action lift = addTo(flower, new FlowerMoveAction(intake, FLOWER_1_TO_2_LIFT_WAIT_MS, FlowerMech.UP_POS), "liftFlower");
            Action close = addTo(flower, newWaitUntilClose(points[points.length - 1], FLOWER_2_LOWER_WITHIN_MM, goToFlower), "closeToFlower", lift);
            lower = addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "lowerFlower", close);
            pushIn.setDependentActions(goToFlower, lower);
        } else {
            lower = addTo(flower, new FlowerMoveAction(intake, FLOWER_LOWER_WAIT_MS, FlowerMech.DOWN_POS), "lowerFlower");
        }
        Action hover = addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.HOVER_POS), "hoverFlower", lower);
        Action lowerAgain = addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "lowerFlowerAgain", hover);

        addTo(flower, new WaitAction(waitMs), "waitForBalls", pushIn, lowerAgain);
        return flower;
    }

    /**
     * The teammate's preload: drive through it to the start of the push with the intake on, then push the teammate's robot a bit.
     * It stops in between, because the follower would cut the corner. After the push it stays for ALLIANCE_STAY_MS, then leaves with the intake still on.
     */
    Action addAllianceBallsPickup(Action after, FollowPathAction pathToBalls) {
        return addAllianceBallsPickup(after, pathToBalls, newGoTo(ALLIANCE_PUSH_END_POS));
    }

    /** pushRobot: null = pathToBalls already pushes the teammate's robot. */
    private Action addAllianceBallsPickup(Action after, FollowPathAction pathToBalls, FollowPathAction pushRobot) {
        add(new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS), "liftFlower", after);
        IntakeFullAction intakeFront = add(newIntake(IntakeSide.FRONT), "intakeAllianceBallsFront", after);
        IntakeFullAction intakeBack = add(newIntake(IntakeSide.BACK), "intakeAllianceBallsBack", after);
        Action goToAllianceBalls = add(pathToBalls, "goToAllianceBalls", addFeedOver(after));
        Action push = pushRobot == null ? goToAllianceBalls
                : add(pushRobot.setTimeoutMs(ALLIANCE_PUSH_TIMEOUT_MS), "pushAllianceRobot", goToAllianceBalls);
        Action stay = add(new WaitAction(ALLIANCE_STAY_MS), "stayAtAllianceBalls", push);
        Action keepIntaking = add(new WaitAction(ALLIANCE_INTAKE_AFTER_MS), "keepIntakingAllianceBalls", stay);
        add(new IntakeStop(intakeFront), "stopIntakeAllianceBallsFront", keepIntaking);
        add(new IntakeStop(intakeBack), "stopIntakeAllianceBallsBack", keepIntaking);
        return stay;
    }

    // ===================== BUILDING BLOCKS =====================

    /**
     * On the line into Flower 1, this far behind the spot where the push in starts. The line goes through where the front of
     * the robot ends up when it drives in straight, so it reaches the same place in the Flower at any FLOWER_1_HEADING_DEG.
     */
    private static Position beforeFlower1(double extraMM) {
        double heading = Math.toRadians(FLOWER_1_HEADING_DEG);
        double toFrontMM = FLOWER_PUSH_IN_MM + RobotFootprint.FRONT_MM;
        double frontX = FLOWER_INTAKE_POSITION_1.getX();
        double frontY = FLOWER_INTAKE_POSITION_1.getY() + 50 - toFrontMM;
        double back = toFrontMM + extraMM;
        return new Position(frontX - back * Math.cos(heading), frontY - back * Math.sin(heading), heading);
    }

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

    /** Raises both intakes when it starts, so no extra balls roll in. The next pickup lowers them again. */
    protected ShootAllAction newShot(Cell cell) {
        ShootAllAction shot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shot.setTargetPoint(ShooterConfig.targetPoint(cell));
        shot.setShootTimeMs(SHOT_FEED_MS);
        shot.setRaiseIntake(IntakeSide.FRONT, IntakeSide.BACK);
        return shot;
    }

    /**
     * Gets the shooter ready early: RPS and hood for a shot at this Cell from this spot, wherever the robot is now. The shot
     * itself switches back to where the robot really is (ShootAllAction), so a bump on the way does not make it miss.
     */
    Action newSpinUp(Cell cell, Position shootPos) {
        return new Action() {
            @Override
            protected void update() {
                shooterRun.setTargetPoint(ShooterConfig.targetPoint(cell));
                shooterRun.setLaunchPoint(Turret.launcherPoint(shootPos));
                shooterRun.setShooterRunMode(ShooterRunMode.SHOOT_USING_FIXED_POINT);
                isDone = true;
            }
        };
    }

    /**
     * Right after a shot: spin up for the next one. Before a decision this is a guess that the shot goes in. If it did not,
     * the drive to the next shot sets it again.
     */
    void addSpinUp(String nextShot, Cell cell, Position shootPos, Action shotBefore) {
        add(newSpinUp(cell, shootPos), "spinUp_" + nextShot, shotBefore);
    }

    /**
     * What a drive after this shot waits for: only the end of its feed, not the closing of the stopper. If it is not a shot,
     * the drive just waits for it.
     */
    private Action addFeedOver(Action shot) {
        if (!(shot instanceof ShootAllAction)) return shot;
        return add(new Action() {
            @Override
            protected void update() {
                if (shot.getIsDisabled()) setDisabled(true); // so everything after it is skipped too
                isDone = shot.getIsDone() || ((ShootAllAction) shot).getFeedTime().getIsDone();
            }
        }, "feedOver_" + shot.getName());
    }

    /** For a shot right before or inside Flower 1: raises only the back. The front has to stay down for the Flower, and its arm too. */
    private ShootAllAction keepFrontDown(ShootAllAction shot) {
        shot.setRaiseIntake(IntakeSide.BACK);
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

    /** Done once the robot is this close to the spot, or the drive is over (it can give up farther away). */
    private Action newWaitUntilClose(Position spot, double withinMM, Action drive) {
        return new Action() {
            @Override
            protected void update() {
                isDone = drive.getIsDone()
                        || SharedData.getOdometryWheelIMUPosition().toPoint().distanceTo(spot.toPoint()) < withinMM;
            }
        };
    }

    /**
     * A path to a shooting spot, with the shooter already set for the shot from there. The Flower arm goes up on the way, but
     * the drive does not wait for it: if it is not up yet at the end, it goes up right then, together with the shot.
     */
    protected KActionSet newGoToShoot(Cell cell, Position... points) {
        return newGoToShoot(cell, points[points.length - 1], newGoTo(points));
    }

    private KActionSet newGoToShoot(Cell cell, Position shootPos, FollowPathAction path) {
        KActionSet goToShoot = new KActionSet();
        addTo(goToShoot, path, "goTo");
        Action spinUp = addTo(goToShoot, newSpinUp(cell, shootPos), "spinUp");

        // The lift also moves the front intake down, and the shot raises that intake: end the lift, so they never fight over it.
        Action lift = new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS);
        add(new Action() {
            @Override
            protected void update() {
                if (!lift.getIsDone()) {
                    lift.setIsDone(true);
                    intake.getFlower().getServo().setTargetPosition(FlowerMech.UP_POS);
                }
                isDone = true;
            }
        }, "endLift", goToShoot);
        add(lift, "liftFlower", spinUp); // the spin up is done at once, so this starts with the drive
        return goToShoot;
    }

    protected KActionSet newGoToBFromGarden() {
        // Drives forward, so it reaches B facing Flower 1. Backward, the turret swung all the way round on the way.
        // Right from the Garden: straight back off the wall first, then around Flower 2 and the Hive leg.
        FollowPathAction path = USE_HIVE_DETECTION
                ? newCurveTo(GARDEN_SHOOT_TO_B_HEADING, GARDEN_TO_B[3], new Position(215.7, 1803.4, 0))
                : newCurveTo(Heading.tangent(), GARDEN_TO_B[3], GARDEN_TO_B[0], GARDEN_TO_B[1], GARDEN_TO_B[2]);
        KActionSet goToB = goToBWithArmDown(path);
        addTo(goToB, newSpinUp(Cell.B, B_SHOOT_FROM_GARDEN_POS), "spinUp");
        return goToB;
    }

    /** Lowers the Flower arm on the way, ready for Flower 1. Its intake (front) goes down first: it is still up after the Garden. */
    KActionSet goToBWithArmDown(FollowPathAction path) {
        KActionSet goToB = new KActionSet();
        addTo(goToB, path, "goTo");
        addTo(goToB, new IntakeModuleLower(intake.getModule(ModuleConfig.FLOWER_SIDE)), "lowerFlowerIntake");
        addTo(goToB, new FlowerMoveAction(intake, GARDEN_LOWER_ARM_MS, FlowerMech.DOWN_POS), "lowerFlower");
        return goToB;
    }

    private KActionSet newGoToAFromFlower2() {
        return newGoToShoot(Cell.A, FLOWER_2_BACK_OUT, A_SHOOT_FROM_FLOWER_2_POS);
    }

    private KActionSet newGoToBFromFlower2() {
        return newGoToShoot(Cell.B, FLOWER_2_BACK_OUT, BESIDE_ALLIANCE_BALLS, HIVE_CLEAR_POS, B_SHOOT_FACING_FLOWER_1_POS);
    }

    private FollowPathAction newGoToBallsFromFlower1() {
        return newGoTo(FLOWER_1_BACK_OUT, HIVE_CLEAR_POS, BESIDE_ALLIANCE_BALLS, ALLIANCE_BALLS_POS, ALLIANCE_PUSH_START_POS);
    }

    private FollowPathAction newGoToBallsFromB() {
        return newGoTo(HIVE_CLEAR_POS, BESIDE_ALLIANCE_BALLS, ALLIANCE_BALLS_POS, ALLIANCE_PUSH_START_POS);
    }

    private FollowPathAction newGoToBallsFromA() {
        return newGoTo(BESIDE_ALLIANCE_BALLS, ALLIANCE_BALLS_POS, ALLIANCE_PUSH_START_POS);
    }

    /** From the end of the push along the wall: forward all the way. */
    static Path forwardToA(Pose2d robot) {
        return Path.from(robot).lineTo(Heading.tangent(), KalipsoFrame.toPedro(A_SHOOT_AFTER_SIDEWAYS_PUSH_POS).position());
    }

    static Path parkCurve(Pose2d robot) {
        return Path.from(robot).bezierTo(Heading.tangent().plus(Math.PI), KalipsoFrame.toPedro(PARK_CURVE_PULL).position(),
                KalipsoFrame.toPedro(PARK_CURVE_END).position());
    }

    FollowPathAction newGoToPark(Position robot) {
        if (robot.toPoint().distanceTo(A_SHOOT_AFTER_SIDEWAYS_PUSH_POS.toPoint()) < PARK_CURVE_WITHIN_MM) {
            return new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS).setPath(AdaptiveBranchingSoloAuto::parkCurve);
        }
        return newGoTo(parkPoints(robot));
    }

    /** From anywhere: out of a Flower first if it is in one, then around the teammate's robot, and into the open end of the park zone. */
    static Position[] parkPoints(Position robot) {
        List<Position> points = new ArrayList<>();
        if (robot.getX() > 1000 && robot.getY() < 450) points.add(FLOWER_1_BACK_OUT);
        if (robot.getX() < 480 && robot.getY() > 2200 && robot.getY() < 2600) points.add(FLOWER_2_BACK_OUT);
        if (robot.getX() > 1000 && robot.getY() > 2300) points.add(HIVE_LEG_CLEAR_FROM_A);
        if (robot.getY() > 1300) {
            if (robot.getX() < 600 && robot.getY() < 1800) points.add(ALLIANCE_PUSH_BACK_OUT); // out of time during the push
            points.add(PAST_ALLIANCE_START);
            points.add(PAST_ALLIANCE_END);
        }
        points.add(BEFORE_PARK);
        points.add(PARK_POS);
        return points.toArray(new Position[0]);
    }

    /** Straight forward from where the robot is, into a Flower. */
    private MoveStraightPIDAction newPushForward(double distanceMM, double timeoutMS) {
        MoveStraightPIDAction push = new MoveStraightPIDAction(driveTrain, distanceMM);
        push.setTimeoutMS(timeoutMS);
        push.setFinishOnPass(true); // going too far is fine: driving back would pull the robot out again
        return push;
    }

    /** One intake side, on until an IntakeStop. */
    private IntakeFullAction newIntake(IntakeSide side) {
        return new IntakeFullAction(stopper, intake.getModule(side), INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower);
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

    /** Shooter, intake and turret off, stopper closed: parking only needs the drivetrain, and the shot is not updated any more. */
    void stopEverythingButDrive() {
        shooter.stop();
        stopper.close();
        intake.stop();
        turretAutoAlign.stop();
        SharedData.stopHiveLook(); // a Hive check cut off by the park must not keep looking
    }
}
