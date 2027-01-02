package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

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
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.DriveConstants;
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
 * Solo auto (Red; AdaptiveBranchingSoloAutoBlue runs the same for Blue): 5 shots, always at the Cell that is up.
 *
 *   0 tips -> shoot Cell A   (1 make tips it, it starts with 3 nectar)
 *   1 tip  -> shoot Cell B   (2 makes tip it, it starts empty)
 *   2 tips -> shoot Cell A   (2 makes tip it again)
 *
 * The camera cannot see a make, only a tip, so every decision asks "which Cell is up now?".
 * The first load into an empty Cell can never tip it, so there is no decision after that shot.
 *
 *   shot 1: A  (preload), Garden, drive to Flower 1 and look at Cell B from there
 *   |- A still up -> shot 2: back to A, Flower 2, always drive to B, decide there
 *   |                |- B is down  -> shot 3: back to A, Flower 1
 *   |                |                |- A still up -> shot 4: A, alliance balls, drive to A -> shot 5: A
 *   |                |                '- tipped     -> shot 4: B, alliance balls, drive to B -> shot 5: B
 *   |                '- B is up    -> shot 3: B, Flower 1, shot 4: B, alliance balls, drive to B -> shot 5: B
 *   '- tipped     -> shot 2: B, Flower 1, shot 3: B, Flower 2, always drive to B, wait, decide there
 *                    |- B is down  -> shot 4: drive to A, alliance balls, drive to A -> shot 5: A
 *                    '- B is up    -> shot 4: B, alliance balls, drive to A -> shot 5: A
 *
 * The alliance balls are the teammate's preload, in front of the teammate's robot. We intake them and push that robot a bit.
 * Shot 5 never looks at the Hive: it shoots as soon as it is there. After the last step we park.
 *
 * HOW TO READ THIS FILE, top to bottom:
 *   1. TUNE HERE        every number, in the order the robot uses them
 *   2. RUNNING THE AUTO init, the match loop, parking
 *   3. THE CHART        the picture above as code, one method per shot
 *   4. PICKUPS          Garden, Flowers, alliance balls
 *   5. BUILDING BLOCKS  small helpers the rest is made of
 *
 * WHAT TO CHANGE WHEN...
 *   balls are left in the robot after a shot    -> that shot's ..._FEED_MS up
 *   it waits too long at a shot, already empty  -> that shot's ..._FEED_MS down
 *   it does not reach the Garden                -> GARDEN_POS, or GARDEN_TIMEOUT_MS up
 *   it leaves Flower 1 / 2 before the balls     -> FLOWER_1_SHOT_PUSH_IN_MS / FLOWER_2_PUSH_IN_MS up
 *   it leaves the alliance balls too early      -> ALLIANCE_STAY_MS up
 *   it stops at the wrong place                 -> that stop's ..._POS
 *   it hits something on the way                -> the points in "Paths"
 */
@Autonomous(name = "AdaptiveBranchingSoloAuto RED", group = "Auto")
public class AdaptiveBranchingSoloAuto extends KOpMode {
    private static final String TAG = "AdaptiveBranchingSoloAuto";

    // =====================================================================================================================
    // 1. TUNE HERE
    //
    // Spots are at(x, y, heading): x and y in mm, heading in degrees.
    //   heading 180 = facing the x 0 wall (Garden, Flower 2)    0 = facing away from it
    //   heading -90 = facing Flower 1 (y gets smaller)         90 = the other way (y gets bigger)
    // ..._MS is time in milliseconds (1000 = 1 second). ..._MM is a distance.
    // A TIMEOUT only matters when the robot is blocked or slow: then it gives up and goes on.
    // =====================================================================================================================

    // ---------- Switches ----------
    // true  = look at the Hive with the Limelight, and pick each branch by which Cell is up.
    // false = never look: act as if every shot went in. Always the same route: A, B, B, A, A.
    static final boolean USE_HIVE_DETECTION = true;
    // true  = stop everything and park when only FORCE_PARK_MS_LEFT is left, on every branch. The NO TIMER version never does.
    // false = finish every shot, even past 30 s.
    static final boolean FORCE_PARK = true;

    // ---------- Every shot ----------
    static final double SHOT_FEED_MS = 1000;       // how long the balls are fed. For every shot without its own number below
    static final double TURRET_TOLERANCE_DEG = 5;  // shoot when the turret is this close. In Flower 1 it stops 3.3 deg short, waiting does not help

    // ---------- Every drive ----------
    static final double GO_TO_TIMEOUT_MS = 5000;   // for every drive without its own number below

    // ---------- Shot 1: preload at Cell A, from the start ----------
    static final double FIRST_SHOT_READY_MS = 2500; // wait at most this long for the shooter: it starts from a stop
    // Log 2026-12-30 23:41: the wheel was slowest 0.5 s into the feed and back at speed after 1.0 s. The robot leaves when the feed ends.
    static final double SHOT_1_FEED_MS = 900;

    // ---------- Garden ----------
    static final Position GARDEN_POS = at(250  , 3378, 0); // it touches the Garden at about x 252. At x 210 it always waited for the timeout
    static final double GARDEN_SPEED_SCALE = 0.4;        // 0.4 = 40% of the usual speed. At 0.7 it went in at 1.2 m/s, too fast (log 2027-01-02)
    static final double GARDEN_TIMEOUT_MS = 1300;       // slower speed = needs longer. At 0.3 it touched the Garden after 1.1 s (2026-12-29)

    static final double GARDEN_INTAKE_AFTER_MS = 2000;   // intake on this long while leaving

    // ---------- Shot 2: Garden balls ----------
    static final double SHOT_2_FEED_MS = 650;            // video 2026-12-28: the balls are out after 0.5 s

    // Every spot in front of Flower 1 uses this x, so every branch goes into it at the same place. The Flower is at 1200.
    static final double FLOWER_1_X = 1202.3;

    // One curve from the Garden to here, straight in front of Flower 1. Here it looks at Cell B: up = shot 2 from here,
    // not up = back to Cell A for shot 2.
    static final Position B_SHOOT_FROM_GARDEN_POS = at(FLOWER_1_X, 405, -90); // lower y = closer to Flower 1. Also sets the spin up and the push into the Flower
    static final double GARDEN_TO_B_TIMEOUT_MS = 3500;   // it is there after 3.3 s. With 5000 it wiggled on the spot for 1.7 s more (2026-12-29)
    // Cell B already seen up on the way: shoot at once. Not up yet: keep looking at most this long, then back to Cell A.
    // Careful: in the log of 2026-12-31 14:15 B was only seen up 1.4 s into this look. At 500 it goes to Cell A then.
    static final double SHOT_2_LOOK_MS = 500;
    static final double GARDEN_LOWER_ARM_MS = 500;       // lower the Flower arm this long into the drive

    // ---------- Flower 1 ----------
    static final Position FLOWER_1_POS = at(FLOWER_1_X, 610, -90); // the push starts here
    static final double FLOWER_PUSH_IN_MM = 300;         // both Flowers: drive this far forward into the Flower

    // Shots at Cell B from in front of Flower 1, a bit closer to it than FLOWER_1_POS. TODO-check on the robot: the turret
    // has to turn about 168 deg to the right here
    static final Position B_SHOOT_FACING_FLOWER_1_POS = at(FLOWER_1_X, 551, -90);
    // The same after Flower 2, 75 mm closer to Flower 1
    static final Position B_SHOOT_FROM_FLOWER_2_POS = at(FLOWER_1_X, 476, -90);

    // Shooting inside Flower 1: push in with the intake on for PUSH_IN_MS, then shoot. The robot was in after 0.6 s, and the
    // balls came in 1.1 to 1.8 s after it started to drive. At 1300 it shot while they were still coming in (2026-12-30).
    static final double FLOWER_1_SHOT_PUSH_IN_MS = 1200;
    static final double FLOWER_1_SHOT_FEED_MS = 700;     // TODO-check on the robot: do all balls get out? The last one left 0.5 s into the feed (video 2026-12-29)
    static final Position IN_FLOWER_1_POS = at(1185, 365, -90); // where it really stands then (measured). Only sets the shooter speed

    // From the two shooting spots at Cell B straight in, just as deep as from FLOWER_1_POS. Worked out.
    static final double GARDEN_TO_B_PUSH_IN_MM = B_SHOOT_FROM_GARDEN_POS.getY() - (FLOWER_1_POS.getY() - FLOWER_PUSH_IN_MM);
    static final double B_SHOOT_PUSH_IN_MM = B_SHOOT_FROM_FLOWER_2_POS.getY() - (FLOWER_1_POS.getY() - FLOWER_PUSH_IN_MM);

    // Only taking the balls, before we know where shot 4 goes (shots 1 and 2 both missed)
    static final double FLOWER_PUSH_IN_TIMEOUT_MS = 1000;
    static final double FLOWER_INTAKE_MS = 800;          // stay this long once it is in and the arm has shaken

    // ---------- Flower 2 ----------
    static final Position FLOWER_2_POS = at(532, 2392, 180);
    static final double FLOWER_2_PUSH_IN_MS = 1300;      // 800 was too short, 1800 too long
    static final double FLOWER_2_INTAKE_AFTER_MS = 1000; // intake on this long while leaving

    // ---------- Flower arm ----------
    static final double FLOWER_LOWER_WAIT_MS = 200;      // driving to a Flower: lower it after this long
    static final double FLOWER_LIFT_WAIT_MS = 1000;      // leaving a Flower: drive out this long, then lift it
    // Flower 1 to Flower 2: up on the way, and down again before the push (that takes 0.4 s)
    static final double FLOWER_1_TO_2_LIFT_WAIT_MS = 500;
    static final double FLOWER_LOWER_WITHIN_MM = 700;    // Flower 1 to 2 and back: lower it this close to the Flower we drive to
    // Pushing in from right in front of Flower 1: the arm is already down, so this is only when it shakes. The robot is in after 0.5 s
    static final double FLOWER_1_SHAKE_WAIT_MS = 500;

    // ---------- Shots at Cell A from the field ----------
    static final Position A_SHOOT_POS = at(787, 3300, 90); // TODO-measure. The spots below use its x, and the first one its y
    // The heading we already have there: turning would swing the turret all the way round just before the shot.
    static final Position A_SHOOT_FROM_FLOWER_2_POS = at(A_SHOOT_POS.getX(), A_SHOOT_POS.getY(), 180);
    static final Position A_SHOOT_FROM_BALLS_POS = at(A_SHOOT_POS.getX(), 3050, -90); // last shot: 250 mm less far up, so it is there and parked sooner

    // ---------- Looking at the Hive ----------
    static final double CHECK_HIVE_TIMEOUT_MS = 650;     // every look at the Hive: at most this long

    // Shot 3 after shot 2 at Cell A: Cell B was not up at the first look, so keep looking at most this long. Up = shoot at once.
    static final double SHOT_3_CHECK_AGAIN_MS = 500;

    // Shot 4 after both shots at Cell B: the Hive tips slowly, so stand at Cell B this long before looking at it.
    // B still up = shoot there, B down = drive to Cell A.
    static final double SHOT_4_WAIT_AT_B_MS = 500;       // TODO-tune on the robot

    // ---------- Alliance balls ----------
    static final Position ALLIANCE_BALLS_POS = at(203.2, 1955.8, -90); // x 8 in, y 77 in
    static final double ALLIANCE_STAY_MS = 500;          // after the push: stand there with both intakes on. TODO-tune on the robot
    static final double ALLIANCE_INTAKE_AFTER_MS = 1000; // then leave, with the intakes on this much longer

    // The push: straight along the wall with the intakes on, from ALLIANCE_BALLS_POS to here. That robot is heavy, so full power
    // and a high kP: at the usual kP the power fades from 350 mm before the end, at 1/50 only over the last 50 mm.
    static final Position ALLIANCE_PUSH_END_POS = at(203.2, 1500, -90); // TODO-tune on the robot: lower y = pushes farther
    static final double ALLIANCE_PUSH_KP = 1.0 / 50;     // TODO-tune on the robot
    static final double ALLIANCE_PUSH_MAX_POWER = 1.0;
    static final double ALLIANCE_PUSH_TIMEOUT_MS = 450; // TODO-tune on the robot

    // When every shot goes in, another way: beside the balls, sideways to the wall, then the push backward along the wall.
    // Shot 5 is then from A_SHOOT_AFTER_SIDEWAYS_PUSH_POS, straight ahead.
    static final Position[] BALLS_SIDEWAYS_FROM_A = {at(771.5, 1895.3, 90), at(158.8, 1977, 90)};
    static final Position SIDEWAYS_PUSH_END_POS = at(208.8, 1429.6, 90);
    static final double ALLIANCE_SIDEWAYS_TIMEOUT_MS = 4000; // only to the wall, that took 3 s. The push has its own timeout
    static final Position A_SHOOT_AFTER_SIDEWAYS_PUSH_POS = at(660.9, 2934.9, 73); // heading = the line from the push to here

    // ---------- Park ----------
    static final double AUTO_LENGTH_MS = 30000;
    static final double FORCE_PARK_MS_LEFT = 2000;       // parks at 28 s. Parks too late: up
    // The park zone is x 0 to 305, y 610 to 1219. The pushed robot fills it from about y 800 up, so we reach in below it.
    // Down the lane to PARK_LANE_END, then one swerve without a stop to PARK_POS. It turns on the way, so it ends with the Flower
    // arm pointing into the zone, and the arm then touches the floor there. Before, it drove down to y 312 first (log 2027-01-02).
    static final Position PARK_LANE_END = at(910, 900, -90); // lower = swerves later. Higher: it turns into the teammate's robot
    static final Position PARK_POS = at(330, 385, 108);      // TODO-check on the robot: the arm is in the zone and does not touch the wall
    static final Position PARK_PULL_1 = at(910, 600, 0);     // these two only bend the swerve. Headings not used
    static final Position PARK_PULL_2 = at(680, 385, 0);
    static final double PARK_ARM_HOVER_WITHIN_MM = 400;      // arm just above the floor this close to PARK_POS ...
    static final double PARK_ARM_DOWN_WITHIN_MM = 100;       // ... and on the floor only this close, so it hardly drags

    // ---------- Points on the way, so the robot hits nothing ----------
    // Careful with the headings: a wrong one makes the turret swing all the way round.
    static final Position FLOWER_1_BACK_OUT = FLOWER_1_POS;               // straight out of Flower 1 first
    static final Position BEFORE_FLOWER_1 = at(FLOWER_1_X, 660, -90);
    static final Position BEFORE_FLOWER_2 = at(482, 2492, 180);
    static final Position FLOWER_2_BACK_OUT = at(500, 2400, 180);         // straight out of Flower 2 first
    static final Position HIVE_CLEAR_POS = at(809, 1037, -90);            // between the Hive leg and the teammate's robot
    static final Position HIVE_LEG_CLEAR_FROM_A = at(880, 2700, -90);     // from the Hive side of Cell A: away from the Hive leg
    static final Position BESIDE_ALLIANCE_BALLS = at(690, 2060, -90);     // clear of Flower 2 and of the teammate's robot
    static final Position ALLIANCE_PUSH_BACK_OUT = at(450, 1950, -90);    // back and away from the teammate's robot, without turning into it
    static final Position PAST_ALLIANCE_START = at(910, 1900, -90);       // past the pushed robot (x 675 at most) ...
    static final Position PAST_ALLIANCE_END = at(910, 1000, -90);         // ... and the Hive leg (x 1175)

    // ---------- Paths: from where the robot is, through these points, in this order ----------
    static final Position[] A_TO_FLOWER_2 = {BEFORE_FLOWER_2, FLOWER_2_POS};
    static final Position[] A_TO_FLOWER_1 = {HIVE_CLEAR_POS, BEFORE_FLOWER_1, FLOWER_1_POS};
    static final Position[] FLOWER_1_TO_FLOWER_2 = {FLOWER_1_BACK_OUT, HIVE_CLEAR_POS, BESIDE_ALLIANCE_BALLS, FLOWER_2_POS};

    static final Position[] FLOWER_2_TO_A = {FLOWER_2_BACK_OUT, A_SHOOT_FROM_FLOWER_2_POS};
    static final Position[] FLOWER_2_TO_B = {FLOWER_2_BACK_OUT, BESIDE_ALLIANCE_BALLS, HIVE_CLEAR_POS, B_SHOOT_FROM_FLOWER_2_POS};
    static final Position[] FLOWER_1_TO_A = {FLOWER_1_BACK_OUT, HIVE_CLEAR_POS, at(787, 3200, -90)};

    static final Position[] A_TO_BALLS = {BESIDE_ALLIANCE_BALLS, ALLIANCE_BALLS_POS};
    // From Cell B, also from inside Flower 1: one hook without a stop, up beside the teammate's robot, over its top, and down into the
    // push. Faces -90 all the way. Through BESIDE_ALLIANCE_BALLS it stopped there and then strafed (video 2027-01-01).
    // Only LANE and END are on the path, the other points bend it. Keep LANE and the points next to it at the same x: that keeps it smooth.
    static final Position B_TO_BALLS_PULL_1 = at(FLOWER_1_X, 990, -90);   // straight out of Flower 1 first
    static final Position B_TO_BALLS_PULL_2 = at(795, 750, -90);
    static final Position B_TO_BALLS_LANE = at(795, 1560, -90);           // between the teammate's robot and the Hive leg
    static final Position B_TO_BALLS_PULL_3 = at(795, 2105, -90);
    static final Position B_TO_BALLS_PULL_4 = at(203.2, 2100, -90);       // right above the end, so it comes in straight
    static final Position B_TO_BALLS_END = at(203.2, 1895, -90);          // the drive is done about 45 mm before this, still moving

    static final Position[] BALLS_TO_A = {ALLIANCE_PUSH_BACK_OUT, BESIDE_ALLIANCE_BALLS, A_SHOOT_FROM_BALLS_POS};
    // Shot 1 missed, and the last shots were at Cell B: past the pushed robot to B, without going up to Cell A
    static final Position[] BALLS_TO_B = {ALLIANCE_PUSH_BACK_OUT, PAST_ALLIANCE_START, PAST_ALLIANCE_END, B_SHOOT_FACING_FLOWER_1_POS};
    // Shot 4, Cell B is down: with the heading of A_SHOOT_FROM_FLOWER_2_POS, because BALLS_SIDEWAYS_FROM_A starts there
    static final Position[] B_TO_A = {FLOWER_1_BACK_OUT, HIVE_CLEAR_POS, A_SHOOT_FROM_FLOWER_2_POS};

    // Garden to B, straight from the wall. A curve: three points that bend it, then its end.
    static final Position[] GARDEN_TO_B = {at(750, 3378, 0), at(529.8, 1278.1, 0), at(FLOWER_1_X, 1242.6, 0), B_SHOOT_FROM_GARDEN_POS};

    // =====================================================================================================================
    // 2. RUNNING THE AUTO
    // =====================================================================================================================

    DriveTrain driveTrain;
    Follower follower;               // follows the paths, every goTo shares it
    Intake intake;
    Shooter shooter;
    Stopper stopper;
    Turret turret;
    TurretAutoAlign turretAutoAlign; // keeps the turret pointed at the target Cell
    AprilTagCalibrationAction limelightCalibration; // finds the best camera exposure during init

    KActionSet auto;                                 // every action of every branch
    final List<Action> lastShots = new ArrayList<>(); // the last step of every branch (mostly the end of shot 5's feed): when one is done, park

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

        // The hood is already where shot 1 needs it, as in TeleOp. hold(): left there by the last OpMode = never sent, and it is limp
        shooter.getHood().setPosition(shooter.getPrediction(
                Turret.launcherPoint(ROBOT_START_POS).distanceTo(ShooterConfig.targetPoint(Cell.A))).hoodPosition);
        shooter.getHood().hold();

        intake.getFlower().getServo().setPosition(FlowerMech.UP_POS); // fits in the starting box
        intake.getFlower().getServo().hold(); // left up by the last OpMode = the line above is never sent, and the arm is limp
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        WaitAction startDelay = buildAuto();
        // From START on, the turret and flywheel run on their own thread, as in TeleOp: a slow main loop does not disturb them.
        OpModeUtilities.runSOTMExecutorService(sotmExecutorService, new SOTM(opModeUtilities), turretAutoAlign, shooterRun);
        waitInInit(startDelay);
        runMatch();
        shooterRun.stop(); // not shooter.stop(): the aim thread would spin it up again
        cleanupRobot();
    }

    /** Puts every action of every branch into the auto. Returns the start delay: the driver picks its time during init. */
    private WaitAction buildAuto() {
        auto = new KActionSet();
        auto.setName(getClass().getSimpleName());

        WaitAction startDelay = add(new WaitAction(0), "startDelay");

        // One ShooterRun for the whole auto: every shot shares it. Not added to the auto: the aim thread updates it (runOpMode).
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);

        addShot1(startDelay); // builds the whole chart: each decision calls the methods of its two branches
        return startDelay;
    }

    /** Until START: aim the turret, calibrate the Limelight, and let the driver pick the start delay. */
    private void waitInInit(WaitAction startDelay) {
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
    }

    /** From START to STOP: runs the auto, then parks. */
    private void runMatch() {
        ElapsedTime matchTimer = new ElapsedTime();
        KActionSet goToPark = null; // made when parking starts: the way there depends on where the robot is

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();

            boolean almostOutOfTime = forcePark() && matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            boolean allShotsDone = lastShots.stream().anyMatch(Action::getIsDone); // only one branch ever runs
            if (goToPark == null && (almostOutOfTime || allShotsDone)) {
                stopEverythingButDrive();
                goToPark = newPark(newPath(AdaptiveBranchingSoloAuto::parkPath));
                KLog.d(TAG, "parking at " + matchTimer.milliseconds() + " ms, allShotsDone=" + allShotsDone
                        + " from=" + SharedData.getOdometryWheelIMUPosition());
            }

            boolean parking = goToPark != null;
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
    }

    /** The NO TIMER version turns this off. */
    boolean forcePark() {
        return FORCE_PARK;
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
        shooterRun.stop(); // not shooter.stop(): the aim thread would spin it up again
        stopper.close();
        intake.stop();
        turretAutoAlign.stop();
        SharedData.stopHiveLook(); // a Hive check cut off by the park must not keep looking
    }

    /** Drives to the park zone. The Flower arm is up on the way, and touches the floor only at the end. */
    KActionSet newPark(FollowPathAction drive) {
        KActionSet park = new KActionSet();
        park.setName("park");
        addTo(park, drive, "goToPark");
        Action lift = addTo(park, new FlowerMoveAction(intake, 0, FlowerMech.UP_POS), "liftForPark"); // it can still be down from a Flower
        Action close = addTo(park, newWaitUntilClose(PARK_POS, PARK_ARM_HOVER_WITHIN_MM, drive), "closeToPark", lift);
        Action hover = addTo(park, new FlowerMoveAction(intake, 0, FlowerMech.HOVER_POS), "hoverForPark", close);
        Action there = addTo(park, newWaitUntilClose(PARK_POS, PARK_ARM_DOWN_WITHIN_MM, drive), "atPark", hover);
        addTo(park, new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "touchParkZone", there);
        return park;
    }

    /**
     * From anywhere: past the teammate's robot, and a swerve into the open end of the park zone, with the Flower arm pointing into it.
     * Down the lane it faces the way it drives, or backward if it faces up the field, so it does not have to turn round there.
     * It turns during the swerve. Only the way out of a tight spot keeps its own heading.
     */
    static Path parkPath(Pose2d start) {
        Position robot = KalipsoFrame.toKalipso(start);
        double x = robot.getX(), y = robot.getY();
        boolean inFlower1 = x > 1000 && y < 450;
        boolean inFlower2 = x < 480 && y > 2200 && y < 2600;
        boolean behindHiveLeg = x > 1000 && y > 2300;       // on the Hive side of Cell A
        boolean beforeAllianceRobot = y > 1300;             // it is between us and the park zone
        boolean pushingAllianceRobot = beforeAllianceRobot && x < 400 && y < 1950; // also when that robot did not move
        boolean backward = Math.sin(robot.getTheta()) > 0.5;

        List<Position> wayOut = new ArrayList<>();
        if (inFlower1) wayOut.add(FLOWER_1_BACK_OUT);
        if (inFlower2) wayOut.add(FLOWER_2_BACK_OUT);
        if (behindHiveLeg) wayOut.add(HIVE_LEG_CLEAR_FROM_A);
        if (pushingAllianceRobot) {
            wayOut.add(ALLIANCE_PUSH_BACK_OUT);
            wayOut.add(PAST_ALLIANCE_START);
            wayOut.add(PAST_ALLIANCE_END);
        }
        Pose2d[] points = new Pose2d[wayOut.size()];
        for (int i = 0; i < points.length; i++) {
            Position point = wayOut.get(i);
            points[i] = KalipsoFrame.toPedro(point.getX(), point.getY(), backward ? Math.toRadians(90) : point.getTheta());
        }
        Path path = Path.from(start).waypoints(DriveConstants.FOLLOWER.lookahead, points);

        Heading heading = backward ? Heading.tangent().plus(Math.PI) : Heading.tangent();
        if (beforeAllianceRobot && !pushingAllianceRobot) {
            // Pulled into the lane beside the teammate's robot, halfway down from where we are now
            double halfwayY = (KalipsoFrame.toKalipso(path.end()).getY() + PARK_LANE_END.getY()) / 2;
            path = path.bezierTo(heading, KalipsoFrame.toPedro(PARK_LANE_END.getX(), halfwayY, 0).position(),
                    KalipsoFrame.toPedro(PARK_LANE_END).position());
        } else if (KalipsoFrame.toKalipso(path.end()).getY() > PARK_LANE_END.getY()) {
            path = path.lineTo(Heading.hold(), KalipsoFrame.toPedro(PARK_LANE_END).position());
        }
        return path.bezierTo(Heading.linearTo(KalipsoFrame.toPedro(PARK_POS).heading), KalipsoFrame.toPedro(PARK_PULL_1).position(),
                KalipsoFrame.toPedro(PARK_PULL_2).position(), KalipsoFrame.toPedro(PARK_POS).position());
    }

    // =====================================================================================================================
    // 3. THE CHART
    //
    // One method per shot, named after the shot and its Cell. Each one runs from one decision to the next, and returns its
    // first action, so the decision before it can start or skip it. "tipped" and "missed" are about the shots before it.
    // =====================================================================================================================

    /** 0 tips. Preload at Cell A, then the Garden, then to Flower 1. Only there it looks whether shot 1 tipped the Hive. */
    void addShot1(Action after) {
        ShootAllAction shot1 = add(newShot(Cell.A), "shot1_A", after);
        shot1.setShooterReadyTimeoutMs(FIRST_SHOT_READY_MS);
        shot1.setShootTimeMs(SHOT_1_FEED_MS);
        addSpinUp("shot2", Cell.B, B_SHOOT_FROM_GARDEN_POS, shot1);
        Action garden = addGardenPickup(shot1);
        Action goToB = add(newGoToBFromGarden(), "goToShot2_B", garden);

        // We shot at Cell A, but Flower 1 is at Cell B's end, so look at Cell B.
        Action missed = addShot2AtA();
        Action tipped = addShot2AtB(); // 1 tip
        // No "first wait for a new answer" here like in addDecision: that took 0.4 s with B already seen up (log 2027-01-02 00:43).
        if (USE_HIVE_DETECTION) {
            CheckHiveStateAction lookAtB = add(CheckHiveStateAction.untilUp(Cell.B, SHOT_2_LOOK_MS), "decideShot2_check", goToB);
            Action decide = add(new DecideBranchAction(() -> lookAtB.getActionResult().get() == Cell.B, tipped, missed), "decideShot2", lookAtB);
            tipped.setDependentActions(decide);
            missed.setDependentActions(decide);
        } else {
            addDecision("decideShot2", goToB, Cell.A, Cell.B, tipped, missed);
        }
    }

    /** 0 tips. Back from Flower 1 with the Garden balls: shoot them at Cell A, then Flower 2.
     * We count on the tip and always drive to Cell B, and only look there. B is up: shoot at once. Still down after
     * SHOT_3_CHECK_AGAIN_MS: back to Cell A.
     */
    private Action addShot2AtA() {
        Action goToA = add(newGoToShoot(Cell.A, FLOWER_1_TO_A), "goToShot2_A");
        ShootAllAction shot2 = add(newShot(Cell.A), "shot2_A", goToA);
        shot2.setShootTimeMs(SHOT_2_FEED_MS);
        addSpinUp("shot3", Cell.B, B_SHOOT_FROM_FLOWER_2_POS, shot2);
        Action flower2 = addFlower2Pickup(false, shot2, A_TO_FLOWER_2);

        Action goToB = add(newGoToShootArmDown(Cell.B, FLOWER_2_TO_B), "goToShot3_B", flower2); // Flower 1 is next

        // We shot at Cell A, but we are at Cell B's end now, so look at Cell B.
        Action missed = addShot3AtA();
        Action tipped = addShot3AtB(); // 1 tip
        addDecision("decideShot3", goToB, Cell.A, Cell.B, tipped, missed, SHOT_3_CHECK_AGAIN_MS);
        return goToA;
    }

    /** 1 tip. Already in front of Flower 1: Garden balls at Cell B (its first load), Flower 1, shoot again, then Flower 2. */
    private Action addShot2AtB() {
        ShootAllAction shot2 = add(keepFrontDown(newShot(Cell.B)), "shot2_B");
        shot2.setShootTimeMs(SHOT_2_FEED_MS);
        Action shot3 = addFlower1AndShot("shot3_B", GARDEN_TO_B_PUSH_IN_MM, shot2);
        if (USE_HIVE_DETECTION) addSpinUp("shot4", Cell.B, B_SHOOT_FROM_FLOWER_2_POS, shot3);
        else addSpinUp("shot4", Cell.A, A_SHOOT_FROM_FLOWER_2_POS, shot3);
        Action flower2 = addFlower2Pickup(true, shot3, FLOWER_1_TO_FLOWER_2);

        addShot4AfterBothShotsAtB(flower2);
        return shot2;
    }

    /**
     * Both loads for Cell B are shot, but the Hive tips slowly. So we always drive to Cell B, wait SHOT_4_WAIT_AT_B_MS, and only
     * then look. B is still up: shoot there. B is down: drive to Cell A. With USE_HIVE_DETECTION off: straight to Cell A.
     */
    private void addShot4AfterBothShotsAtB(Action flower2) {
        if (!USE_HIVE_DETECTION) {
            addShot4AtAAfterTwoTips(FLOWER_2_TO_A).setDependentActions(flower2);
            return;
        }
        Action goToB = add(newGoToShoot(Cell.B, FLOWER_2_TO_B), "goToShot4_B", flower2);
        Action waitForTip = add(new WaitAction(SHOT_4_WAIT_AT_B_MS), "waitForTip", goToB);
        // Still tipping: we shot at Cell B, so it is Cell A that comes up. Vision got that wrong (log 2026-12-31 18:32).
        CheckHiveStateAction lookAtB = add(CheckHiveStateAction.untilKnown(Cell.B, CHECK_HIVE_TIMEOUT_MS).setTipEndsAt(Cell.A),
                "decideShot4_check", waitForTip);

        Action missed = addShot4AtB();                   // missed at least one
        Action tipped = addShot4AtAAfterTwoTips(B_TO_A); // 2 tips
        Action decide = add(new DecideBranchAction(() -> lookAtB.getActionResult().get() == Cell.B, missed, tipped), "decideShot4", lookAtB);
        missed.setDependentActions(decide);
        tipped.setDependentActions(decide);
    }

    /** 0 tips. Back from Cell B with the Flower 2 balls: shoot them at Cell A, then Flower 1. */
    private Action addShot3AtA() {
        Action goToA = add(newGoToShoot(Cell.A, FLOWER_1_TO_A), "goToShot3_A");
        Action shot3 = add(newShot(Cell.A), "shot3_A", goToA);
        addSpinUp("shot4", Cell.B, IN_FLOWER_1_POS, shot3); // shoots from inside the Flower
        Action flower1 = addFlower1Pickup(shot3, A_TO_FLOWER_1);

        // We shot at Cell A, but Flower 1 is at Cell B's end, so look at Cell B.
        Action tipped = addShot4AtBFirstLoad(); // 1 tip
        Action missed = addShot4AtA();
        addDecision("decideShot4", flower1, Cell.A, Cell.B, tipped, missed);
        return goToA;
    }

    /** 1 tip. Already in front of Flower 1: Flower 2 balls at Cell B (its first load), Flower 1, shoot again, then the alliance balls. */
    private Action addShot3AtB() {
        Action shot3 = add(keepFrontDown(newShot(Cell.B)), "shot3_B");
        Action shot4 = addFlower1AndShot("shot4_B", B_SHOOT_PUSH_IN_MM, shot3);

        addBallsThenShot5AtB(shot4, newPath(AdaptiveBranchingSoloAuto::curveFromBToBalls));
        return shot3;
    }

    /** 0 tips. Flower 1 balls at Cell A, then the alliance balls. */
    private Action addShot4AtA() {
        Action goToA = add(newGoToShoot(Cell.A, FLOWER_1_TO_A), "goToShot4_A");
        Action shot4 = add(newShot(Cell.A), "shot4_A", goToA);

        addBallsThenShot5(shot4, newGoTo(A_TO_BALLS));
        return goToA;
    }

    /** 1 tip. Flower 1 balls at Cell B from inside the Flower, then the alliance balls. */
    private Action addShot4AtBFirstLoad() {
        Action shot4 = add(keepFrontDown(newShot(Cell.B)), "shot4_B"); // already in range at Flower 1
        addBallsThenShot5AtB(shot4, newPath(AdaptiveBranchingSoloAuto::curveFromBToBalls));
        return shot4;
    }

    /**
     * 1 tip. We are at Cell B, and it is still up: it got two loads but did not tip. Shoot, then the alliance balls, and shoot
     * those at Cell A. Time is short here: the match loop still force parks, also in the middle of it.
     */
    private Action addShot4AtB() {
        Action shot4 = add(newShot(Cell.B), "shot4_B");
        addBallsThenShot5(shot4, newPath(AdaptiveBranchingSoloAuto::curveFromBToBalls));
        return shot4;
    }

    /**
     * 2 tips: the route where every shot goes in. Flower 2 balls at Cell A, empty again, then the alliance balls sideways.
     * The first load can't tip it, so Cell A should still be up for shot 5. toA = the way to Cell A, ends at A_SHOOT_FROM_FLOWER_2_POS.
     */
    private Action addShot4AtAAfterTwoTips(Position... toA) {
        Action goToA = add(newGoToShoot(Cell.A, toA), "goToShot4_A");
        Action shot4 = add(newShot(Cell.A), "shot4_A", goToA);
        addSpinUp("shot5", Cell.A, A_SHOOT_AFTER_SIDEWAYS_PUSH_POS, shot4);
        FollowPathAction goToBalls = newGoTo(BALLS_SIDEWAYS_FROM_A).setTimeoutMs(ALLIANCE_SIDEWAYS_TIMEOUT_MS);
        Action allianceBalls = addAllianceBallsPickup(shot4, goToBalls, BALLS_SIDEWAYS_FROM_A[1].getY() - SIDEWAYS_PUSH_END_POS.getY(), true);

        FollowPathAction straightToA = newPath(AdaptiveBranchingSoloAuto::forwardToA);
        addShot5(Cell.A, allianceBalls, newGoToShoot(Cell.A, A_SHOOT_AFTER_SIDEWAYS_PUSH_POS, straightToA));
        return goToA;
    }

    /**
     * Gets the alliance balls, then shot 5 at Cell A. Every branch ends this way, but not the ones with addBallsThenShot5AtB.
     */
    private void addBallsThenShot5(Action shot4, FollowPathAction goToBalls) {
        addSpinUp("shot5", Cell.A, A_SHOOT_FROM_BALLS_POS, shot4);
        Action allianceBalls = addAllianceBallsPickup(shot4, goToBalls);
        addShot5(Cell.A, allianceBalls, newGoToShoot(Cell.A, BALLS_TO_A));
    }

    /**
     * Shot 1 missed, then the other shots went to Cell B: gets the alliance balls, then shot 5 at Cell B, where it can still tip.
     */
    private void addBallsThenShot5AtB(Action shot4, FollowPathAction goToBalls) {
        addSpinUp("shot5", Cell.B, B_SHOOT_FACING_FLOWER_1_POS, shot4);
        Action allianceBalls = addAllianceBallsPickup(shot4, goToBalls);
        addShot5(Cell.B, allianceBalls, newGoToShoot(Cell.B, BALLS_TO_B));
    }

    /** Drives to this Cell and shoots at once, without looking at the Hive. The match loop parks when the feed is over. */
    private void addShot5(Cell cell, Action allianceBalls, KActionSet goToShoot) {
        add(goToShoot, "goToShot5_" + cell, allianceBalls);
        lastShots.add(addFeedOver(add(newShot(cell), "shot5_" + cell, goToShoot)));
    }

    private Action addDecision(String name, Action after, Cell shotAt, Cell lookAt, Action ifTipped, Action ifMissed) {
        return addDecision(name, after, shotAt, lookAt, ifTipped, ifMissed, 0);
    }

    /**
     * Looks at the Hive, then runs ifTipped or ifMissed.
     * shotAt = the Cell we shot at. It tipped if the other Cell is up now.
     * lookAt = the Cell on the robot's side of the field: the camera can only check that one.
     *
     * checkAgainMs = if lookAt is not up yet, keep looking this much longer. It goes on as soon as lookAt is up. 0 = look once.
     *
     * With USE_HIVE_DETECTION off it does not look, and always runs ifTipped.
     */
    private Action addDecision(String name, Action after, Cell shotAt, Cell lookAt, Action ifTipped, Action ifMissed, double checkAgainMs) {
        boolean upMeansTipped = lookAt != shotAt; // the Cell we look at is up: good news only if it is not the one we shot at
        Action ifUp = upMeansTipped ? ifTipped : ifMissed;
        Action ifDown = upMeansTipped ? ifMissed : ifTipped;

        DecideBranchAction decide;
        if (USE_HIVE_DETECTION) {
            CheckHiveStateAction firstCheck = add(CheckHiveStateAction.untilKnown(lookAt, CHECK_HIVE_TIMEOUT_MS), name + "_check", after);
            CheckHiveStateAction checkHive = checkAgainMs <= 0 ? firstCheck
                    : add(CheckHiveStateAction.untilUp(lookAt, checkAgainMs), name + "_checkAgain", firstCheck); // already up: done at once
            decide = add(new DecideBranchAction(() -> checkHive.getActionResult().get() == lookAt, ifUp, ifDown), name, checkHive);
        } else {
            decide = add(new DecideBranchAction(() -> upMeansTipped, ifUp, ifDown), name, after);
        }
        ifUp.setDependentActions(decide);
        ifDown.setDependentActions(decide);
        return decide;
    }

    // =====================================================================================================================
    // 4. PICKUPS
    //
    // The drive starts when the feed of the shot before it ends, and the stopper closes on the way. The intakes wait for the
    // whole shot: with the stopper still open, a new ball could go straight out. (Not in addFlower1AndShot, see there.)
    // Each one returns the action after which the robot may drive on. The intake can still be on for a moment then.
    // =====================================================================================================================

    /**
     * Backs into the Garden with only the back intake (side B) on. The next drive starts right away, and the intake stops on the way.
     */
    Action addGardenPickup(Action after) {
        IntakeFullAction intakeGarden = add(newIntake(IntakeSide.BACK), "intakeGarden", after);

        Action goToGarden = add(newGoTo(GARDEN_POS).setTimeoutMs(GARDEN_TIMEOUT_MS).setSpeedScale(GARDEN_SPEED_SCALE),
                "goToGarden", addFeedOver(after));
        Action keepIntaking = add(new WaitAction(GARDEN_INTAKE_AFTER_MS), "keepIntakingGarden", goToGarden);
        add(new IntakeStop(intakeGarden), "stopIntakeGarden", keepIntaking);
        return goToGarden;
    }

    /** Flower 1, before we know where the next shot goes: stays until the balls are in. */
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
            Action close = addTo(flower, newWaitUntilClose(points[points.length - 1], FLOWER_LOWER_WITHIN_MM, goToFlower), "closeToFlower", lift);
            lower = addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "lowerFlower", close);
            pushIn.setDependentActions(goToFlower, lower);
        } else {
            double lowerWaitMs = points.length == 0 ? FLOWER_1_SHAKE_WAIT_MS : FLOWER_LOWER_WAIT_MS;
            lower = addTo(flower, new FlowerMoveAction(intake, lowerWaitMs, FlowerMech.DOWN_POS), "lowerFlower");
        }
        Action hover = addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.HOVER_POS), "hoverFlower", lower);
        Action lowerAgain = addTo(flower, new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "lowerFlowerAgain", hover);

        addTo(flower, new WaitAction(waitMs), "waitForBalls", pushIn, lowerAgain);
        return flower;
    }

    /**
     * The teammate's preload: drive to it, then push straight through it and the teammate's robot into the park zone, with both
     * intakes on. After the push it stays for ALLIANCE_STAY_MS, then leaves with the intakes still on.
     */
    Action addAllianceBallsPickup(Action after, FollowPathAction pathToBalls) {
        return addAllianceBallsPickup(after, pathToBalls, ALLIANCE_BALLS_POS.getY() - ALLIANCE_PUSH_END_POS.getY(), false);
    }

    private Action addAllianceBallsPickup(Action after, FollowPathAction pathToBalls, double pushMM, boolean pushBackward) {
        add(new FlowerMoveAction(intake, FLOWER_LIFT_WAIT_MS, FlowerMech.UP_POS), "liftFlower", after);
        IntakeFullAction intakeFront = add(newIntake(IntakeSide.FRONT), "intakeAllianceBallsFront", after);
        IntakeFullAction intakeBack = add(newIntake(IntakeSide.BACK), "intakeAllianceBallsBack", after);
        Action goToAllianceBalls = add(pathToBalls, "goToAllianceBalls", addFeedOver(after));
        MoveStraightPIDAction push = newPushForward(pushBackward ? -pushMM : pushMM, ALLIANCE_PUSH_TIMEOUT_MS);
        push.setDriveKp(ALLIANCE_PUSH_KP);
        push.setMaxPower(ALLIANCE_PUSH_MAX_POWER);
        add(push, "pushAllianceRobot", goToAllianceBalls);
        Action stay = add(new WaitAction(ALLIANCE_STAY_MS), "stayAtAllianceBalls", push);
        Action keepIntaking = add(new WaitAction(ALLIANCE_INTAKE_AFTER_MS), "keepIntakingAllianceBalls", stay);
        add(new IntakeStop(intakeFront), "stopIntakeAllianceBallsFront", keepIntaking);
        add(new IntakeStop(intakeBack), "stopIntakeAllianceBallsBack", keepIntaking);
        return stay;
    }

    // =====================================================================================================================
    // 5. BUILDING BLOCKS
    // =====================================================================================================================

    /** A spot on the field, with the heading in degrees. */
    private static Position at(double x, double y, double headingDeg) {
        return new Position(x, y, Math.toRadians(headingDeg));
    }

    /** Names the action, makes it wait for 'after' (nothing = a decision sets that later), and adds it to the auto. */
    <T extends Action> T add(T action, String name, Action... after) {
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
    ShootAllAction newShot(Cell cell) {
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
        return newPath(robot -> Path.from(robot).bezierTo(heading, points.toArray(new Vector2d[0])));
    }

    /** Any other path: gets the robot's pose when the drive starts, and gives back the path from there. */
    private FollowPathAction newPath(Function<Pose2d, Path> path) {
        return new FollowPathAction(follower).setTimeoutMs(GO_TO_TIMEOUT_MS).setPath(path);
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
    KActionSet newGoToShoot(Cell cell, Position... points) {
        return newGoToShoot(cell, points[points.length - 1], newGoTo(points));
    }

    /**
     * The same, but the arm comes down again close to the shooting spot, so it is already down when the robot pushes into Flower 1.
     * Lowering it during the push was too late: the robot was in after 0.5 s, with the arm still on its way (2026-12-29 log).
     */
    KActionSet newGoToShootArmDown(Cell cell, Position... points) {
        return newGoToShoot(cell, points[points.length - 1], newGoTo(points), true);
    }

    private KActionSet newGoToShoot(Cell cell, Position shootPos, FollowPathAction path) {
        return newGoToShoot(cell, shootPos, path, false);
    }

    private KActionSet newGoToShoot(Cell cell, Position shootPos, FollowPathAction path, boolean armDownAtEnd) {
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
        if (armDownAtEnd) {
            Action close = add(newWaitUntilClose(shootPos, FLOWER_LOWER_WITHIN_MM, path), "closeToFlower1", lift);
            add(new FlowerMoveAction(intake, 0, FlowerMech.DOWN_POS), "lowerForFlower1", close);
        }
        return goToShoot;
    }

    private KActionSet newGoToBFromGarden() {
        // Drives forward, so it reaches B facing Flower 1. Backward, the turret swung all the way round on the way.
        // Right from the Garden: straight back off the wall first, then around Flower 2 and the Hive leg.
        FollowPathAction path = newCurveTo(Heading.tangent(), GARDEN_TO_B[3], GARDEN_TO_B[0], GARDEN_TO_B[1], GARDEN_TO_B[2])
                .setTimeoutMs(GARDEN_TO_B_TIMEOUT_MS);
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

    /** From Cell B to the alliance balls, ready to push: two curves that join smoothly in the lane beside the teammate's robot. */
    static Path curveFromBToBalls(Pose2d robot) {
        Heading heading = Heading.linearTo(KalipsoFrame.toPedro(B_TO_BALLS_END).heading);
        return Path.from(robot)
                .bezierTo(heading, KalipsoFrame.toPedro(B_TO_BALLS_PULL_1).position(), KalipsoFrame.toPedro(B_TO_BALLS_PULL_2).position(),
                        KalipsoFrame.toPedro(B_TO_BALLS_LANE).position())
                .bezierTo(heading, KalipsoFrame.toPedro(B_TO_BALLS_PULL_3).position(), KalipsoFrame.toPedro(B_TO_BALLS_PULL_4).position(),
                        KalipsoFrame.toPedro(B_TO_BALLS_END).position());
    }

    /** From the end of the push along the wall: forward all the way. */
    static Path forwardToA(Pose2d robot) {
        return Path.from(robot).lineTo(Heading.tangent(), KalipsoFrame.toPedro(A_SHOOT_AFTER_SIDEWAYS_PUSH_POS).position());
    }

    /** Straight forward (negative = backward) from where the robot is, into a Flower or the teammate's robot. */
    private MoveStraightPIDAction newPushForward(double distanceMM, double timeoutMS) {
        MoveStraightPIDAction push = new MoveStraightPIDAction(driveTrain, distanceMM);
        push.setTimeoutMS(timeoutMS);
        push.setFinishOnPass(true); // going too far is fine: driving back would pull the robot out again
        return push;
    }

    private static final double INTAKE_UNTIL_STOPPED_MS = 1_000_000;

    /** One intake side, on until an IntakeStop. */
    private IntakeFullAction newIntake(IntakeSide side) {
        return new IntakeFullAction(stopper, intake.getModule(side), INTAKE_UNTIL_STOPPED_MS, IntakeConfig.intakePower);
    }
}
