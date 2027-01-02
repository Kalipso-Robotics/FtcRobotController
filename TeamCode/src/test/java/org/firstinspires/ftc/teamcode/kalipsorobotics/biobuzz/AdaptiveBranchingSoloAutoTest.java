package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.ActionResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.DriveConstants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.FollowPathAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFrame;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DecideBranchAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.CheckHiveStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Function;

/** Both faults are from the robot run on 2026-12-27 20:57. */
public class AdaptiveBranchingSoloAutoTest {
    private static final double SPARE_DEG = 3; // the robot stopped up to 1.5 deg and 40 mm away from the plan

    private final double[] frontRps = {20};
    private final DcMotorEx front = motorTurningAt(frontRps);
    private boolean shooterReady = true;
    private final Servo flowerServo = FlowerMechInterlockTest.fakeServo();
    private final Servo stopperServo = FlowerMechInterlockTest.fakeServo();
    private final double[] backRps = {0};
    private final DcMotorEx back = motorTurningAt(backRps);

    /** Garden: only side B (back) runs, and it never turns backward, also when its wheels are stuck. */
    @Test
    public void gardenRunsOnlySideB() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addGardenPickup(null);
        backRps[0] = 0;
        runFor(child(auto.auto, "intakeGarden"), 1000, () -> {
            assertEquals("side B on", 1, back.getPower(), 0);
            assertEquals("side A off", 0, front.getPower(), 0);
        });
    }

    /** The arm goes down 0.5 s after the Garden, once its own intake side is down. */
    @Test
    public void armGoesDownHalfASecondAfterTheGarden() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        flowerServo.setPosition(FlowerMech.UP_POS);
        KActionSet goToB = auto.goToBWithArmDown(new FollowPathAction(null));
        markDone(child(goToB, "goTo"));

        long start = System.currentTimeMillis(), armMovedAt = 0;
        while (!goToB.updateCheckDone() && System.currentTimeMillis() - start < 5000) {
            if (armMovedAt == 0 && flowerServo.getPosition() != FlowerMech.UP_POS) {
                armMovedAt = System.currentTimeMillis() - start;
                assertTrue("its intake is down first", auto.intake.getModule(IntakeSide.FRONT).isDown());
            }
            assertEquals("side A does not run", 0, front.getPower(), 0);
            Thread.sleep(2);
        }
        assertEquals(500, armMovedAt, 100);
        assertEquals(FlowerMech.DOWN_POS, flowerServo.getPosition(), 1e-9);
    }

    /** From the shot at B the robot only drives forward, and that takes it to the same place in the Flower as before. */
    @Test
    public void goesStraightIntoFlower1() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addFlower1AndShot("shot3_B", AdaptiveBranchingSoloAuto.GARDEN_TO_B_PUSH_IN_MM, null);
        for (Object action : children(child(auto.auto, "flower1"))) assertFalse(action instanceof FollowPathAction);

        Position shot = AdaptiveBranchingSoloAuto.B_SHOOT_FROM_FLOWER_2_POS, before = AdaptiveBranchingSoloAuto.FLOWER_1_POS;
        double push = AdaptiveBranchingSoloAuto.B_SHOOT_PUSH_IN_MM;
        double cos = Math.cos(shot.getTheta()), sin = Math.sin(shot.getTheta());
        assertEquals("75 mm closer to Flower 1 than the spot after the alliance balls", AdaptiveBranchingSoloAuto.B_SHOOT_FACING_FLOWER_1_POS.getY() - 75, shot.getY(), 1e-6);
        Position gardenEnd = KalipsoFrame.toKalipso(gardenCurve(265, 3388, 0).end());
        assertEquals("straight at the Flower", -90, Math.toDegrees(gardenEnd.getTheta()), 0.5);
        assertEquals("every branch lines up at the same x", before.getX(), gardenEnd.getX(), 1e-6);
        assertEquals("front of the robot as deep in the Flower as from there",
                shot.getY() + (push + RobotFootprint.FRONT_MM) * sin, gardenEnd.getY() - AdaptiveBranchingSoloAuto.GARDEN_TO_B_PUSH_IN_MM - RobotFootprint.FRONT_MM, 1e-6);
        assertEquals(before.getX() + AdaptiveBranchingSoloAuto.FLOWER_PUSH_IN_MM * cos, shot.getX() + push * cos, 1e-6);
        assertEquals(before.getY() + AdaptiveBranchingSoloAuto.FLOWER_PUSH_IN_MM * sin, shot.getY() + push * sin, 1e-6);
    }

    /** The Garden curve keeps the whole robot off the Hive leg and Flower 2. */
    @Test
    public void gardenCurveHitsNothing() {
        double closest = 200;
        for (Path.Segment segment : gardenCurve(265, 3388, 0).segments()) {
            for (Pose2d pose : segment.poses) {
                Position robot = KalipsoFrame.toKalipso(pose);
                while (closest > 0 && RobotFootprint.overlaps(robot.toPoint(), robot.getTheta(), FieldConfig.HIVE_LEG_LOW_X, closest)) closest -= 5;
            }
        }
        System.out.println("Garden curve: closest to the Hive leg " + closest + " mm, shot at "
                + Turret.launcherPoint(AdaptiveBranchingSoloAuto.B_SHOOT_FACING_FLOWER_1_POS).distanceTo(ShooterConfig.TARGET_POINT_2) + " mm");
        assertTrue("closest to the Hive leg: " + closest, closest >= 50);
    }

    /** Pushed in, the Flower squares the robot up to about -89 deg. The turret then stops a bit short, which must not hold up the shot. */
    @Test
    public void shotInsideFlower1DoesNotWaitForTheTurret() {
        for (Position robot : new Position[]{new Position(1183, 377, Math.toRadians(-89.4)), new Position(1185, 361, Math.toRadians(-90)),
                new Position(1202.3, 361, Math.toRadians(-90)), new Position(1202.3, 361, Math.toRadians(-91))}) {
            double deg = cellBTurretDeg(robot);
            assertTrue("needs " + deg, deg - Turret.clampTurretDeg(deg) < AdaptiveBranchingSoloAuto.TURRET_TOLERANCE_DEG);
        }
    }

    /**
     * Inside Flower 1 there is no intake first: the shot starts as soon as the robot is in, with the stopper open and the intake
     * on for the whole 1400 ms feed, longer than every other shot because the balls come in late. The intake never stops, also when the shooter is not ready yet.
     */
    @Test
    public void flower1IntakesFirstThenShoots() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        Action before = auto.add(new WaitAction(0), "shot2_B");
        Action shot = auto.addFlower1AndShot("shot3_B", AdaptiveBranchingSoloAuto.GARDEN_TO_B_PUSH_IN_MM, before);
        Action pushIn = child(child(auto.auto, "flower1"), "pushIn");
        pushIn.setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
        assertTrue("pushes as long as at Flower 2", AdaptiveBranchingSoloAuto.FLOWER_1_SHOT_PUSH_IN_MS >= AdaptiveBranchingSoloAuto.FLOWER_2_PUSH_IN_MS);
        shooterReady = false; // 21:41 run: the shooter needed 440 ms more, and the intake stood still for 0.6 s
        long start = System.currentTimeMillis(), openAt = 0, closedAt = 0, offMs = 0, last = start;
        boolean wasOn = false;
        while (!shot.getIsDone() && System.currentTimeMillis() - start < 8000) {
            long now = System.currentTimeMillis();
            if (now - start >= AdaptiveBranchingSoloAuto.FLOWER_1_SHOT_PUSH_IN_MS) markDone(pushIn);
            else assertFalse("not before the robot is in", shot.getHasStarted());
            if (now - start >= AdaptiveBranchingSoloAuto.FLOWER_1_SHOT_PUSH_IN_MS + 440) shooterReady = true;
            auto.auto.updateCheckDone();
            boolean open = stopperServo.getPosition() == ModuleConfig.STOPPER_SERVO_OPEN_POS;
            if (open && openAt == 0) openAt = now;
            if (!open && openAt != 0 && closedAt == 0) closedAt = now;
            if (now - start >= 400 && !shot.getHasStarted()) assertTrue("intake on while it pushes", front.getPower() > 0);
            wasOn |= front.getPower() > 0;
            if (wasOn && closedAt == 0 && front.getPower() == 0) offMs += now - last;
            last = now;
            Thread.sleep(2);
        }
        assertTrue("shot done", shot.getIsDone());
        double openAfterInMs = openAt - start - AdaptiveBranchingSoloAuto.FLOWER_1_SHOT_PUSH_IN_MS;
        assertTrue("stopper opens " + openAfterInMs + " ms after the push", openAfterInMs >= 0 && openAfterInMs < 700);
        // 100 ms for the stopper to open, then the feed
        assertEquals("stopper open this long", 100 + AdaptiveBranchingSoloAuto.FLOWER_1_SHOT_FEED_MS, closedAt - openAt, 100);
        assertTrue("intake off for " + offMs + " ms", offMs < 30); // one loop
        assertEquals("intake off after the shot", 0, front.getPower(), 0);
    }

    /** Flower 2: done as soon as the robot is in and the arm has shaken. The intake stays on while leaving, and is off before the shot. */
    @Test
    public void flower2LeavesEarlyWithTheIntakeOn() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        Action flower2 = auto.addFlower2Pickup(false, auto.add(new WaitAction(0), "shot3_B"), new Position(0, 0, 0));
        markDone(child(flower2, "goToFlower"));
        markDone(child(flower2, "pushIn"));
        Action stop = child(auto.auto, "flower2_stopIntake");
        long leftAt = 0, end = System.currentTimeMillis() + 5000;
        while (!stop.getIsDone() && System.currentTimeMillis() < end) {
            auto.auto.updateCheckDone();
            if (flower2.getIsDone() && leftAt == 0) leftAt = System.currentTimeMillis();
            if (!stop.getIsDone()) assertEquals("intake on", IntakeConfig.intakePower, front.getPower(), 0);
            Thread.sleep(2);
        }
        assertEquals("on this long while leaving", 1000, System.currentTimeMillis() - leftAt, 100);
        assertEquals(0, front.getPower(), 0);
        // 1.8 s was too long, 0.8 s too short
        assertEquals(800 + 500, AdaptiveBranchingSoloAuto.FLOWER_2_PUSH_IN_MS, 0);
        // The shortest drive to the next shot took 1.6 s: the intake must be off before the shot
        assertTrue(AdaptiveBranchingSoloAuto.FLOWER_2_INTAKE_AFTER_MS < 1400);
    }

    /** From Flower 1 to Flower 2: arm up 500 ms after the shot, down again close to Flower 2, and the push in waits until it is down. */
    @Test
    public void armGoesUpOnTheWayToFlower2() throws Exception {
        for (boolean driveGivesUp : new boolean[]{false, true}) {
            AdaptiveBranchingSoloAuto auto = newAuto();
            flowerServo.setPosition(FlowerMech.DOWN_POS);
            Position flower2 = AdaptiveBranchingSoloAuto.FLOWER_2_POS;
            SharedData.setOdometryWheelIMUPosition(AdaptiveBranchingSoloAuto.FLOWER_1_POS);
            Action pickup = auto.addFlower2Pickup(true, auto.add(new WaitAction(0), "shot3_B"), AdaptiveBranchingSoloAuto.BESIDE_ALLIANCE_BALLS, flower2);
            Action drive = child(pickup, "goToFlower"), pushIn = child(pickup, "pushIn"), lower = child(pickup, "lowerFlower");
            drive.setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
            try {
                long start = System.currentTimeMillis(), upAt = 0;
                while (System.currentTimeMillis() - start < 1500) {
                    auto.auto.updateCheckDone();
                    if (upAt == 0 && flowerServo.getPosition() == FlowerMech.UP_POS) upAt = System.currentTimeMillis() - start;
                    Thread.sleep(2);
                }
                assertEquals("lifts 500 ms after the shot", 500, upAt, 100);
                assertEquals("stays up while far away", FlowerMech.UP_POS, flowerServo.getPosition(), 0);

                if (driveGivesUp) markDone(drive);
                else SharedData.setOdometryWheelIMUPosition(new Position(flower2.getX(), flower2.getY() - 650, 0));
                long closeAt = System.currentTimeMillis();
                while (!lower.getIsDone() && System.currentTimeMillis() - closeAt < 2000) {
                    auto.auto.updateCheckDone();
                    assertFalse("no push in before the arm is down", pushIn.getHasStarted());
                    Thread.sleep(2);
                }
                assertTrue("down " + (System.currentTimeMillis() - closeAt) + " ms later", lower.getIsDone() && System.currentTimeMillis() - closeAt < 600);
                assertEquals("down, or already shaking", FlowerMech.DOWN_POS, flowerServo.getPosition(), FlowerMech.HOVER_POS - FlowerMech.DOWN_POS + 0.001);
                assertEquals("then only the drive is left to wait for", driveGivesUp, pushIn.dependentActionsDone());
                assertEquals("intake on", IntakeConfig.intakePower, front.getPower(), 0);
            } finally {
                SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
            }
        }
    }

    /** Log 2026-12-29 21:48: from Flower 2 to the shot at B the arm went up and stayed up, so it hit Flower 1 in the push after that shot. */
    @Test
    public void armIsDownAgainBeforeTheShotAtFlower1() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        try {
            flowerServo.setPosition(FlowerMech.DOWN_POS);
            SharedData.setOdometryWheelIMUPosition(AdaptiveBranchingSoloAuto.FLOWER_2_POS);
            Position spot = AdaptiveBranchingSoloAuto.B_SHOOT_FACING_FLOWER_1_POS;
            KActionSet goToB = auto.add(auto.newGoToShootArmDown(HiveStateDetectionAction.Cell.B, spot), "goToShot3_B", new WaitAction(0) {{ isDone = true; }});
            child(goToB, "goTo").setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
            runFor(auto.auto, 1700, () -> { });
            assertEquals("up on the way", FlowerMech.UP_POS, flowerServo.getPosition(), 0);
            SharedData.setOdometryWheelIMUPosition(new Position(spot.getX(), spot.getY() + 650, 0));
            runFor(auto.auto, 100, () -> { });
            assertEquals("down before the drive ends", FlowerMech.DOWN_POS, flowerServo.getPosition(), 0);
            assertFalse(goToB.getIsDone());
            markDone(child(goToB, "goTo"));
            runFor(auto.auto, 300, () -> assertEquals("stays down for the shot", FlowerMech.DOWN_POS, flowerServo.getPosition(), 0));
        } finally {
            SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
        }
    }

    /** Every shot raises both intakes, but the shots before and inside Flower 1 keep the front (and its arm) down. */
    @Test
    public void shotsRaiseTheIntake() throws Exception {
        AdaptiveBranchingSoloAuto parts = newAuto(), auto = new AdaptiveBranchingSoloAuto(); // with the real newShot
        auto.auto = parts.auto;
        auto.intake = parts.intake;
        auto.stopper = parts.stopper;
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        Field sides = ShootAllAction.class.getDeclaredField("sidesToRaise");
        sides.setAccessible(true);
        List<String> found = new ArrayList<>();
        for (Object o : children(auto.auto)) {
            if (o instanceof ShootAllAction) found.add(((Action) o).getName() + Arrays.toString((IntakeSide[]) sides.get(o)));
        }
        String both = "[FRONT, BACK]", back = "[BACK]";
        java.util.Collections.sort(found);
        assertEquals(Arrays.asList("shot1_A" + both, "shot2_A" + both, "shot2_B" + back, "shot3_A" + both, "shot3_B" + back, "shot3_B" + back,
                "shot4_A" + both, "shot4_A" + both, "shot4_B" + back, "shot4_B" + back, "shot4_B" + both), found.subList(0, 11));
        for (String shot5 : found.subList(11, found.size())) assertTrue(shot5, shot5.matches("shot5_[AB]\\[FRONT, BACK]"));
    }

    /** The intakes go up when the shot starts, stay up while it feeds, and come down again for the alliance balls. */
    @Test
    public void raisedIntakeStaysUpForTheShotAndComesDownAfterIt() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        flowerServo.setPosition(FlowerMech.UP_POS);
        IntakeModule sideFront = auto.intake.getModule(IntakeSide.FRONT), sideBack = auto.intake.getModule(IntakeSide.BACK);
        sideFront.lower();
        sideBack.lower();
        ShootAllAction shot = auto.newShot(HiveStateDetectionAction.Cell.A);
        shot.setRaiseIntake(IntakeSide.FRONT, IntakeSide.BACK);
        auto.add(shot, "shot4_A");
        auto.addAllianceBallsPickup(shot, new FollowPathAction(null)).setDependentActions(new WaitAction(0));
        child(auto.auto, "goToAllianceBalls").setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
        long end = System.currentTimeMillis() + 4000;
        boolean fed = false;
        while (!shot.getIsDone() && System.currentTimeMillis() < end) {
            auto.intake.update();
            auto.auto.updateCheckDone();
            if (shot.getIsDone()) break;
            fed |= front.getPower() > 0 && back.getPower() > 0;
            assertEquals("front up", IntakeConfig.SIDE_FRONT.pivotUpPos, sideFront.getPivotPosition(), 0);
            assertEquals("back up", IntakeConfig.SIDE_BACK.pivotUpPos, sideBack.getPivotPosition(), 0);
            Thread.sleep(2);
        }
        assertTrue("fed and done", fed && shot.getIsDone());
        runFor(auto.auto, 100, () -> { });
        assertEquals("front down again", IntakeConfig.SIDE_FRONT.pivotDownPos, sideFront.getPivotPosition(), 0);
        assertEquals("back down again", IntakeConfig.SIDE_BACK.pivotDownPos, sideBack.getPivotPosition(), 0);
    }

    /** Alliance balls: leaves right after the push. Both intakes stay on for 1 s more, and never turn backward, also when one is stuck. */
    @Test
    public void allianceBallsStaysAMomentWithTheIntakesOn() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        Action stay = auto.addAllianceBallsPickup(auto.add(new WaitAction(0), "shot4_A"), new FollowPathAction(null));
        assertEquals("the next drive waits for this", "stayAtAllianceBalls", stay.getName());
        assertTrue(AdaptiveBranchingSoloAuto.ALLIANCE_PUSH_TIMEOUT_MS <= 1500);
        Action never = new WaitAction(0);
        child(auto.auto, "goToAllianceBalls").setDependentActions(never);
        frontRps[0] = 0; // the stuck nectar
        backRps[0] = 20;
        runFor(auto.auto, 900, () -> {
            assertEquals(1, front.getPower(), 0);
            assertEquals(1, back.getPower(), 0);
        });
        assertFalse("not there yet", stay.getIsDone());

        frontRps[0] = 20;
        markDone(child(auto.auto, "goToAllianceBalls"));
        markDone(child(auto.auto, "pushAllianceRobot"));
        runFor(auto.auto, 400, () -> {
            assertFalse("still there", stay.getIsDone());
            assertEquals(1, front.getPower(), 0);
            assertEquals(1, back.getPower(), 0);
        });
        runFor(auto.auto, 200, () -> { });
        assertTrue("then it leaves", stay.getIsDone());
        runFor(auto.auto, 700, () -> assertEquals("on while leaving", 1, back.getPower(), 0));
        runFor(auto.auto, 500, () -> { });
        assertEquals("off before shot 5", 0, front.getPower(), 0);
        assertEquals("off before shot 5", 0, back.getPower(), 0);
    }

    /** Log 2026-12-28 21:00: the back intake stopped 0.8 s after the Garden, too early. */
    @Test
    public void gardenIntakeStaysOnWhileDrivingAway() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addGardenPickup(auto.add(new WaitAction(0), "shot1"));
        child(auto.auto, "goToGarden").setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
        backRps[0] = 20;
        runFor(auto.auto, 500, () -> { });
        markDone(child(auto.auto, "goToGarden"));
        runFor(auto.auto, 1400, () -> assertEquals(1, back.getPower(), 0));
        runFor(auto.auto, 400, () -> { });
        assertEquals("off before shot 2", 0, back.getPower(), 0);
    }

    /** Video 2027-01-01: from Cell B it stopped beside the teammate's robot, then strafed in front of it. Now one curve, straight into the push. */
    @Test
    public void curveFromBToTheAllianceBallsNeverStopsAndHitsNothing() {
        double front = 1857 - RobotFootprint.FRONT_MM; // where it stood in the log of 2026-12-30 14:22
        double[][] boxes = {{0, front - 457, 457, front}, flower2Box()};
        for (double[] at : new double[][]{{1202.3, 551, -90}, {1202.3, 476, -90}, {1185, 365, -90}, {1202, 310, -90}, {1169, 591, -95}, {1230, 520, -87}}) {
            Position from = new Position(at[0], at[1], Math.toRadians(at[2]));
            Path path = AdaptiveBranchingSoloAuto.curveFromBToBalls(KalipsoFrame.toPedro(from));
            assertDriveClear("B to balls", from, 150, boxes, path);
            for (int i = 1; i < path.segments().size(); i++) assertFalse("stops on the way", path.segments().get(i).fromRest);
            List<Pose2d> last = path.segments().get(path.segments().size() - 1).poses;
            Position end = KalipsoFrame.toKalipso(path.end()), before = KalipsoFrame.toKalipso(last.get(last.size() - 2)); // 1 in before the end
            assertEquals("faces the teammate's robot", -1, Math.sin(end.getTheta()), 1e-9);
            assertEquals("comes in straight", 0, end.getX() - before.getX(), 5);
            assertTrue("toward the teammate's robot", end.getY() < before.getY() - 20);
        }
    }

    /** The route where every shot goes in: down beside the balls, sideways to the wall, and backward along it (KAutos V13). */
    @Test
    public void sidewaysToTheAllianceBallsHitsNothing() {
        for (double headingDeg : new double[]{180, -180, 175, -175}) {
            Position[] spots = AdaptiveBranchingSoloAuto.BALLS_SIDEWAYS_FROM_A.clone();
            assertEquals("50 mm closer to the wall than before, to reach the fourth ball", 158.8, spots[1].getX(), 1e-6);
            spots[1] = new Position(RobotFootprint.WIDTH_MM / 2 + 1, spots[1].getY(), spots[1].getTheta()); // the wall stops it here
            Pose2d[] points = Arrays.stream(spots).map(KalipsoFrame::toPedro).toArray(Pose2d[]::new);
            Path path = Path.from(KalipsoFrame.toPedro(787, 3300, Math.toRadians(headingDeg))).waypoints(DriveConstants.FOLLOWER.lookahead, points);
            assertClearOf("to the balls", path, flower2Box(), 20);
            assertClearOf("to the balls", path, FieldConfig.HIVE_LEG_LOW_X, 20);
            Position end = KalipsoFrame.toKalipso(path.end());
            assertEquals("the push starts here", 1977, end.getY(), 1e-6);
            assertEquals("faces 90", 1, Math.sin(end.getTheta()), 1e-9);
        }
    }

    /** Then forward in one line to Cell A (KAutos V13). The turret must reach from there, and it must be able to park from there. */
    @Test
    public void hitRoutePushesAlongTheWallAndDrivesForwardToA() throws Exception {
        // also when the push stopped early because the teammate's robot did not move
        for (double[] at : new double[][]{{208.8, 1429.6, 90}, {210, 1500, 88}, {210, 1720, 92}}) {
            Path toA = AdaptiveBranchingSoloAuto.forwardToA(KalipsoFrame.toPedro(at[0], at[1], Math.toRadians(at[2])));
            assertEquals("one line", 1, toA.segments().size());
            assertFacesTravel(toA, 0);
            Position end = KalipsoFrame.toKalipso(toA.end());
            assertEquals(660.9, end.getX(), 1e-6);
            assertEquals(2934.9, end.getY(), 1e-6);
            assertTurretReaches("shot 5", ShooterConfig.TARGET_POINT_1, end);
            for (double[] off : new double[][]{{0, 0, 0}, {40, 40, 5}, {40, -40, -5}, {-40, 40, 5}, {-40, -40, -5}}) { // it stops a bit off, or is still turning
                Position from = new Position(end.getX() + off[0], end.getY() + off[1], end.getTheta() + Math.toRadians(off[2]));
                Path park = parkFrom(from);
                assertClearOf("park", park, FieldConfig.HIVE_LEG_LOW_X, 50);
                assertClearOf("park", park, flower2Box(), 20);
            }
            assertClearOf("forward to A", toA, flower2Box(), 20);
            assertClearOf("forward to A", toA, FieldConfig.HIVE_LEG_LOW_X, 20);
        }

        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        int sideways = 0, pushes = 0, drives = 0;
        for (Object o : children(auto.auto)) {
            Action action = (Action) o;
            if (action.getName().equals("pushAllianceRobot")) {
                assertTrue(action instanceof MoveStraightPIDAction);
                pushes++;
            }
            if (action.getName().equals("goToAllianceBalls")) {
                drives++;
                if (Math.abs(endOf((FollowPathAction) action).getY() - 1977) < 1) sideways++;
            }
        }
        assertEquals("only the route where every shot goes in", 1, sideways);
        assertEquals("every drive to the balls is followed by a straight push", drives, pushes);
        assertTrue(pushes >= 4);
    }

    /** The arm is up on the way, hovers close to the zone, and only touches the floor at the end. Also when it was still down from a Flower. */
    @Test
    public void armTouchesTheFloorOnlyAtTheEndOfThePark() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        flowerServo.setPosition(FlowerMech.DOWN_POS);
        FollowPathAction drive = new FollowPathAction(null) {
            @Override protected void update() { } // no drivetrain here: the pose is set below
        };
        KActionSet park = auto.newPark(drive);
        Position end = AdaptiveBranchingSoloAuto.PARK_POS;
        Position before = SharedData.getOdometryWheelIMUPosition();
        try {
            double[] awayMM = {2000, 300, 50};
            double[] arm = {FlowerMech.UP_POS, FlowerMech.HOVER_POS, FlowerMech.DOWN_POS};
            for (int i = 0; i < awayMM.length; i++) {
                SharedData.setOdometryWheelIMUPosition(new Position(end.getX() + awayMM[i], end.getY(), 0));
                runFor(park, 1500, () -> { });
                assertEquals(awayMM[i] + " mm away", arm[i], flowerServo.getPosition(), 1e-9);
            }
        } finally {
            SharedData.setOdometryWheelIMUPosition(before);
        }
    }

    private static double[] flower2Box() {
        double half = FieldConfig.FLOWER_SIZE_MM / 2, flowerY = FieldConfig.FLOWER_2_POINT.getY();
        return new double[]{0, flowerY - half, 2 * half, flowerY + half};
    }

    private static Position endOf(FollowPathAction drive) throws Exception {
        Field points = FollowPathAction.class.getDeclaredField("waypoints");
        points.setAccessible(true);
        List<?> list = (List<?>) points.get(drive);
        return list.isEmpty() ? new Position(0, 9999, 0) : KalipsoFrame.toKalipso((Pose2d) list.get(list.size() - 1));
    }

    /** Past the first 12 in, where it still turns from the heading it had, it faces the way it drives (180: backward). */
    private static void assertFacesTravel(Path path, double plusDeg) {
        for (Path.Segment segment : path.segments()) {
            for (int i = 14; i < segment.poses.size() - 1; i++) {
                Pose2d a = segment.poses.get(i - 1), b = segment.poses.get(i), c = segment.poses.get(i + 1);
                double off = b.heading - Math.atan2(c.y - a.y, c.x - a.x) - Math.toRadians(plusDeg);
                assertEquals("at " + KalipsoFrame.toKalipso(b), 1, Math.cos(off), 0.002);
            }
        }
    }

    private static void assertClearOf(String name, Path path, double[] box, double marginMM) {
        assertClearOf(name, path, box, marginMM, 0);
    }

    private static void assertClearOf(String name, Path path, double[] box, double marginMM, double intoWallMM) {
        for (Path.Segment segment : path.segments()) {
            for (Pose2d pose : segment.poses) {
                Position robot = KalipsoFrame.toKalipso(pose);
                assertFalse(name + " too close at " + robot, RobotFootprint.overlaps(robot.toPoint(), robot.getTheta(), box, marginMM));
                for (double[] corner : RobotFootprint.corners(robot.toPoint(), robot.getTheta())) {
                    assertTrue(name + " hits a wall at " + robot, corner[0] > -intoWallMM && corner[1] > 0 && corner[1] < 3606.8);
                }
            }
        }
    }

    /** After the push: from every shooting spot the park route stays off the teammate's robot, the Hive leg, the walls and Flower 1, and ends partly in the park zone. */
    @Test
    public void parkGoesAroundTheAllianceRobot() {
        double[] pushedRobot = {0, 799, 675, 1400}; // the farthest it got in any run of the contact model
        for (Position from : new Position[]{AdaptiveBranchingSoloAuto.A_SHOOT_FROM_BALLS_POS, AdaptiveBranchingSoloAuto.B_SHOOT_FACING_FLOWER_1_POS}) {
            assertDriveClear("park from " + from, from, 0, new double[][]{pushedRobot}, parkFrom(from));
        }
        // The arm's reach is not measured: from the front of the robot to 150 mm past it must be in the zone, and off the wall
        Position end = KalipsoFrame.toKalipso(parkFrom(AdaptiveBranchingSoloAuto.A_SHOOT_FROM_BALLS_POS).end());
        for (double reach = RobotFootprint.FRONT_MM; reach <= RobotFootprint.FRONT_MM + 150; reach += 10) {
            double x = end.getX() + reach * Math.cos(end.getTheta()), y = end.getY() + reach * Math.sin(end.getTheta());
            assertTrue("arm in the park zone at " + x + ", " + y, x > 50 && x < 305 && y > 610 && y < 1219);
        }
    }

    /** Every park ends at PARK_POS with the Flower arm pointing into the zone, and hits nothing. Also when it stands a bit off. */
    @Test
    public void everyParkEndsWithTheArmIntoTheZone() {
        double[][] boxes = {{0, 799, 457, 1400}, flower2Box()};
        for (double[] at : new double[][]{{784, 3304, -88}, {787, 3300, 180}, {787, 3300, -180}, {787, 3200, -90}, {744, 3264, -95}, {830, 3340, -85},
                {700, 2900, 76}, {660.9, 3184.9, 76}, {701, 3145, 71}, {621, 3225, 81}, {787, 3260, -90}, {787, 3050, -90}, {660.9, 2934.9, 73}, {701, 2895, 68}, {1202, 405, -90}, {1202, 476, -90}, {690, 2060, -90}, {532, 2392, 180}, {771, 1895, 90}, {910, 1400, -90}, {809, 1037, -90}, {910, 1000, -90},
                {1209, 551, -90}, {1202, 480, -90}, {1100, 610, -90}, {1169, 591, -95}}) {
            assertParksArmIn(new Position(at[0], at[1], Math.toRadians(at[2])), 0, boxes);
        }
        for (double[] at : new double[][]{{1185, 365, -90}, {470, 2392, 180}, {1050, 3300, -90}}) { // straight out first
            assertParksArmIn(new Position(at[0], at[1], Math.toRadians(at[2])), 150, boxes[0]); // it starts touching the Flower
        }
        for (double y : new double[]{1429.6, 1720}) { // the sideways route, still pushing: backward against the teammate's robot
            assertParksArmIn(new Position(208.8, y, Math.toRadians(90)), 150,
                    new double[]{0, y - RobotFootprint.BACK_MM - 457, 457, y - RobotFootprint.BACK_MM}, flower2Box());
        }
    }

    private static void assertParksArmIn(Position from, double skipMM, double[]... boxes) {
        Path park = parkFrom(from);
        Position end = KalipsoFrame.toKalipso(park.end());
        assertEquals("from " + from, 0, end.toPoint().distanceTo(AdaptiveBranchingSoloAuto.PARK_POS.toPoint()), 1e-6);
        assertEquals("from " + from, 1, Math.cos(end.getTheta() - AdaptiveBranchingSoloAuto.PARK_POS.getTheta()), 1e-6);
        assertDriveClear("park from " + from, from, skipMM, boxes, park);
    }

    private static Path parkFrom(Position from) {
        return AdaptiveBranchingSoloAuto.parkPath(KalipsoFrame.toPedro(from));
    }

    /** On in matches, at 28 s, whatever branch it is on. Off in the NO TIMER version. */
    @Test
    public void forceParkIsOnAt28Seconds() {
        assertTrue(new AdaptiveBranchingSoloAuto().forcePark());
        assertFalse(new AdaptiveBranchingSoloAutoNoTimer().forcePark());
        assertEquals(28000, AdaptiveBranchingSoloAuto.AUTO_LENGTH_MS - AdaptiveBranchingSoloAuto.FORCE_PARK_MS_LEFT, 0);
    }

    /** Cut off on the way between the balls and Cell B (log 2026-12-30 23:41, at 29 s): never back up the field first, and it hits nothing. */
    @Test
    public void forceParkBetweenTheBallsAndBGoesStraightDown() {
        for (Position from : new Position[]{new Position(910, 1400, Math.toRadians(-90)), new Position(910, 1650, Math.toRadians(-90)),
                new Position(778, 1301, Math.toRadians(-90)), new Position(712, 1870, Math.toRadians(-90))}) {
            Path park = parkFrom(from);
            for (Path.Segment segment : park.segments()) {
                for (Pose2d pose : segment.poses) assertTrue(from + " goes back up", KalipsoFrame.toKalipso(pose).getY() <= from.getY() + 1);
            }
            assertDriveClear("park from " + from, from, 0, new double[][]{{0, 799, 457, 1400}}, park);
        }
    }

    /** Leaving the push for shot 5 at Cell A, or to park. The first 150 mm are skipped: there it still touches the teammate's robot. */
    @Test
    public void leavingThePushGoesAroundTheAllianceRobot() {
        // pushed all the way, and not moved at all (log 2026-12-30 14:22: we stood at y 1857 against it). It is 18 in long
        for (Position from : new Position[]{AdaptiveBranchingSoloAuto.ALLIANCE_PUSH_END_POS, new Position(188, 1857, Math.toRadians(-90))}) {
        double front = from.getY() - RobotFootprint.FRONT_MM;
        double[][] pushedRobot = {{0, front - 457, 457, front}};
        assertDriveClear("to A", from, 150, new double[][]{pushedRobot[0], flower2Box()}, AdaptiveBranchingSoloAuto.BALLS_TO_A);
        assertDriveClear("forced park", from, 150, pushedRobot, parkFrom(from));
        }
    }

    private static void assertDriveClear(String name, Position from, double skipMM, double[][] boxes, Position... points) {
        Pose2d[] poses = Arrays.stream(points).map(KalipsoFrame::toPedro).toArray(Pose2d[]::new);
        assertDriveClear(name, from, skipMM, boxes, Path.from(KalipsoFrame.toPedro(from)).waypoints(DriveConstants.FOLLOWER.lookahead, poses));
    }

    private static void assertDriveClear(String name, Position from, double skipMM, double[][] boxes, Path path) {
        double half = FieldConfig.FLOWER_SIZE_MM / 2, flowerX = FieldConfig.FLOWER_1_POINT.getX();
        double[] flower1 = {flowerX - half, 0, flowerX + half, 2 * half};
        for (Path.Segment segment : path.segments()) {
            for (Pose2d pose : segment.poses) {
                Position robot = KalipsoFrame.toKalipso(pose);
                if (robot.toPoint().distanceTo(from.toPoint()) < skipMM) continue;
                for (double[] box : boxes) assertFalse(name + " hits the teammate's robot at " + robot, RobotFootprint.overlaps(robot.toPoint(), robot.getTheta(), box, 20));
                assertFalse(name + " hits the Hive leg at " + robot, RobotFootprint.overlaps(robot.toPoint(), robot.getTheta(), FieldConfig.HIVE_LEG_LOW_X, 20));
                assertFalse(name + " hits Flower 1 at " + robot, RobotFootprint.overlaps(robot.toPoint(), robot.getTheta(), flower1, 0));
                for (double[] corner : RobotFootprint.corners(robot.toPoint(), robot.getTheta())) {
                    assertTrue(name + " hits a wall at " + robot, corner[0] > 0 && corner[1] > 0);
                }
            }
        }
    }

    /** The whole chart: on the route where every shot goes in, each step waits for the right one, and nothing is left waiting forever. */
    @Test
    public void hitRouteRunsInOrder() throws Exception {
        assertEquals(Arrays.asList("shot1_A", "goToGarden", "goToShot2_B", "shot2_B", "flower1", "shot3_B", "flower2", "goToShot4_B",
                "goToShot4_A", "shot4_A", "goToAllianceBalls", "pushAllianceRobot", "goToShot5_A", "shot5_A"), routeOrder("decideShot4_check"));
    }

    /** Shot 1 missed: it finds out in front of Flower 1, and drives back to Cell A for shot 2. */
    @Test
    public void goesBackToAWhenShot1Missed() throws Exception {
        assertEquals(Arrays.asList("shot1_A", "goToGarden", "goToShot2_B", "goToShot2_A", "shot2_A", "flower2"),
                routeOrder("decideShot2_check").subList(0, 6));
    }

    /** Shot 2 at Cell B: already seen up on the way = shoot at once. Down = look 500 ms longer, up in that time = shoot, else Cell A. */
    @Test
    public void shoots2AtOnceWhenBIsUpAndLooksHalfASecondWhenItIsNot() throws Exception {
        HiveStateDetectionAction.Cell a = HiveStateDetectionAction.Cell.A, b = HiveStateDetectionAction.Cell.B;
        try {
            for (int upAfterMs : new int[]{0, 200, -1}) { // -1 = never
                AdaptiveBranchingSoloAuto auto = newAuto();
                auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
                Action check = child(auto.auto, "decideShot2_check");
                check.setDependentActions();
                SharedData.resetHiveState(a);
                if (upAfterMs == 0) SharedData.setHiveUpCell(b, SharedData.HiveUpCellSource.SEEN);
                long start = System.currentTimeMillis();
                while (!check.updateCheckDone() && System.currentTimeMillis() - start < 3000) {
                    if (upAfterMs > 0 && System.currentTimeMillis() - start >= upAfterMs) SharedData.setHiveUpCell(b, SharedData.HiveUpCellSource.SEEN);
                    Thread.sleep(2);
                }
                assertEquals("up after " + upAfterMs, upAfterMs < 0 ? 500 : upAfterMs, System.currentTimeMillis() - start, 60);
                assertEquals(upAfterMs < 0 ? a : b, check.getActionResult().get());
            }
        } finally {
            SharedData.resetHiveState();
        }
    }

    /**
     * Log 2026-12-31 18:32:47: after both shots at B, Cell A was still on its way up. Vision had already seen A's
     * tags, so it took the swing for A going down, said B, and the robot drove back to B. We shot at B, so A is what comes up.
     */
    @Test
    public void aSlowTipAfterBothShotsAtBMeansCellAIsComingUp() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        Field look = CheckHiveStateAction.class.getDeclaredField("lookCell");
        look.setAccessible(true);
        int found = 0;
        try {
            for (Object o : children(auto.auto)) {
                Action check = (Action) o;
                if (!"decideShot4_check".equals(check.getName()) || look.get(check) != HiveStateDetectionAction.Cell.B) continue;
                Field tipEnds = CheckHiveStateAction.class.getDeclaredField("tipEndsAt");
                tipEnds.setAccessible(true);
                if (tipEnds.get(check) == null) continue; // the look after shot 3 at Cell A
                found++;
                SharedData.resetHiveState(HiveStateDetectionAction.Cell.A);
                SharedData.setHiveUpCell(HiveStateDetectionAction.Cell.B, SharedData.HiveUpCellSource.TIP);
                SharedData.setHiveTipping(true);
                check.setDependentActions();
                assertTrue("decides at once, no waiting", check.updateCheckDone());
                assertEquals(HiveStateDetectionAction.Cell.A, check.getActionResult().get());
            }
        } finally {
            SharedData.resetHiveState();
        }
        assertEquals("only the look after both shots at B", 1, found);
    }

    private static final List<String> UP_TO_SHOT_4 = Arrays.asList("shot1_A", "goToGarden", "goToShot2_B", "shot2_B", "flower1", "shot3_B",
            "flower2", "goToShot4_B");

    /** Cell B is still up after both shots: shot 4 right there, the alliance balls and the push, and those at Cell A. */
    @Test
    public void shootsAtBWhenTheSecondTipDidNotHappen() throws Exception {
        List<String> expected = new ArrayList<>(UP_TO_SHOT_4);
        expected.addAll(Arrays.asList("shot4_B", "goToAllianceBalls", "pushAllianceRobot", "goToShot5_A", "shot5_A"));
        assertEquals(expected, routeOrder(""));
    }

    /** The look for shot 4 only starts after the wait at Cell B, and the wait only after the drive. */
    @Test
    public void waitsAtCellBBeforeLookingForShot4() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        WaitAction flower2 = auto.add(new WaitAction(0), "flower2");
        java.lang.reflect.Method shot4 = AdaptiveBranchingSoloAuto.class.getDeclaredMethod("addShot4AfterBothShotsAtB", Action.class);
        shot4.setAccessible(true);
        shot4.invoke(auto, flower2);
        Action drive = child(auto.auto, "goToShot4_B"), wait = child(auto.auto, "waitForTip"), look = child(auto.auto, "decideShot4_check");
        markDone(flower2);
        assertFalse(wait.dependentActionsDone());
        markDone(drive);
        assertTrue(wait.dependentActionsDone());
        assertFalse(look.dependentActionsDone());
        markDone(wait);
        assertTrue(look.dependentActionsDone());
        assertEquals(500, AdaptiveBranchingSoloAuto.SHOT_4_WAIT_AT_B_MS, 0);
    }

    /** From Flower 2 to B, and from there to Cell A for shot 4. The teammate's robot is not pushed yet. */
    @Test
    public void shot4DrivesHitNothing() {
        double front = 1857 - RobotFootprint.FRONT_MM; // where it stood in the log of 2026-12-30 14:22
        double[] teammate = {0, front - 457, 457, front};
        assertDriveClear("Flower 2 to B", AdaptiveBranchingSoloAuto.FLOWER_2_POS, 150, new double[][]{teammate}, AdaptiveBranchingSoloAuto.FLOWER_2_TO_B);
        assertDriveClear("B to A for shot 4", AdaptiveBranchingSoloAuto.B_SHOOT_FROM_FLOWER_2_POS, 0, new double[][]{teammate, flower2Box()}, AdaptiveBranchingSoloAuto.B_TO_A);
    }

    /** Shot 5 never looks at the Hive: every route drives there and shoots. At Cell B when shot 1 missed and shot 2 or 3 tipped, else at Cell A. */
    @Test
    public void shot5ShootsWithoutLooking() throws Exception {
        String missed1 = "decideShot2_check";
        String[][] routes = {{"decideShot4_check", "A"}, {"", "A"}, {missed1 + "|decideShot3_check.*|decideShot4_check", "A"},
                {missed1, "B"}, {missed1 + "|decideShot3_check.*", "B"}};
        for (String[] route : routes) {
            List<String> order = routeOrder(route[0]);
            assertEquals(route[0], Arrays.asList("goToAllianceBalls", "pushAllianceRobot", "goToShot5_" + route[1], "shot5_" + route[1]),
                    order.subList(order.size() - 4, order.size()));
        }
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        for (Object o : children(auto.auto)) assertFalse(((Action) o).getName().startsWith("decideShot5"));
    }

    private static final List<String> MISSED_1_UP_TO_SHOT_3 = Arrays.asList("shot1_A", "goToGarden", "goToShot2_B", "goToShot2_A", "shot2_A",
            "flower2", "goToShot3_B");

    /** Shot 1 missed: from Flower 2 straight to Cell B, no look before it. B up at the first or at the second look = shoot there. */
    @Test
    public void drivesToBForShot3WhenShot1Missed() throws Exception {
        List<String> expected = new ArrayList<>(MISSED_1_UP_TO_SHOT_3);
        expected.addAll(Arrays.asList("shot3_B", "flower1", "shot4_B"));
        for (String secondLook : new String[]{"", "|decideShot3_check"}) {
            assertEquals(expected, routeOrder("decideShot2_check.*" + secondLook).subList(0, expected.size()));
        }
    }

    /** Cell B is still down at the second look: never shoots at B, but goes back to Cell A, and on to Flower 1. */
    @Test
    public void goesBackToAForShot3WhenBStaysDown() throws Exception {
        List<String> expected = new ArrayList<>(MISSED_1_UP_TO_SHOT_3);
        expected.addAll(Arrays.asList("goToShot3_A", "shot3_A", "flower1"));
        assertEquals(expected, routeOrder("decideShot2_check.*|decideShot3_check.*").subList(0, expected.size()));
    }

    /** Shot 3 from Flower 2 to B, back to A, and on to Flower 1. The teammate's robot is not pushed yet. */
    @Test
    public void shot3DrivesHitNothing() {
        double front = 1857 - RobotFootprint.FRONT_MM; // where it stood in the log of 2026-12-30 14:22
        double[] teammate = {0, front - 457, 457, front};
        assertDriveClear("Flower 2 to B", AdaptiveBranchingSoloAuto.FLOWER_2_POS, 150, new double[][]{teammate}, AdaptiveBranchingSoloAuto.FLOWER_2_TO_B);
        Position[] toA = AdaptiveBranchingSoloAuto.FLOWER_1_TO_A;
        double[][] both = {teammate, flower2Box()};
        assertDriveClear("B back to A", AdaptiveBranchingSoloAuto.B_SHOOT_FROM_FLOWER_2_POS, 0, both, toA);
        assertDriveClear("A to Flower 1", toA[toA.length - 1], 0, both, AdaptiveBranchingSoloAuto.A_TO_FLOWER_1);
    }

    /** From the push to Cell B, also when the teammate's robot did not move. The first 150 mm are skipped: there it still touches it. */
    @Test
    public void shot5FromTheBallsToBHitsNothing() {
        for (Position from : new Position[]{AdaptiveBranchingSoloAuto.ALLIANCE_PUSH_END_POS, new Position(253, 1831, Math.toRadians(-92))}) {
            double front = from.getY() - RobotFootprint.FRONT_MM;
            assertDriveClear("balls to B", from, 150, new double[][]{{0, front - 457, 457, front}, flower2Box()}, AdaptiveBranchingSoloAuto.BALLS_TO_B);
        }
    }

    /** Runs the whole chart. Every look at the Hive finds the Cell it looks at up, except the ones whose name matches lookFindsItDown. */
    private List<String> routeOrder(String lookFindsItDown) throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        List<String> order = new ArrayList<>();
        for (int i = 0; i < 200 && auto.lastShots.stream().noneMatch(Action::getIsDone); i++) {
            auto.auto.updateCheckDone(); // the drives are replaced below, before they can start
            for (Object o : children(auto.auto)) {
                Action action = (Action) o;
                boolean ready = !action.getIsDone() && !action.getIsDisabled() && action.dependentActionsDone();
                if (!ready || action instanceof DecideBranchAction) continue;
                if (action.getName().startsWith("feedOver")) {
                    action.updateCheckDone(); // done with its shot
                    continue;
                }
                markDone(action);
                if (action.getName().matches(lookFindsItDown)) answer(action, false);
                if (action.getName().matches("shot.*|flower[12]|goTo.*|push.*")) order.add(action.getName());
            }
        }
        return order;
    }

    /** After every shot the shooter already gets ready for the next one, with the speed for the spot it will shoot from. */
    @Test
    public void shooterGetsReadyForTheNextShotAsSoonAsAShotEnds() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        SharedData.setOdometryWheelIMUPosition(new Position(210, 3378, 0)); // far from every shot: must not matter
        List<String> readyFor = new ArrayList<>();
        try {
            for (int i = 0; i < 200 && auto.lastShots.stream().noneMatch(Action::getIsDone); i++) {
                auto.auto.updateCheckDone();
                for (Object o : children(auto.auto)) {
                    Action action = (Action) o;
                    boolean ready = !action.getIsDone() && !action.getIsDisabled() && action.dependentActionsDone();
                    if (!ready || action instanceof DecideBranchAction) continue;
                    if (action.getName().matches("(spinUp|feedOver).*")) {
                        action.updateCheckDone();
                        continue;
                    }
                    if (action.getName().startsWith("shot") && !action.getName().equals("shot1_A")) {
                        assertEquals(action.getName(), ShooterRunMode.SHOOT_USING_FIXED_POINT, run(auto).getShooterRunMode());
                        readyFor.add(action.getName() + " " + (run(auto).getTargetPoint() == ShooterConfig.TARGET_POINT_1 ? "A" : "B")
                                + " " + Math.round(run(auto).getDistanceMM()));
                    }
                    if (action.getName().startsWith("goToShot")) child(action, "spinUp").updateCheckDone(); // it corrects the guess
                    markDone(action);
                    if (action.getName().equals("decideShot4_check")) answer(action, false); // 2 tips: on to Cell A
                }
            }
        } finally {
            SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
        }
        assertEquals(Arrays.asList(
                "shot2_B B " + distanceMM(AdaptiveBranchingSoloAuto.B_SHOOT_FROM_GARDEN_POS, ShooterConfig.TARGET_POINT_2),
                "shot3_B B " + distanceMM(AdaptiveBranchingSoloAuto.IN_FLOWER_1_POS, ShooterConfig.TARGET_POINT_2),
                "shot4_A A " + distanceMM(AdaptiveBranchingSoloAuto.A_SHOOT_FROM_FLOWER_2_POS, ShooterConfig.TARGET_POINT_1),
                "shot5_A A " + distanceMM(AdaptiveBranchingSoloAuto.A_SHOOT_AFTER_SIDEWAYS_PUSH_POS, ShooterConfig.TARGET_POINT_1)), readyFor);
    }

    /** Every drive to a shot, in every branch, sets the shooter for that shot's Cell: it corrects a wrong guess made before a decision. */
    @Test
    public void everyDriveToAShotSetsTheShooterForItsCell() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        int drives = 0;
        for (Object o : children(auto.auto)) {
            String name = ((Action) o).getName();
            if (!name.startsWith("goToShot")) continue;
            drives++;
            run(auto).setShooterRunMode(ShooterRunMode.STOP);
            assertTrue(name, child((Action) o, "spinUp").updateCheckDone());
            assertEquals(name, ShooterRunMode.SHOOT_USING_FIXED_POINT, run(auto).getShooterRunMode());
            assertEquals(name, name.endsWith("A") ? ShooterConfig.TARGET_POINT_1 : ShooterConfig.TARGET_POINT_2, run(auto).getTargetPoint());
        }
        assertTrue("found " + drives, drives > 8);
    }

    /** Hit on the way, the robot is not where it should be: once the shot starts, only where it really is counts. */
    @Test
    public void theShotItselfUsesWhereTheRobotReallyIs() throws Exception {
        AdaptiveBranchingSoloAuto parts = newAuto(), auto = new AdaptiveBranchingSoloAuto(); // with the real newShot
        auto.auto = parts.auto;
        auto.intake = parts.intake;
        auto.stopper = parts.stopper;
        setRun(auto, run(parts));
        auto.shooter = run(parts).getShooter();
        auto.turretAutoAlign = new TurretAutoAlign(null, null, ShooterConfig.TARGET_POINT_1) {
            @Override protected void update() { }
            @Override public boolean isWithinRange() { return true; }
        };
        auto.newSpinUp(HiveStateDetectionAction.Cell.A, AdaptiveBranchingSoloAuto.A_SHOOT_FROM_FLOWER_2_POS).updateCheckDone();
        double planned = run(auto).getDistanceMM();
        Position bumped = new Position(500, 2900, Math.toRadians(150));
        SharedData.setOdometryWheelIMUPosition(bumped);
        try {
            auto.newShot(HiveStateDetectionAction.Cell.A).updateCheckDone();
            assertEquals(ShooterRunMode.SHOOT_USING_CURRENT_POINT, run(auto).getShooterRunMode());
            assertEquals(distanceMM(bumped, ShooterConfig.TARGET_POINT_1), Math.round(run(auto).getDistanceMM()));
            assertTrue("really another distance", Math.abs(planned - run(auto).getDistanceMM()) > 50);
        } finally {
            SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
        }
    }

    /** Shot 4 does not wait for the arm. The shot takes over the lift, and the front intake must not come down again under it. */
    @Test
    public void theShotStartsAsSoonAsTheDriveIsOver() throws Exception {
        for (long driveMs : new long[]{300, 990, 1010, 1200, 1360, 1800}) { // before, while and after the arm goes up by itself
            AdaptiveBranchingSoloAuto auto = newAuto();
            IntakeModule sideFront = auto.intake.getModule(IntakeSide.FRONT);
            sideFront.lower();
            flowerServo.setPosition(FlowerMech.DOWN_POS);
            KActionSet goToA = auto.add(auto.newGoToShoot(HiveStateDetectionAction.Cell.A, AdaptiveBranchingSoloAuto.A_SHOOT_POS), "goToShot4_A", new WaitAction(0) {{ isDone = true; }});
            Action drive = child(goToA, "goTo");
            drive.setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
            ShootAllAction shot = auto.newShot(HiveStateDetectionAction.Cell.A);
            shot.setRaiseIntake(IntakeSide.FRONT, IntakeSide.BACK);
            auto.add(shot, "shot4_A", goToA);

            long start = System.currentTimeMillis(), shotAt = 0;
            boolean wasUp = false;
            while (System.currentTimeMillis() - start < driveMs + 900) {
                long now = System.currentTimeMillis() - start;
                if (now >= driveMs) markDone(drive);
                auto.intake.update();
                auto.auto.updateCheckDone();
                if (shotAt == 0 && shot.getHasStarted()) shotAt = now;
                if (now < Math.min(driveMs, 1000) - 20) assertEquals("arm stays down in the Flower", FlowerMech.DOWN_POS, flowerServo.getPosition(), 0);
                boolean up = shotAt > 0 && sideFront.getPivotPosition() == IntakeConfig.SIDE_FRONT.pivotUpPos;
                assertFalse("front intake came down again, drive " + driveMs, wasUp && !up);
                wasUp |= up;
                Thread.sleep(2);
            }
            assertEquals("shot starts when the drive ends", driveMs, shotAt, 60);
            assertEquals("arm up", FlowerMech.UP_POS, flowerServo.getPosition(), 0);
            assertTrue("front intake up, drive " + driveMs, wasUp);
        }
    }

    /**
     * The drive starts with the closing stopper. The intakes wait until it is closed, or a new ball could slip out. Not at
     * Flower 1: the robot is right in front of it, so its intake just stays on after the feed (2026-12-28 log: it came on 0.2 s late).
     */
    @Test
    public void theNextDriveStartsWhenTheFeedEnds() throws Exception {
        for (String pickup : new String[]{"goToGarden", "flower1", "flower2", "goToAllianceBalls"}) {
            AdaptiveBranchingSoloAuto auto = newAuto();
            backRps[0] = 20;
            ShootAllAction shot = auto.add(auto.newShot(HiveStateDetectionAction.Cell.A), "shot");
            shot.setShootTimeMs(300);
            switch (pickup) {
                case "goToGarden": auto.addGardenPickup(shot); break;
                case "flower1": auto.addFlower1AndShot("nextShot", 300, shot); break;
                case "flower2": auto.addFlower2Pickup(false, shot, new Position(0, 0, 0)); break;
                default: auto.addAllianceBallsPickup(shot, new FollowPathAction(null));
            }
            Action drive = child(auto.auto, pickup);
            List<Action> waitsFor = new ArrayList<>(dependencies(drive));
            drive.setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
            boolean staysOn = pickup.equals("flower1");
            long openedAt = 0, closingAt = 0, driveAt = 0, doneAt = 0, start = System.currentTimeMillis();
            while (doneAt == 0 && System.currentTimeMillis() - start < 3000) {
                auto.intake.update();
                auto.auto.updateCheckDone();
                long now = System.currentTimeMillis();
                boolean open = stopperServo.getPosition() == ModuleConfig.STOPPER_SERVO_OPEN_POS;
                if (open && openedAt == 0) openedAt = now;
                if (!open && openedAt != 0 && closingAt == 0) closingAt = now;
                if (driveAt == 0 && waitsFor.stream().allMatch(Action::getIsDone)) {
                    driveAt = now;
                    assertFalse(pickup + ": the stopper closes while driving", open);
                }
                if (shot.getIsDone()) doneAt = now;
                else if (closingAt != 0 && staysOn) {
                    assertEquals("back off", 0, back.getPower(), 0);
                    if (now - closingAt > 20) assertEquals("front on before the robot is in", 1, front.getPower(), 0);
                } else if (closingAt != 0) assertEquals(pickup + ": no intake before the stopper is closed", 0, front.getPower() + back.getPower(), 0);
                Thread.sleep(2);
            }
            assertTrue(pickup + " starts", driveAt > 0);
            assertEquals(pickup + " starts when the stopper starts to close", closingAt, driveAt, 15);
            assertTrue(pickup + " starts before the shot is over: " + (doneAt - driveAt), doneAt - driveAt > 50);
        }
    }

    /** Parking starts when the last feed ends. From then on no shot closes the stopper any more, so parking does. */
    @Test
    public void parkingStartsWhenTheLastFeedEndsAndClosesTheStopper() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.shooter = run(auto).getShooter();
        auto.turretAutoAlign = new TurretAutoAlign(null, null, ShooterConfig.TARGET_POINT_1) {
            @Override protected void update() { }
        };
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        assertEquals("one end per branch", 5, auto.lastShots.size());
        for (Action last : auto.lastShots) assertTrue(last.getName(), last.getName().matches("feedOver_shot5_[AB]"));
        stopperServo.setPosition(ModuleConfig.STOPPER_SERVO_OPEN_POS);
        run(auto).setShooterRunMode(ShooterRunMode.SHOOT_USING_FIXED_POINT); // spinning, as after a shot
        assertTrue(run(auto).getTargetRPS() > 0);
        auto.stopEverythingButDrive();
        assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopperServo.getPosition(), 0);
        run(auto).updateCheckDone(); // the aim thread goes on updating it: it must not spin up again
        assertEquals(ShooterRunMode.STOP, run(auto).getShooterRunMode());
        assertEquals(0, run(auto).getTargetRPS(), 0);
        assertEquals(0, auto.shooter.getShooterMotor().getPower(), 0);
    }

    /** A real shot sets the shooter back to the live position when its stopper closes. That must not undo the spin up for the next one. */
    @Test
    public void theSpinUpLastsAfterARealShot() throws Exception {
        AdaptiveBranchingSoloAuto parts = newAuto(), auto = new AdaptiveBranchingSoloAuto(); // with the real newShot
        auto.auto = parts.auto;
        auto.intake = parts.intake;
        auto.stopper = parts.stopper;
        setRun(auto, run(parts));
        auto.shooter = run(parts).getShooter();
        auto.turretAutoAlign = new TurretAutoAlign(null, null, ShooterConfig.TARGET_POINT_1) {
            @Override protected void update() { }
            @Override public boolean isWithinRange() { return true; }
        };
        ShootAllAction shot = auto.add(auto.newShot(HiveStateDetectionAction.Cell.B), "shot2_B");
        shot.setShooterReadyTimeoutMs(20); // the fake flywheel never turns
        shot.setShootTimeMs(100);
        auto.addSpinUp("shot4", HiveStateDetectionAction.Cell.A, AdaptiveBranchingSoloAuto.A_SHOOT_FROM_FLOWER_2_POS, shot);
        runFor(auto.auto, 60, () -> assertEquals("this shot first", ShooterConfig.TARGET_POINT_2, run(auto).getTargetPoint()));
        long end = System.currentTimeMillis() + 3000;
        while (!child(auto.auto, "spinUp_shot4").getIsDone() && System.currentTimeMillis() < end) {
            auto.auto.updateCheckDone();
            Thread.sleep(2);
        }
        runFor(auto.auto, 300, () -> { });
        assertTrue(shot.getIsDone());
        assertEquals(ShooterRunMode.SHOOT_USING_FIXED_POINT, run(auto).getShooterRunMode());
        assertEquals(ShooterConfig.TARGET_POINT_1, run(auto).getTargetPoint());
    }

    /** Preload shot: both intakes go from the init position to hover (pivotUpPos) right at START, while the shot still waits for the shooter. */
    @Test
    public void bothIntakesHoverDuringThePreloadShot() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        flowerServo.setPosition(FlowerMech.UP_POS); // as in init
        WaitAction startDelay = auto.add(new WaitAction(100), "startDelay");
        auto.addShot1(startDelay);
        child(auto.auto, "goToGarden").setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
        Action shot = child(auto.auto, "shot1_A");
        IntakeModule sideFront = auto.intake.getModule(IntakeSide.FRONT), sideBack = auto.intake.getModule(IntakeSide.BACK);
        shooterReady = false;
        long start = System.currentTimeMillis(), shotAt = 0;
        boolean fed = false;
        while (!shot.getIsDone() && System.currentTimeMillis() - start < 4000) {
            auto.intake.update();
            auto.auto.updateCheckDone();
            if (shot.getIsDone()) break;
            if (shotAt == 0 && shot.getHasStarted()) shotAt = System.currentTimeMillis();
            if (shotAt != 0 && System.currentTimeMillis() - shotAt > 300) shooterReady = true;
            if (!shooterReady) assertEquals("still waiting for the shooter", ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopperServo.getPosition(), 0);
            fed |= stopperServo.getPosition() == ModuleConfig.STOPPER_SERVO_OPEN_POS;
            boolean hover = shotAt != 0; // the start delay keeps the robot in its starting size
            assertEquals("front", hover ? IntakeConfig.SIDE_FRONT.pivotUpPos : IntakeConfig.SIDE_FRONT.initPivotPos, sideFront.getPivot().getPosition(), 0);
            assertEquals("back", hover ? IntakeConfig.SIDE_BACK.pivotUpPos : IntakeConfig.SIDE_BACK.initPivotPos, sideBack.getPivot().getPosition(), 0);
            Thread.sleep(2);
        }
        assertTrue("shot and done", fed && shot.getIsDone());
        runFor(auto.auto, 100, () -> { });
        assertEquals("back down for the Garden", IntakeConfig.SIDE_BACK.pivotDownPos, sideBack.getPivot().getPosition(), 0);
        assertEquals("front still at hover", IntakeConfig.SIDE_FRONT.pivotUpPos, sideFront.getPivot().getPosition(), 0);
    }

    /** A branch that is not taken: nothing after its shots may start. */
    @Test
    public void aSkippedShotAlsoSkipsTheDriveAfterIt() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        ShootAllAction shot = auto.add(auto.newShot(HiveStateDetectionAction.Cell.A), "shot");
        auto.addAllianceBallsPickup(shot, new FollowPathAction(null));
        shot.setDisabled(true);
        runFor(auto.auto, 30, () -> { });
        assertTrue(child(auto.auto, "goToAllianceBalls").getIsDisabled());
        assertTrue(child(auto.auto, "pushAllianceRobot").getIsDisabled());
    }

    @SuppressWarnings("unchecked")
    private static List<Action> dependencies(Action action) throws Exception {
        Field field = Action.class.getDeclaredField("dependentActions");
        field.setAccessible(true);
        return (List<Action>) field.get(action);
    }

    /** Shot 1's balls were out about 0.6 s into the feed (log 2026-12-30). Shot 2 was empty after 0.5 s in the video of 2026-12-28. The last ball of shot 5 needs 0.9 s. */
    @Test
    public void feedTimes() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        Field wait = ShootAllAction.class.getDeclaredField("shootTimeWait");
        wait.setAccessible(true);
        for (Object o : children(auto.auto)) {
            if (!(o instanceof ShootAllAction)) continue;
            String name = ((Action) o).getName();
            if (name.matches("shot[34]_B")) continue; // can be inside Flower 1: see flower1ShootsWhileTheBallsComeIn
            double feedMs = name.startsWith("shot1_") ? 900 : name.startsWith("shot2_") ? 650 : 1000;
            assertEquals(name, feedMs, waitTimeMs((WaitAction) wait.get(o)), 0);
        }
    }

    private static ShooterRun run(AdaptiveBranchingSoloAuto auto) {
        try {
            return (ShooterRun) runField().get(auto);
        } catch (Exception e) {
            throw new AssertionError(e);
        }
    }

    private static void setRun(AdaptiveBranchingSoloAuto auto, ShooterRun run) throws Exception {
        runField().set(auto, run);
    }

    private static Field runField() throws Exception {
        Field run = KOpMode.class.getDeclaredField("shooterRun");
        run.setAccessible(true);
        return run;
    }

    private static double waitTimeMs(WaitAction wait) throws Exception {
        for (Field field : WaitAction.class.getDeclaredFields()) {
            field.setAccessible(true);
            if (field.getName().toLowerCase().contains("wait")) return ((Number) field.get(wait)).doubleValue();
        }
        throw new AssertionError("no wait time field");
    }

    private static long distanceMM(Position robot, Point cell) {
        return Math.round(Turret.launcherPoint(robot).distanceTo(cell));
    }

    /** The turret could not reach its aim at B and in Flower 1, so both shots waited 3 s and then missed. */
    @Test
    public void turretReachesCellBFromTheGardenCurve() {
        Position end = null;
        for (double[] start : new double[][]{{265, 3388, 0}, {210, 3378, 0}, {300, 3400, 5}}) {
            end = KalipsoFrame.toKalipso(gardenCurve(start[0], start[1], start[2]).end());
            assertTurretReachesCellB("end of the Garden curve", end);
        }
        // The robot stopped 26 mm and 5 deg past the plan
        assertTurretReachesCellB("measured miss", new Position(end.getX() + 26, end.getY(), end.getTheta() - Math.toRadians(5)));
    }

    @Test
    public void turretReachesCellBFromFlower1AndB() {
        Position flower = AdaptiveBranchingSoloAuto.FLOWER_1_POS;
        double in = AdaptiveBranchingSoloAuto.FLOWER_PUSH_IN_MM;
        for (double pushed : new double[]{0, in / 2, in}) {
            assertTurretReachesCellB("Flower 1, pushed in " + pushed, new Position(flower.getX() + pushed * Math.cos(flower.getTheta()),
                    flower.getY() + pushed * Math.sin(flower.getTheta()), flower.getTheta()));
        }
        assertTurretReachesCellB("B", AdaptiveBranchingSoloAuto.B_SHOOT_FACING_FLOWER_1_POS);
        assertTurretReaches("last shot at A", ShooterConfig.TARGET_POINT_1, AdaptiveBranchingSoloAuto.A_SHOOT_FROM_BALLS_POS);
        assertTurretReachesCellB("B after Flower 2", AdaptiveBranchingSoloAuto.B_SHOOT_FROM_FLOWER_2_POS);
    }

    private static Path gardenCurve(double x, double y, double headingDeg) {
        Vector2d[] points = new Vector2d[AdaptiveBranchingSoloAuto.GARDEN_TO_B.length];
        for (int i = 0; i < points.length; i++) points[i] = KalipsoFrame.toPedro(AdaptiveBranchingSoloAuto.GARDEN_TO_B[i]).position();
        return Path.from(KalipsoFrame.toPedro(x, y, Math.toRadians(headingDeg)))
                .bezierTo(Heading.tangent(), points);
    }

    private static double cellBTurretDeg(Position robot) {
        return Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(ShooterConfig.TARGET_POINT_2, robot,
                TurretAutoAlign.bearingTurretOffsetDeg(ShooterConfig.TARGET_POINT_2, robot.toPoint())));
    }

    private static void runFor(Action action, long ms, Runnable check) throws Exception {
        long end = System.currentTimeMillis() + ms;
        while (System.currentTimeMillis() < end) {
            action.updateCheckDone();
            check.run();
            Thread.sleep(2);
        }
    }

    /** Remembers its power and reports the speed we give it. */
    private static DcMotorEx motorTurningAt(double[] rps) {
        double[] power = {0};
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) power[0] = (double) args[0];
            if (method.getName().equals("getPower")) return power[0];
            if (method.getName().equals("getVelocity")) return rps[0] * ModuleConfig.INTAKE_TICKS_PER_REV;
            return method.getReturnType() == double.class ? 0.0 : method.getReturnType() == int.class ? (Object) 0
                    : method.getReturnType() == boolean.class ? false : null;
        });
    }

    private static void assertTurretReachesCellB(String where, Position robot) {
        assertTurretReaches(where, ShooterConfig.TARGET_POINT_2, robot);
    }

    private static void assertTurretReaches(String where, Point target, Position robot) {
        double deg = Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(target, robot,
                TurretAutoAlign.bearingTurretOffsetDeg(target, robot.toPoint())));
        for (double off : new double[]{-SPARE_DEG, SPARE_DEG}) {
            assertEquals(where + " needs turret " + deg + " deg, robot heading " + Math.toDegrees(robot.getTheta()),
                    deg + off, Turret.clampTurretDeg(deg + off), 1e-6);
        }
    }

    private AdaptiveBranchingSoloAuto newAuto() throws Exception {
        AdaptiveBranchingSoloAuto auto = new AdaptiveBranchingSoloAuto() {
            /** The real shot, with a shooter and turret that are always ready. */
            @Override protected ShootAllAction newShot(HiveStateDetectionAction.Cell cell) {
                ShooterRun run = new ShooterRun(null, stillShooter(), 40, 0.2) {
                    @Override public void update() { }
                    @Override public boolean isWithinRange() { return shooterReady; }
                };
                TurretAutoAlign aim = new TurretAutoAlign(null, null, ShooterConfig.TARGET_POINT_2) {
                    @Override protected void update() { }
                    @Override public boolean isWithinRange() { return true; }
                };
                ShootAllAction shot = new ShootAllAction(null, stopper, intake, stillShooter(), run, aim, 40, 0.2);
                shot.setShootTimeMs(SHOT_FEED_MS);
                shot.setRaiseIntake(IntakeSide.FRONT, IntakeSide.BACK);
                return shot;
            }
        };
        IntakeModule sideFront = new IntakeModule(IntakeSide.FRONT, front, servo(), IntakeConfig.SIDE_FRONT);
        IntakeModule sideBack = new IntakeModule(IntakeSide.BACK, back, servo(), IntakeConfig.SIDE_BACK);
        auto.auto = new KActionSet();
        auto.intake = new Intake(sideFront, sideBack, new FlowerMech(new KServo(flowerServo, KServo.AXON_MAX_SPEED_DEG_PER_SEC, 255, 0, false), sideFront));
        auto.stopper = new Stopper(new KServo(stopperServo));
        auto.turretAutoAlign = new TurretAutoAlign(null, null, null);
        setRun(auto, new ShooterRun(null, realShooter(), ShooterConfig.TARGET_POINT_1, new Point(0, 0)));
        return auto;
    }

    /** The real Shooter with its real distance table, on fake motors that stand still. */
    private static Shooter realShooter() {
        HardwareMap map = new HardwareMap(null, null);
        map.dcMotor.put("shooter1", motorTurningAt(new double[]{0}));
        map.dcMotor.put("shooter2", motorTurningAt(new double[]{0}));
        map.servo.put("hood", FlowerMechInterlockTest.fakeServo());
        return new Shooter(new OpModeUtilities(map, new AdaptiveBranchingSoloAuto(), null));
    }

    private static class StillShooter extends Shooter {
        StillShooter() { super(null); }
        @Override public double getRPS() { return 0; }
    }

    /** Same as in ShootAllActionTest: Shooter's constructor needs a hardware map, so skip it. */
    private static Shooter stillShooter() {
        try {
            Field f = Class.forName("sun.misc.Unsafe").getDeclaredField("theUnsafe");
            f.setAccessible(true);
            return (Shooter) f.getType().getMethod("allocateInstance", Class.class).invoke(f.get(null), StillShooter.class);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    private static KServo servo() {
        return new KServo(FlowerMechInterlockTest.fakeServo(), KServo.AXON_MAX_SPEED_DEG_PER_SEC, 255, 0, false);
    }

    /** Not setIsDone: that also stops the drivetrain, and there is none here. */
    private static void markDone(Action action) throws Exception {
        Field isDone = Action.class.getDeclaredField("isDone");
        isDone.setAccessible(true);
        isDone.set(action, true);
        if (action instanceof CheckHiveStateAction) answer(action, true);
    }

    /** What a look at the Hive found: the Cell it looks at is up, or the other one is. */
    private static void answer(Action check, boolean lookCellIsUp) throws Exception {
        Field look = CheckHiveStateAction.class.getDeclaredField("lookCell"), result = Action.class.getDeclaredField("actionResult");
        look.setAccessible(true);
        result.setAccessible(true);
        boolean aIsUp = (look.get(check) == HiveStateDetectionAction.Cell.A) == lookCellIsUp;
        result.set(check, new ActionResult<>(aIsUp ? HiveStateDetectionAction.Cell.A : HiveStateDetectionAction.Cell.B));
    }

    private static List<?> children(Action set) throws Exception {
        Field actions = KActionSet.class.getDeclaredField("actions");
        actions.setAccessible(true);
        return (List<?>) actions.get(set);
    }

    private static Action child(Action set, String name) throws Exception {
        for (Object action : children(set)) {
            if (name.equals(((Action) action).getName())) return (Action) action;
        }
        throw new AssertionError("no action " + name);
    }
}
