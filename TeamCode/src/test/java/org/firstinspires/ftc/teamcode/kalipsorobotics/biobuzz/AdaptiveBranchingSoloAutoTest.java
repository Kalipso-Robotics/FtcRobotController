package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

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

    /** The arm goes down 1 s after the Garden, once its own intake side is down. */
    @Test
    public void armGoesDownOneSecondAfterTheGarden() throws Exception {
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
        assertEquals(1000, armMovedAt, 100);
        assertEquals(FlowerMech.DOWN_POS, flowerServo.getPosition(), 1e-9);
    }

    /** From the shot at B the robot only drives forward, and that takes it to the same place in the Flower as before. */
    @Test
    public void goesStraightIntoFlower1() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addFlower1AndShot("shot3_B", AdaptiveBranchingSoloAuto.GARDEN_TO_B_PUSH_IN_MM, null);
        for (Object action : children(child(auto.auto, "flower1"))) assertFalse(action instanceof FollowPathAction);

        Position shot = AdaptiveBranchingSoloAuto.B_SHOOT_FACING_FLOWER_1_POS, before = AdaptiveBranchingSoloAuto.FLOWER_1_POS;
        double push = AdaptiveBranchingSoloAuto.B_SHOOT_TO_FLOWER_1_MM + AdaptiveBranchingSoloAuto.FLOWER_PUSH_IN_MM;
        double cos = Math.cos(shot.getTheta()), sin = Math.sin(shot.getTheta());
        assertEquals("100 mm lower than the 651 it was", 551.3, shot.getY(), 0.5);
        Position gardenEnd = KalipsoFrame.toKalipso(gardenCurve(265, 3388, 0).end());
        assertEquals("straight at the Flower", -90, Math.toDegrees(gardenEnd.getTheta()), 0.5);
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
     * on for the same 1000 ms feed as every other shot. The intake never stops, also when the shooter is not ready yet.
     */
    @Test
    public void flower1ShootsWhileTheBallsComeIn() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        Action before = auto.add(new WaitAction(0), "shot2_B");
        Action shot = auto.addFlower1AndShot("shot3_B", AdaptiveBranchingSoloAuto.GARDEN_TO_B_PUSH_IN_MM, before);
        Action pushIn = child(child(auto.auto, "flower1"), "pushIn");
        pushIn.setDependentActions(new WaitAction(0)); // never runs: no drivetrain here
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
            wasOn |= front.getPower() > 0;
            if (wasOn && closedAt == 0 && front.getPower() == 0) offMs += now - last;
            last = now;
            Thread.sleep(2);
        }
        assertTrue("shot done", shot.getIsDone());
        assertTrue("stopper open " + (openAt - start) + " ms after the start", openAt - start < 1400);
        // 100 ms for the stopper to open, then the feed
        assertEquals("stopper open this long", 100 + 1000, closedAt - openAt, 100);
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
                assertEquals("down, or already shaking", FlowerMech.DOWN_POS, flowerServo.getPosition(), 0.011);
                assertEquals("then only the drive is left to wait for", driveGivesUp, pushIn.dependentActionsDone());
                assertEquals("intake on", IntakeConfig.intakePower, front.getPower(), 0);
            } finally {
                SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
            }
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
        assertEquals(Arrays.asList("shot1_A[]", "shot2_A" + both, "shot2_B" + back, "shot3_A" + both, "shot3_B" + back, "shot3_B" + back,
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
    public void allianceBallsLeavesRightAfterThePush() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        Action push = auto.addAllianceBallsPickup(auto.add(new WaitAction(0), "shot4_A"), new FollowPathAction(null));
        assertEquals("nothing to wait for after the push", "pushAllianceRobot", push.getName());
        assertTrue(AdaptiveBranchingSoloAuto.ALLIANCE_PUSH_TIMEOUT_MS <= 800);
        Action never = new WaitAction(0);
        child(auto.auto, "goToAllianceBalls").setDependentActions(never);
        frontRps[0] = 0; // the stuck nectar
        backRps[0] = 20;
        runFor(auto.auto, 900, () -> {
            assertEquals(1, front.getPower(), 0);
            assertEquals(1, back.getPower(), 0);
        });

        frontRps[0] = 20;
        markDone(child(auto.auto, "goToAllianceBalls"));
        markDone(push);
        runFor(auto.auto, 900, () -> assertEquals("on while leaving", 1, back.getPower(), 0));
        runFor(auto.auto, 300, () -> { });
        assertEquals("off before shot 5", 0, front.getPower(), 0);
        assertEquals("off before shot 5", 0, back.getPower(), 0);
    }

    /** The curve to the alliance balls: one drive without a stop, ends where it was drawn, faces the park zone before the push, and stays off Flower 2. */
    @Test
    public void curveToAllianceBalls() {
        for (double headingDeg : new double[]{180, -180, 175, -175}) {
            Path path = AdaptiveBranchingSoloAuto.curveToBalls(KalipsoFrame.toPedro(787, 3300, Math.toRadians(headingDeg)));
            assertEquals(2, path.segments().size());
            assertFalse("no stop between the two curves", path.segments().get(1).fromRest);
            for (Pose2d pose : path.segments().get(1).poses) assertEquals(-1, Math.sin(KalipsoFrame.toKalipso(pose).getTheta()), 1e-9);
            for (Pose2d pose : path.segments().get(0).poses) assertTrue("turns the short way", Math.cos(KalipsoFrame.toKalipso(pose).getTheta()) < 0.01);
            double half = FieldConfig.FLOWER_SIZE_MM / 2, flowerY = FieldConfig.FLOWER_2_POINT.getY();
            double[] flower2 = {0, flowerY - half, 2 * half, flowerY + half};
            for (Path.Segment segment : path.segments()) {
                for (Pose2d pose : segment.poses) {
                    Position robot = KalipsoFrame.toKalipso(pose);
                    assertFalse("30 mm from Flower 2 at " + robot, RobotFootprint.overlaps(robot.toPoint(), robot.getTheta(), flower2, 30));
                }
            }
            Position end = KalipsoFrame.toKalipso(path.end());
            assertEquals(246.8, end.getX(), 1e-6);
            assertEquals(1748.4, end.getY(), 1e-6);
        }
    }

    /** The whole chart: on the route where every shot goes in, each step waits for the right one, and nothing is left waiting forever. */
    @Test
    public void hitRouteRunsInOrder() throws Exception {
        AdaptiveBranchingSoloAuto auto = newAuto();
        auto.addShot1(auto.add(new WaitAction(0), "startDelay"));
        List<String> order = new ArrayList<>();
        for (int i = 0; i < 200 && auto.lastShots.stream().noneMatch(Action::getIsDone); i++) {
            auto.auto.updateCheckDone(); // the drives are replaced below, before they can start
            for (Object o : children(auto.auto)) {
                Action action = (Action) o;
                boolean ready = !action.getIsDone() && !action.getIsDisabled() && action.dependentActionsDone();
                if (!ready || action instanceof DecideBranchAction) continue;
                markDone(action);
                if (action.getName().matches("shot.*|flower[12]|goTo.*|push.*")) order.add(action.getName());
            }
        }
        assertEquals(Arrays.asList("shot1_A", "goToGarden", "goToShot2_B", "shot2_B", "flower1", "shot3_B", "flower2", "goToShot4_A",
                "shot4_A", "goToAllianceBalls", "pushAllianceRobot", "goToShot5_A", "shot5_A"), order);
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
        double deg = cellBTurretDeg(robot);
        for (double off : new double[]{-SPARE_DEG, SPARE_DEG}) {
            assertEquals(where + " needs turret " + deg + " deg, robot heading " + Math.toDegrees(robot.getTheta()),
                    deg + off, Turret.clampTurretDeg(deg + off), 1e-6);
        }
    }

    private AdaptiveBranchingSoloAuto newAuto() {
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
                return new ShootAllAction(null, stopper, intake, stillShooter(), run, aim, 40, 0.2);
            }
        };
        IntakeModule sideFront = new IntakeModule(IntakeSide.FRONT, front, servo(), IntakeConfig.SIDE_FRONT);
        IntakeModule sideBack = new IntakeModule(IntakeSide.BACK, back, servo(), IntakeConfig.SIDE_BACK);
        auto.auto = new KActionSet();
        auto.intake = new Intake(sideFront, sideBack, new FlowerMech(new KServo(flowerServo, KServo.AXON_MAX_SPEED_DEG_PER_SEC, 255, 0, false), sideFront));
        auto.stopper = new Stopper(new KServo(stopperServo));
        return auto;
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
