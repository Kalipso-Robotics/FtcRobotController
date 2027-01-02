package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide.BACK;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide.FRONT;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.Test;

import java.lang.reflect.Field;

public class ShootAllActionTest {
    private static final double SHOOT_MS = 150;

    private final Servo stopperServo = FlowerMechInterlockTest.fakeServo();
    private final DcMotor front = FlowerMechInterlockTest.fakeMotor(), back = FlowerMechInterlockTest.fakeMotor();
    private boolean ready = false; // shooter and turret
    private Intake intake;
    private TurretAutoAlign aim;

    /** The stopper opens with the intake off, the intake starts once it is open, and both end after the shoot time. */
    @Test
    public void intakeStartsOnceTheStopperIsOpen() throws Exception {
        runShot(false);
    }

    /** Same order while driving, and the turret keeps following the SOTM aim through the feed. */
    @Test
    public void movingShotKeepsAimingThroughTheFeed() throws Exception {
        double kBefore = SOTMConfig.K;
        SOTMConfig.K = 1;
        try {
            runShot(true);
        } finally {
            SOTMConfig.K = kBefore;
            SharedData.setSOTMSolution(null);
        }
    }

    /** LB while SOTM has no fresh solution: fires without waiting (nothing is ready here), and the turret keeps aiming. */
    @Test
    public void movingShotFiresWithoutASolution() throws Exception {
        SharedData.setSOTMSolution(null);
        ShootAllAction shot = newShot();
        shot.setMovingShot();
        ready = false;
        long start = System.currentTimeMillis();
        while (front.getPower() == 0 && System.currentTimeMillis() < start + 3000) {
            shot.updateCheckDone();
            Thread.sleep(2);
        }
        assertTrue("fired without the ready wait", System.currentTimeMillis() - start < 600);
        assertEquals(TurretRunMode.RUN_USING_ODOMETRY, aim.getTurretRunMode());
        shot.setIsDone(true);
    }

    private static void publishSotmSolution() {
        SharedData.setSOTMSolution(new SOTM.Solution(0, 0, 0, 1500, 600, System.nanoTime()));
    }

    /** Stop pressed mid-feed: the intake stops and the stopper goes back closed. */
    @Test
    public void cancelledShotClosesTheStopper() throws Exception {
        ShootAllAction shot = newShot();
        ready = true;
        long deadline = System.currentTimeMillis() + 3000;
        while (front.getPower() == 0 && System.currentTimeMillis() < deadline) {
            shot.updateCheckDone();
            Thread.sleep(2);
        }
        assertEquals("feeding", ModuleConfig.STOPPER_SERVO_OPEN_POS, stopperServo.getPosition(), 1e-9);
        shot.setIsDone(true);
        assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopperServo.getPosition(), 1e-9);
        assertEquals(0, front.getPower(), 0);
    }

    /** Auto fire while SOTM is on: it still waits for shooter and turret, and the turret is still whenever the stopper is not shut. */
    @Test
    public void lockedShotNeverMovesTheTurretWhileTheStopperIsOpen() throws Exception {
        double kBefore = SOTMConfig.K;
        SOTMConfig.K = 1;
        try {
            ShootAllAction shot = newShot();
            shot.setLockTurret();
            boolean opened = false;
            long start = System.currentTimeMillis();
            while (!shot.getIsDone() && System.currentTimeMillis() < start + 3000) {
                publishSotmSolution();
                ready = System.currentTimeMillis() > start + 100;
                boolean wasReady = ready;
                shot.updateCheckDone();
                boolean shut = stopperServo.getPosition() == ModuleConfig.STOPPER_SERVO_CLOSED_POS;
                if (!wasReady) assertTrue("waits until ready", shut);
                if (!shut) assertEquals(TurretRunMode.STOP, aim.getTurretRunMode());
                opened |= !shut;
                Thread.sleep(2);
            }
            assertTrue("shot ended", shot.getIsDone());
            assertTrue("fired", opened);
            assertEquals("aims again afterwards", TurretRunMode.RUN_USING_ODOMETRY, aim.getTurretRunMode());
        } finally {
            SOTMConfig.K = kBefore;
            SharedData.setSOTMSolution(null);
        }
    }

    /** Cut off mid-feed: stopper and intake as in a normal cancel, but the turret must not swing back to the target yet. */
    @Test
    public void abortedShotLeavesTheTurretStopped() throws Exception {
        ShootAllAction shot = newShot();
        shot.setLockTurret();
        ready = true;
        long deadline = System.currentTimeMillis() + 3000;
        while (front.getPower() == 0 && System.currentTimeMillis() < deadline) {
            shot.updateCheckDone();
            Thread.sleep(2);
        }
        assertEquals("feeding", ModuleConfig.STOPPER_SERVO_OPEN_POS, stopperServo.getPosition(), 1e-9);
        shot.abortWithTurretStopped();
        shot.updateCheckDone();
        assertEquals(TurretRunMode.STOP, aim.getTurretRunMode());
        assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopperServo.getPosition(), 1e-9);
        assertEquals(0, front.getPower(), 0);
    }

    /** Every shot gets its own number, and its log line can be made at any moment, also with no camera, balls or SOTM solution. */
    @Test
    public void everyShotCanBeLogged() throws Exception {
        SharedData.setSOTMSolution(null);
        ready = true;
        int[] numbers = new int[2];
        for (int i = 0; i < 2; i++) {
            ShootAllAction shot = newShot();
            shot.setName("shot" + i);
            shot.setTargetPoint(ShooterConfig.TARGET_POINT_2);
            shot.updateCheckDone();
            String line = shot.shotLine("fire");
            for (String part : new String[]{"event=fire shot=shot" + i + " ", " cell=B ", " targetRps=40.00 ", " turretTargetDeg=", " cameraOffX=", " balls=", " hoodServo="}) {
                assertTrue(part + " in " + line, line.contains(part));
            }
            String detail = shot.detailLine("fire");
            for (String part : new String[]{"event=fire shot=shot" + i + " ", " cell=B ", " odoMissMm=", " camMissMm=", " camAgeMs="}) {
                assertTrue(part + " in " + detail, detail.contains(part));
            }
            numbers[i] = Integer.parseInt(line.replaceAll(".* shotNum=(\\d+) .*", "$1"));
            shot.setIsDone(true);
        }
        assertEquals(numbers[0] + 1, numbers[1]);
    }

    /** At Cell B, aimed right from where odometry says: if the robot really is 60 mm lower in x, the shot goes about 58 mm to the left or right. */
    @Test
    public void detailShowsTheMissWhenOdometryIsWrong() {
        Point b = ShooterConfig.TARGET_POINT_2;
        Position odo = new Position(1202.3, 430, Math.toRadians(-90)), real = new Position(1142.3, 430, Math.toRadians(-90));
        double points = Math.toDegrees(Math.atan2(b.getY() - 430, b.getX() - 1202.3));
        String right = ShootAllAction.aimFrom("odo", odo, b, points), wrong = ShootAllAction.aimFrom("cam", real, b, points);
        assertTrue(right, right.matches(".* odoMissMm=-?0$"));
        int miss = Integer.parseInt(wrong.replaceAll(".* camMissMm=(-?\\d+)$", "$1"));
        assertEquals(wrong, 58, miss, 2); // + = right of the goal, toward low x
    }

    /** The shot log's times count from the start of the shot, and stay NaN for what never got in tolerance. */
    @Test
    public void toleranceTimesCountFromTheStartOfTheShot() throws Exception {
        ShootAllAction shot = newShot();
        shot.updateCheckDone();
        assertEquals(" shooterInTolMs=NaN shooterReadyMs=NaN turretReadyMs=NaN bothReadyMs=NaN", shot.toleranceTimes());
        Thread.sleep(100);
        ready = true;
        shot.updateCheckDone();
        String times = shot.toleranceTimes();
        for (String name : new String[]{"shooterInTolMs", "shooterReadyMs", "turretReadyMs", "bothReadyMs"}) {
            int ms = Integer.parseInt(times.replaceAll(".* " + name + "=(\\d+).*", "$1"));
            assertTrue(times, ms >= 95 && ms < 1000);
        }
        Thread.sleep(20);
        shot.updateCheckDone();
        assertEquals("the first time counts", times, shot.toleranceTimes());
        shot.setIsDone(true);
    }

    private ShootAllAction newShot() throws Exception {
        IntakeModule sideFront = new IntakeModule(FRONT, front, instantServo(FlowerMechInterlockTest.fakeServo()), IntakeConfig.SIDE_FRONT);
        IntakeModule sideBack = new IntakeModule(BACK, back, instantServo(FlowerMechInterlockTest.fakeServo()), IntakeConfig.SIDE_BACK);
        intake = new Intake(sideFront, sideBack, new FlowerMech(instantServo(FlowerMechInterlockTest.fakeServo()), sideFront));
        // The real servo speed: KServo estimates ~160 ms, the intake must not wait for that
        Stopper stopper = new Stopper(new KServo(stopperServo));
        Shooter shooter = shooterWithoutHardware();
        ShooterRun shooterRun = new ShooterRun(null, shooter, 40, 0.2) {
            @Override public void update() { }
            @Override public boolean isWithinRange() { return ready; }
        };
        aim = new TurretAutoAlign(null, null, ShooterConfig.TARGET_POINT_1) {
            @Override protected void update() { }
            @Override public boolean isWithinRange() { return ready; }
            @Override public boolean isAimedAtTarget() { return ready; }
        };
        ShootAllAction shot = new ShootAllAction(null, stopper, intake, shooter, shooterRun, aim, 40, 0.2);
        shot.setShootTimeMs(SHOOT_MS);
        return shot;
    }

    private void runShot(boolean moving) throws Exception {
        if (moving) publishSotmSolution();
        ShootAllAction shot = newShot();

        intake.run(1); // the driver was still intaking
        for (int i = 0; i < 5 && !moving; i++) {
            shot.updateCheckDone();
            assertEquals("intake waits", 0, front.getPower(), 0);
            assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopperServo.getPosition(), 1e-9);
        }

        ready = !moving; // a moving shot fires with shooter and turret both out of range
        boolean turretWasHeld = false;
        long openingMs = 0, openedMs = 0, fedMs = 0, deadline = System.currentTimeMillis() + 3000;
        while (System.currentTimeMillis() < deadline) {
            if (moving) publishSotmSolution();
            if (shot.updateCheckDone()) break;
            long now = System.currentTimeMillis();
            boolean open = stopperServo.getPosition() == ModuleConfig.STOPPER_SERVO_OPEN_POS;
            boolean feeding = front.getPower() > 0 && back.getPower() > 0;
            boolean opening = stopperServo.getPosition() != ModuleConfig.STOPPER_SERVO_CLOSED_POS;
            if (opening && openingMs == 0) openingMs = now;
            if (open && openedMs == 0) openedMs = now;
            if (feeding && fedMs == 0) fedMs = now;
            boolean held = aim.getTurretRunMode() == TurretRunMode.STOP;
            assertFalse("turret held before the stopper opened", held && openingMs == 0);
            turretWasHeld |= held;
            if (feeding) {
                assertEquals("full power", 1, front.getPower(), 0);
                assertEquals("full power", 1, back.getPower(), 0);
            }
            Thread.sleep(2);
        }
        long endMs = System.currentTimeMillis();
        assertTrue("shot ended", shot.getIsDone());
        assertEquals("turret holds only for a standing feed", !moving, turretWasHeld);
        assertTrue("fed " + fedMs + " opening " + openingMs, openingMs > 0
                && fedMs - openingMs >= IntakeConfig.STOPPER_OPEN_MS - 20 && fedMs - openingMs < IntakeConfig.STOPPER_OPEN_MS + 40);
        assertTrue("open for " + (endMs - openedMs), endMs - openedMs >= SHOOT_MS - 20 && endMs - openedMs < SHOOT_MS + 500);
        assertEquals(0, front.getPower(), 0);
        assertEquals(0, back.getPower(), 0);
        assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopperServo.getPosition(), 1e-9);
    }

    private static KServo instantServo(Servo servo) {
        return new KServo(servo, 1e6, 255, 0, false);
    }

    private static class StillShooter extends Shooter {
        StillShooter() { super(null); }
        @Override public double getRPS() { return 0; }
    }

    /** Shooter's constructor needs a hardware map, so skip it: the shot only reads getRPS here. */
    private static Shooter shooterWithoutHardware() throws Exception {
        Class<?> unsafe = Class.forName("sun.misc.Unsafe");
        Field f = unsafe.getDeclaredField("theUnsafe");
        f.setAccessible(true);
        return (Shooter) unsafe.getMethod("allocateInstance", Class.class).invoke(f.get(null), StillShooter.class);
    }
}
