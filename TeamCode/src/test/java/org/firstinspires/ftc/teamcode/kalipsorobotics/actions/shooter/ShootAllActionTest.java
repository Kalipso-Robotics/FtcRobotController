package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide.BACK;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide.FRONT;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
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
    private boolean turretNeverReady = false;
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
        boolean aimBefore = SOTMConfig.aimTurret;
        SOTMConfig.aimTurret = true;
        turretNeverReady = true; // the lead angle keeps changing: a moving shot must not wait for it
        try {
            runShot(true);
        } finally {
            SOTMConfig.aimTurret = aimBefore;
            SharedData.setSOTMSolution(null);
        }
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
            @Override public boolean isWithinRange() { return ready && !turretNeverReady; }
        };
        ShootAllAction shot = new ShootAllAction(null, stopper, intake, shooter, shooterRun, aim, 40, 0.2);
        shot.setShootTimeMs(SHOOT_MS);
        return shot;
    }

    private void runShot(boolean moving) throws Exception {
        if (moving) publishSotmSolution();
        ShootAllAction shot = newShot();

        intake.run(1); // the driver was still intaking
        for (int i = 0; i < 5; i++) {
            shot.updateCheckDone();
            assertEquals("intake waits", 0, front.getPower(), 0);
            assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopperServo.getPosition(), 1e-9);
        }

        ready = true;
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

    /** The shoot-on-the-move cutoff never fires into a flywheel that is still spinning up, whatever the turret does. */
    @Test
    public void sotmForceWaitsForSpinUp() {
        assertTrue(ShootAllAction.closeEnoughToForce(1.5));
        assertFalse(ShootAllAction.closeEnoughToForce(50));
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
