package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;

/** Both flywheel motors turn one wheel, so they must always get the same power and the same brake or float. */
public class ShooterTwoMotorsTest {

    private static final class FakeMotor {
        volatile double power, ticksPerSec;
        DcMotorSimple.Direction direction;
        DcMotor.RunMode mode;
        DcMotor.ZeroPowerBehavior zeroPower;
        final DcMotorEx motor;

        FakeMotor(String name) {
            motor = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                    (proxy, method, args) -> {
                        switch (method.getName()) {
                            case "setPower": power = (double) args[0]; return null;
                            case "getPower": return power;
                            case "getVelocity": return ticksPerSec;
                            case "setDirection": direction = (DcMotorSimple.Direction) args[0]; return null;
                            case "setMode": mode = (DcMotor.RunMode) args[0]; return null;
                            case "setZeroPowerBehavior": zeroPower = (DcMotor.ZeroPowerBehavior) args[0]; return null;
                            case "getDeviceName": return name;
                            case "getCurrentPosition": return 0;
                            case "hashCode": return System.identityHashCode(proxy);
                            case "equals": return proxy == args[0];
                            default: return null;
                        }
                    });
        }
    }

    private final FakeMotor one = new FakeMotor("shooter1");
    private final FakeMotor two = new FakeMotor("shooter2");
    private final HardwareMap map = new HardwareMap(null, null);
    private OpModeUtilities utilities;
    private Shooter shooter;

    @Before
    public void setUp() {
        map.dcMotor.put("shooter1", one.motor);
        map.dcMotor.put("shooter2", two.motor);
        map.servo.put("hood", FlowerMechInterlockTest.fakeServo());
        utilities = new OpModeUtilities(map, new com.qualcomm.robotcore.eventloop.opmode.LinearOpMode() {
            @Override
            public void runOpMode() {
            }
        }, null);
        shooter = new Shooter(utilities);
    }

    @Test
    public void bothMotorsAreSetUp() {
        for (FakeMotor m : new FakeMotor[]{one, two}) {
            assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, m.mode);
            assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, m.zeroPower);
        }
        assertEquals(ShooterConfig.SHOOTER_MOTOR_DIRECTION, one.direction);
        assertEquals(ShooterConfig.SHOOTER_MOTOR_2_DIRECTION, two.direction);
    }

    @Test
    public void goToRpsGivesBothTheSamePower() {
        for (double ticksPerSec : new double[]{0, 28 * 20, 28 * 39.9, 28 * 60}) {
            one.ticksPerSec = ticksPerSec;
            two.power = -9; // must be written every time
            shooter.goToRPS(40);
            assertEquals(one.power, two.power, 0);
        }
        one.ticksPerSec = 0;
        shooter.goToRPS(40);
        assertTrue("both push", two.power > 0);
    }

    private void rps(double shooter1, double shooter2) {
        one.ticksPerSec = 28 * shooter1;
        two.ticksPerSec = 28 * shooter2;
    }

    /** Both encoders fine: always shooter1, the one everything was tuned with, also when shooter2 reads a little more. */
    @Test
    public void shooter1sEncoderIsUsedWhileBothWork() {
        rps(50, 50.71);
        assertEquals(50, shooter.getRPS(), 1e-9);
        rps(50, 49.29);
        assertEquals(50, shooter.getRPS(), 1e-9);
        rps(0, 0.71);
        assertEquals(0, shooter.getRPS(), 1e-9);
    }

    /** An unplugged encoder reads 0 or one count of noise (0.71 RPS either way). */
    @Test
    public void shooter2sEncoderTakesOverWhenShooter1sIsDead() {
        for (double dead : new double[]{0, -0.71, 0.71}) {
            rps(dead, 50);
            assertEquals(50, shooter.getRPS(), 1e-9);
        }
    }

    @Test
    public void aDeadShooter2EncoderChangesNothing() {
        for (double dead : new double[]{0, -0.71, 0.71, -50}) {
            rps(50, dead);
            assertEquals(50, shooter.getRPS(), 1e-9);
        }
    }

    @Test
    public void shooter1IsUsedAgainAfterItIsBack() {
        rps(50, 50.71);
        assertEquals(50, shooter.getRPS(), 1e-9);
        rps(0, 50.71);
        assertEquals(50.71, shooter.getRPS(), 1e-9);
        rps(50, 50.71);
        assertEquals(50, shooter.getRPS(), 1e-9);
    }

    /** The PID and the ready check must see the working encoder too, not only telemetry. */
    @Test
    public void pidAndReadyCheckSurviveADeadShooter1Encoder() {
        rps(50, 50);
        shooter.goToRPS(50);
        double healthyPower = one.power;
        assertTrue("holds below full power", healthyPower < 1);
        rps(-0.71, 50);
        shooter.goToRPS(50);
        assertEquals(healthyPower, one.power, 1e-9);
        assertEquals(healthyPower, two.power, 1e-9);
        assertTrue("ready", shooter.isAtTargetRPS(1));
    }

    @Test
    public void theDriverStationNamesTheBadEncoderOnce() throws Exception {
        RobotLog.clearGlobalWarningMsg();
        rps(50, 50);
        shooter.getRPS();
        rps(0, 50);
        shooter.getRPS();
        assertEquals("not for one bad reading", "", RobotLog.getGlobalWarningMessage().message);
        Thread.sleep(300);
        shooter.getRPS();
        shooter.getRPS();
        String warning = RobotLog.getGlobalWarningMessage().message;
        assertTrue(warning, warning.contains("shooter1"));
        assertEquals("once", warning.indexOf("ENCODER"), warning.lastIndexOf("ENCODER"));
        RobotLog.clearGlobalWarningMsg();
    }

    /** Then there is no backup any more, so the drivers must know. */
    @Test
    public void theDriverStationAlsoNamesABadShooter2Encoder() throws Exception {
        RobotLog.clearGlobalWarningMsg();
        rps(50, 0);
        shooter.getRPS();
        Thread.sleep(300);
        shooter.getRPS();
        String warning = RobotLog.getGlobalWarningMessage().message;
        assertTrue(warning, warning.contains("shooter2"));
        RobotLog.clearGlobalWarningMsg();
    }

    /** Both dead: the 1331 mm shot from anywhere, at a steady power instead of full power, ready after the spin-up time. */
    @Test
    public void bothEncodersDeadUsesTheBackupShot() throws Exception {
        RobotLog.clearGlobalWarningMsg();
        ShooterRun run = new ShooterRun(utilities, shooter, ShooterConfig.TARGET_POINT_1, new Point(400, 2100));
        run.setShooterRunMode(ShooterRunMode.SHOOT_USING_FIXED_POINT);
        rps(0, 0.71);
        run.updateCheckDone();
        assertTrue("a normal spin-up is not a dead encoder", !shooter.hasNoEncoderSignal());
        Thread.sleep(600);
        run.updateCheckDone(); // notices
        run.updateCheckDone(); // uses the backup shot
        assertTrue(shooter.hasNoEncoderSignal());
        IShooterPredictor.ShooterParams backup = shooter.getPrediction(1331);
        assertEquals(backup.shooterRPS, run.getTargetRPS(), 1e-9);
        assertEquals(backup.hoodPosition, run.getTargetHoodPosition(), 1e-9);
        double steady = org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor.shapePower(
                ShooterConfig.ks + ShooterConfig.kV * backup.shooterRPS, SharedData.getVoltage());
        assertEquals(steady, one.power, 1e-6);
        assertEquals(steady, two.power, 1e-6);
        assertTrue("not ready yet", !shooter.isAtTargetRPS(1));
        assertTrue(RobotLog.getGlobalWarningMessage().message.contains("BOTH SHOOTER ENCODERS"));
        Thread.sleep(2100);
        run.updateCheckDone();
        assertTrue("ready", shooter.isAtTargetRPS(1));

        run.setShooterRunMode(ShooterRunMode.STOP);
        assertEquals(0, one.power, 0);
        assertTrue("stopped is not ready", !shooter.isAtTargetRPS(1));

        run.setShooterRunMode(ShooterRunMode.SHOOT_USING_FIXED_POINT);
        rps(0, 50); // one is back
        run.updateCheckDone();
        run.updateCheckDone();
        assertTrue(!shooter.hasNoEncoderSignal());
        assertTrue("normal shot again", Math.abs(run.getTargetRPS() - backup.shooterRPS) > 0.1);
        RobotLog.clearGlobalWarningMsg();
    }

    @Test
    public void setPowerAndStopReachBoth() {
        shooter.setPower(0.6);
        assertEquals(0.6, one.power, 0);
        assertEquals(0.6, two.power, 0);
        shooter.stop();
        assertEquals(0, one.power, 0);
        assertEquals(0, two.power, 0);
    }

    @Test
    public void brakeAndFloatReachBoth() {
        shooter.getShooterMotor().setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, one.zeroPower);
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, two.zeroPower);
    }

    /** The action the auto runs, from spin-up to stop. */
    @Test
    public void shooterRunDrivesBothAndStopsBoth() {
        ShooterRun run = new ShooterRun(utilities, shooter, ShooterConfig.TARGET_POINT_1, new Point(400, 2100));
        run.setShooterRunMode(ShooterRunMode.SHOOT_USING_CURRENT_POINT);
        run.updateCheckDone();
        assertTrue("spinning up", one.power > 0);
        assertEquals(one.power, two.power, 0);
        run.setShooterRunMode(ShooterRunMode.STOP);
        run.updateCheckDone();
        assertEquals(0, one.power, 0);
        assertEquals(0, two.power, 0);
    }

    /** TeleOp: the SOTM thread updates the flywheel while the main loop stops and starts it. A stop must win at once and stay. */
    @Test
    public void stopFromTheMainLoopBeatsTheSotmThread() throws Exception {
        ShooterRun run = new ShooterRun(utilities, shooter, ShooterConfig.TARGET_POINT_1, new Point(400, 2100));
        Thread aim = new Thread(() -> {
            while (!Thread.currentThread().isInterrupted()) run.updateCheckDone();
        });
        aim.start();
        try {
            for (int i = 0; i < 2000; i++) {
                run.setShooterRunMode(ShooterRunMode.SHOOT_USING_CURRENT_POINT);
                run.setShooterRunMode(ShooterRunMode.STOP);
                for (int j = 0; j < 20; j++) {
                    assertEquals("stop " + i, 0, one.power, 0);
                    assertEquals("stop " + i, 0, two.power, 0);
                }
            }
        } finally {
            aim.interrupt();
            aim.join(1000);
        }
    }

    /** One motor alone would drag the other, so a missing one must stop init, as any missing device does. */
    @Test(expected = IllegalArgumentException.class)
    public void aMissingMotorStopsInit() {
        HardwareMap onlyOne = new HardwareMap(null, null);
        onlyOne.dcMotor.put("shooter1", one.motor);
        new Shooter(new OpModeUtilities(onlyOne, utilities.getOpMode(), null));
    }

    @Test
    public void kaZero_neverWorksOutTheVelocity() {
        int[] reads = {0};
        SharedData.setShotMotion(() -> {
            reads[0]++;
            return new PositionHistory.Motion(1, 0, 0, 0, 1, 0, 0, 0, 0, 0);
        });
        try {
            Point goal = new Point(1500, 0);
            shooter.setKa(0);
            assertEquals(0, shooter.getTargetAcceleration(1500, goal), 0);
            assertEquals(0, reads[0]);
            shooter.setKa(0.005);
            shooter.getTargetAcceleration(1500, goal);
            assertEquals(1, reads[0]);
        } finally {
            SharedData.setShotMotion(null);
        }
    }
}
