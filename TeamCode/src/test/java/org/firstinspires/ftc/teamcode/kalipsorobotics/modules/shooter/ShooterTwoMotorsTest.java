package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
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

    /** The speed comes from shooter1 only, so shooter2 works without an encoder cable. */
    @Test
    public void shooter2sEncoderIsNotUsed() {
        one.ticksPerSec = 28 * 40;
        two.ticksPerSec = -28 * 5;
        assertEquals(40, shooter.getRPS(), 1e-9);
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
}
