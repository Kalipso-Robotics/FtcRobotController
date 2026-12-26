package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class MecanumTest {
    private final FakeHardwareMap hardwareMap = new FakeHardwareMap();
    private final MecanumConfig config = new MecanumConfig()
            .frontLeft("fl", Direction.REVERSE)
            .frontRight("fr", Direction.FORWARD)
            .backLeft("bl", Direction.REVERSE)
            .backRight("br", Direction.FORWARD)
            .size(9, 10);

    @Test
    public void eachPowerGoesToTheMotorWithThatNameAndDirection() {
        List<List<String>> calls = new ArrayList<>();
        for (String name : new String[]{"fl", "fr", "bl", "br"}) calls.add(hardwareMap.addMotor(name));

        new Mecanum(hardwareMap, config).setPowers(new double[]{0.1, 0.2, 0.3, 0.4});

        String[] directions = {"REVERSE", "FORWARD", "REVERSE", "FORWARD"};
        for (int i = 0; i < 4; i++) {
            assertEquals(Arrays.asList(
                    "setDirection " + directions[i],
                    "setZeroPowerBehavior FLOAT",
                    "setMode RUN_WITHOUT_ENCODER",
                    "setPower " + (i + 1) / 10.0), calls.get(i));
        }
    }

    @Test
    public void theMotorsFloatInAutoAndBrakeInTeleOpByDefault() {
        assertStops(ZeroPowerBehavior.FLOAT, ZeroPowerBehavior.BRAKE);
    }

    @Test
    public void aTeamCanChooseHowTheMotorsStop() {
        config.stopInAuto(ZeroPowerBehavior.BRAKE).stopInTeleOp(ZeroPowerBehavior.FLOAT);
        assertStops(ZeroPowerBehavior.BRAKE, ZeroPowerBehavior.FLOAT);
    }

    /** The auto way until the sticks first drive, and the TeleOp way from then on. */
    private void assertStops(ZeroPowerBehavior inAuto, ZeroPowerBehavior inTeleOp) {
        List<List<String>> calls = new ArrayList<>();
        for (String name : new String[]{"fl", "fr", "bl", "br"}) calls.add(hardwareMap.addMotor(name));
        SimRobot localizer = new SimRobot();
        Follower follower = new Follower(localizer, new Mecanum(hardwareMap, config), SimRobot.config());

        follower.follow(Path.from(localizer.pose()));
        follower.stop();
        for (List<String> motor : calls) assertEquals("setZeroPowerBehavior " + inAuto, lastStopSetting(motor));

        follower.drive(0, 0, 0);
        for (List<String> motor : calls) assertEquals("setZeroPowerBehavior " + inTeleOp, lastStopSetting(motor));

        follower.follow(Path.from(localizer.pose()));
        follower.stop();
        for (List<String> motor : calls) assertEquals("setZeroPowerBehavior " + inTeleOp, lastStopSetting(motor));
    }

    private static String lastStopSetting(List<String> calls) {
        String last = null;
        for (String call : calls) if (call.startsWith("setZeroPowerBehavior")) last = call;
        return last;
    }

    @Test
    public void theErrorNamesEveryMissingMotorAndTheOnesThatExist() {
        hardwareMap.addMotor("fl");
        hardwareMap.addMotor("br");
        hardwareMap.addMotor("rightFront");
        try {
            new Mecanum(hardwareMap, config);
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("no motor named [fr, bl]"));
            assertTrue(e.getMessage(), e.getMessage().contains("Its motors are [br, fl, rightFront]"));
            return;
        }
        fail("a missing motor was accepted");
    }

    @Test
    public void theSizeIsRequired() {
        try {
            new Mecanum(hardwareMap, new MecanumConfig());
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("MecanumConfig.size()"));
            return;
        }
        fail("a drivetrain without a size was accepted");
    }

    @Test
    public void theBatteryIsNotReadEveryLoop() {
        for (String name : new String[]{"fl", "fr", "bl", "br"}) hardwareMap.addMotor(name);
        List<String> unplugged = hardwareMap.addBattery("first", 0);
        List<String> battery = hardwareMap.addBattery("second", 13.1);
        Mecanum drive = new Mecanum(hardwareMap, config);
        for (int i = 0; i < 20; i++) assertEquals(13.1, drive.batteryVolts(), 0);
        assertEquals(Collections.singletonList("getVoltage"), battery);
        assertEquals(1, unplugged.size());
    }

    /** The SDK's tryGet() needs Android, so this one looks devices up itself. */
    private static final class FakeHardwareMap extends HardwareMap {
        FakeHardwareMap() {
            super(null, null);
        }

        List<String> addMotor(String name) {
            List<String> calls = new ArrayList<>();
            dcMotor.put(name, record(DcMotor.class, calls, null));
            return calls;
        }

        List<String> addBattery(String name, double volts) {
            List<String> calls = new ArrayList<>();
            voltageSensor.put(name, record(VoltageSensor.class, calls, volts));
            return calls;
        }

        private static <T extends HardwareDevice> T record(Class<T> type, List<String> calls, Object result) {
            return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (proxy, method, args) -> {
                switch (method.getName()) {
                    case "hashCode":
                        return System.identityHashCode(proxy);
                    case "equals":
                        return proxy == args[0];
                    default:
                        calls.add(args == null ? method.getName() : method.getName() + " " + args[0]);
                        return result;
                }
            }));
        }

        @Override
        public <T> T tryGet(Class<? extends T> type, String name) {
            for (DeviceMapping<? extends HardwareDevice> devices : allDeviceMappings) {
                if (devices.contains(name) && type.isInstance(devices.get(name))) return type.cast(devices.get(name));
            }
            return null;
        }
    }
}
