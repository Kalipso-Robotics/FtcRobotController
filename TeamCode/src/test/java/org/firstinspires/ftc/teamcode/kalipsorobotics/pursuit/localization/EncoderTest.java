package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.junit.Test;

import java.lang.reflect.Proxy;

public class EncoderTest {
    private int rawTicks = 1000;
    private Direction direction = Direction.FORWARD;

    /** Flips its ticks when it is reversed, as the SDK's motor does. */
    private final HardwareMap hardwareMap = new HardwareMap(null, null) {
        @Override
        public <T> T get(Class<? extends T> type, String name) {
            return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{DcMotor.class},
                    (proxy, method, args) -> {
                        if (method.getName().equals("getDirection")) return direction;
                        return direction == Direction.REVERSE ? -rawTicks : rawTicks;
                    }));
        }
    };

    @Test
    public void reversingTheMotorDoesNotReverseTheDeadWheel() {
        Encoder encoder = Encoder.of(hardwareMap, "leftFront", 250);
        assertEquals(4, encoder.inches(), 0);
        direction = Direction.REVERSE;
        assertEquals(4, encoder.inches(), 0);
        rawTicks = -500;
        assertEquals(-2, encoder.inches(), 0);
    }

    @Test
    public void aNegativeScaleFlipsAWheelThatCountsBackward() {
        assertEquals(-4, Encoder.of(hardwareMap, "leftFront", -250).inches(), 0);
    }
}
