package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.AdaptiveBranchingSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;

/** The power of a push against something heavy. */
public class MoveStraightPIDActionTest {
    private final double[][] power = {{0}, {0}, {0}, {0}}; // fLeft, fRight, bLeft, bRight
    private DriveTrain driveTrain;

    @Before
    public void setUp() {
        HardwareMap map = new HardwareMap(null, null);
        String[] names = {"fLeft", "fRight", "bLeft", "bRight"};
        for (int i = 0; i < 4; i++) map.dcMotor.put(names[i], motor(power[i]));
        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(new OpModeUtilities(map, new AdaptiveBranchingSoloAuto(), null));
    }

    @After
    public void tearDown() {
        DriveTrain.setInstanceNull();
        SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
    }

    /** 100 mm before the end the usual push has already faded, the heavy one has not. */
    @Test
    public void aHigherKpKeepsFullPowerNearTheEnd() throws Exception {
        assertTrue(powerAt(push(456, false), 356, 0) < 0.5);
        assertEquals(1, powerAt(push(456, true), 356, 0), 0.1);
        assertEquals(-1, powerAt(push(-547, true), -447, 0), 0.1);
    }

    /** Turned 10 deg by the push: the wheels on the two sides still differ, so it turns back. */
    @Test
    public void aHigherKpStillHoldsTheHeading() throws Exception {
        powerAt(push(456, true), 100, 10);
        assertTrue("left " + power[0][0] + " right " + power[1][0], power[1][0] - power[0][0] > 0.1);
    }

    private MoveStraightPIDAction push(double mm, boolean heavy) {
        MoveStraightPIDAction push = new MoveStraightPIDAction(driveTrain, mm);
        push.setFinishOnPass(true);
        if (heavy) {
            push.setDriveKp(1.0 / 50);
            push.setMaxPower(1);
        }
        return push;
    }

    /** Average wheel power once the robot is this far from where it started. */
    private double powerAt(MoveStraightPIDAction push, double drivenMM, double headingDeg) throws Exception {
        SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
        push.update();
        SharedData.setOdometryWheelIMUPosition(new Position(drivenMM, 0, Math.toRadians(headingDeg)));
        for (int i = 0; i < 3; i++) { // the robot jumps here, so let the D term calm down
            Thread.sleep(5);
            push.update();
        }
        return (power[0][0] + power[1][0] + power[2][0] + power[3][0]) / 4;
    }

    private static DcMotorEx motor(double[] power) {
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) power[0] = (double) args[0];
            return method.getReturnType() == double.class ? 0.0 : method.getReturnType() == int.class ? (Object) 0
                    : method.getReturnType() == boolean.class ? false : null;
        });
    }
}
