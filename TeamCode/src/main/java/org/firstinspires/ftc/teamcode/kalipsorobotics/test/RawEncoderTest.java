package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.Map;
import java.util.TreeMap;

/**
 * Shows the raw encoder ticks of every motor in the robot configuration, one per line: "shooter1 : -500 ticks".
 * Works right after INIT. No motor ever gets power: turn them by hand.
 * Logs: KLog_Test_RawEncoder, each time a motor's ticks change.
 */
@TeleOp(name = "RawEncoderTest", group = "Check")
public class RawEncoderTest extends LinearOpMode {
    private static final String TAG = "Test_RawEncoder";

    @Override
    public void runOpMode() {
        KLog.setDebug(true);
        Map<String, DcMotor> motors = new TreeMap<>(); // sorted by name
        for (DcMotor motor : hardwareMap.getAll(DcMotor.class)) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // so it turns easily by hand
            motors.put(hardwareMap.getNamesOf(motor).iterator().next(), motor);
        }

        Map<String, Integer> lastTicks = new TreeMap<>();
        while (!isStopRequested()) {
            motors.forEach((name, motor) -> {
                int ticks = motor.getCurrentPosition();
                telemetry.addData(name, ticks + " ticks");
                Integer last = lastTicks.put(name, ticks);
                if (last == null || last != ticks) KLog.d(TAG, () -> name + " ticks=" + ticks);
            });
            telemetry.update();
        }
    }
}
