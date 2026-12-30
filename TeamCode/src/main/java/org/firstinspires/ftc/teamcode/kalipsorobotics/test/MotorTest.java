package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KGamePad;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Shows the raw encoder ticks of every motor, and runs one motor at a time. Put the robot on blocks first.
 * Dpad up/down: pick a motor. Dpad left/right: change its power. Hold A: run it (after START).
 * The SDK returns 0 ticks when a hub read fails. This shows READ FAILED instead, so every number is from the hub.
 * Logs: KLog_Test_Motor, each time a motor's ticks change and each failed read.
 */
@TeleOp(name = "MotorTest", group = "Check")
public class MotorTest extends LinearOpMode {
    private static final String TAG = "Test_Motor";

    @Override
    public void runOpMode() {
        KLog.setDebug(true);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        KGamePad gamePad = new KGamePad(gamepad1);

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        List<String> names = new ArrayList<>(hardwareMap.getAllNames(DcMotor.class));
        List<DcMotor> motors = new ArrayList<>();
        for (String name : names) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // a dead encoder can't change the power
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // so it turns easily by hand
            motors.add(motor);
        }

        int[] lastTicks = new int[motors.size()];
        int selected = 0;
        int powerTenths = 0;
        int goodReads = 0;
        int failedReads = 0;
        while (!isStopRequested()) {
            int previous = selected;
            if (gamePad.isDpadDownFirstPressed()) selected++;
            if (gamePad.isDpadUpFirstPressed()) selected--;
            if (selected >= motors.size()) selected = 0;
            if (selected < 0) selected = motors.size() - 1;
            if (selected != previous) powerTenths = 0; // the next motor never jumps

            if (gamePad.isDpadRightFirstPressed()) powerTenths++;
            if (gamePad.isDpadLeftFirstPressed()) powerTenths--;
            powerTenths = (int) MathFunctions.clamp(powerTenths, -10, 10);
            double power = powerTenths / 10.0;
            boolean running = opModeIsActive() && gamePad.isAPressed();

            // One fresh read per hub. getCurrentPosition() below returns the ticks from this read.
            boolean readOk = true;
            for (LynxModule hub : hubs) {
                if (hub.getBulkData().isFake()) readOk = false;
            }
            if (readOk) {
                goodReads++;
            } else {
                failedReads++;
                KLog.e(TAG, "hub read failed, ticks not shown");
            }

            telemetry.addLine(running ? "RUNNING" : "STOPPED (START, then hold A)");
            for (int i = 0; i < motors.size(); i++) {
                String name = names.get(i);
                DcMotor motor = motors.get(i);
                double sentPower = i == selected && running ? power : 0;
                motor.setPower(sentPower);

                String ticksText = "READ FAILED";
                if (readOk) {
                    int ticks = motor.getCurrentPosition();
                    ticksText = ticks + " ticks";
                    if (ticks != lastTicks[i]) KLog.d(TAG, name + " ticks=" + ticks + " power=" + sentPower);
                    lastTicks[i] = ticks;
                }

                String line = String.format(Locale.US, "%-11s %13s", name, ticksText);
                if (i == selected) {
                    telemetry.addLine("> " + line + String.format(Locale.US, "  %+.1f", power));
                } else {
                    telemetry.addLine("  " + line);
                }
            }
            telemetry.addLine("hub reads: " + goodReads + " ok, " + failedReads + " failed");
            telemetry.addLine("up/down: motor   left/right: power");
            telemetry.update();
        }
    }
}
