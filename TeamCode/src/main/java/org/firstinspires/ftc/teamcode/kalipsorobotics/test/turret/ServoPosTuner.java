package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;

/**
 * FTC Dashboard: type turretDeg, set enableTurret to true, and both servos turn the turret there together.
 * 0 = straight ahead = the MIN end (TurretConfig.TUNER_ZERO), so only 0 to ~289 works. It moves at full speed, so keep hands clear.
 */

// 1 0.82 min 0.07 max
// 2 0.77 min 0.03 max
@Config
@TeleOp(name = "ServoPositionTuner", group = "Check")
public class ServoPosTuner extends OpMode {
    public static boolean enableTurret = false;
    public static double turretDeg = 0;

    private Servo servo1, servo2;

    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, "turret1");
        servo2 = hardwareMap.get(Servo.class, "turret2");
        servo1.setDirection(TurretConfig.SERVO_1_TUNER_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servo2.setDirection(TurretConfig.SERVO_2_TUNER_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        enableTurret = false; // Dashboard keeps the last run's value: nothing may move until it is turned on again
    }

    @Override
    public void loop() {
        // 0 = the MIN end, 1 = the MAX end. Both servos go the same part of the way, so they never fight.
        double travel = Range.clip(TurretConfig.TUNER_ZERO + turretDeg / TurretConfig.TUNER_TRAVEL_DEG, 0, 1);
        double servo1Pos = TurretConfig.SERVO_1_TUNER_MIN + travel * (TurretConfig.SERVO_1_TUNER_MAX - TurretConfig.SERVO_1_TUNER_MIN);
        double servo2Pos = TurretConfig.SERVO_2_TUNER_MIN + travel * (TurretConfig.SERVO_2_TUNER_MAX - TurretConfig.SERVO_2_TUNER_MIN);
        if (enableTurret) {
            servo1.setPosition(servo1Pos);
            servo2.setPosition(servo2Pos);
        }

        telemetry.addData("turretDeg", turretDeg);
        telemetry.addData("turret1", "%.4f", servo1Pos);
        telemetry.addData("turret2", "%.4f", servo2Pos);
        telemetry.addData("Straight ahead now? Set TUNER_ZERO to", "%.4f", travel);
        telemetry.update();
    }
}
