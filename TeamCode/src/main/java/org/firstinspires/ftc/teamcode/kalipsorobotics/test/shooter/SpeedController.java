package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.ResetOdometryToPos;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;


@Config
@TeleOp
public class SpeedController extends KOpMode {

    private static final String TAG = "SpeedController";

    private static final double SHOOTER_POWER_STEP = 0.001;
    private static final double SERVO_STEP = 0.0005;

    // B = push sequence: run intake (stopper closed) for PRE_OPEN_MS, open stopper and keep intaking
    // for SHOOT_MS, then close stopper and stop intake. Both times tunable on the right stick or FTC Dashboard.
    // Stopper and pivot positions and intake directions start from ModuleConfig on every init. Nudges made here are
    // not saved: copy the telemetry values into ModuleConfig by hand.
    public static double PRE_OPEN_MS = 300; // intake runs this long before the stopper opens
    public static double SHOOT_MS = 400;    // stopper open + intake running, then close
    private static final double TIME_STEP_MS = 2; // per loop while the right stick is held

    private enum PushState { IDLE, PRE_OPEN, SHOOTING }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        // Turret auto-align (gamepad2 A toggles). Starts off so the dpad drives the servo raw.
        // Note: Turret sets turret1's PWM range to 500-2500us, so raw positions match TurretConfig.SERVO_ZERO_POS.


        // ---- Motors (names are the hardware config names) ----
        DcMotor motor1 = hardwareMap.dcMotor.get("shooter"); // its encoder is the one used for RPS
        DcMotor motor2 = hardwareMap.dcMotor.get("shooter2");
        motor1.setDirection(ShooterConfig.SHOOTER_MOTOR_DIRECTION);
        motor2.setDirection(ShooterConfig.SHOOTER_MOTOR_2_DIRECTION);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // raw power: our kF/kP + voltage comp are the only velocity loop
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        KMotor shooterMotor = new KMotor(motor1, 0, 0, 0, 0).addFollower(motor2);
//        DcMotor intakeMotor1 = hardwareMap.dcMotor.get("intakeFront");
//        DcMotor intakeMotor2 = hardwareMap.dcMotor.get("intakeBack");
//        // + power = intake in on both sides, same as IntakeModule
//        intakeMotor1.setDirection(IntakeConfig.SIDE_FRONT.direction);
//        intakeMotor2.setDirection(IntakeConfig.SIDE_BACK.direction);

        // ---- Servos (names are the hardware config names) ----
        Servo hoodServo = hardwareMap.servo.get("hood"); // 0.929
//        Servo stopperServo = hardwareMap.servo.get("stopper");
//        Servo turret1Servo = hardwareMap.servo.get("turret1"); //0.84
//        // Control hub: 0 = intakePivot1, 1 = turret1, 2 = intakePivot2
//        Servo intakePivot1Servo = hardwareMap.servo.get("intakePivot1");
//        Servo intakePivot2Servo = hardwareMap.servo.get("intakePivot2");


        // ---- Targets ----
        double shooterPower = 0;
        double hoodPosition = 0.96;

        double intakePower = 1;
        double stopperOpenPos = ModuleConfig.STOPPER_SERVO_OPEN_POS;
        double stopperClosedPos = ModuleConfig.STOPPER_SERVO_CLOSED_POS;

        waitForStart();
        while (opModeIsActive()) {


            // Shooter (motor0): left stick Y adjusts power, X stops
            if (gamepad1.left_stick_y < 0) {
                shooterPower -= SHOOTER_POWER_STEP;
                shooterMotor.setPower(shooterPower);
            } else if (gamepad1.left_stick_y > 0) {
                shooterPower += SHOOTER_POWER_STEP;
                shooterMotor.setPower(shooterPower);
            } else if (gamepad1.x) {
                shooterPower = 0;
                shooterMotor.setPower(shooterPower);
            }

            // Hood (servo0): dpad up / down
            if (gamepad1.dpad_up) {
                hoodPosition += SERVO_STEP;
                hoodServo.setPosition(hoodPosition);
            } else if (gamepad1.dpad_down) {
                hoodPosition -= SERVO_STEP;
                hoodServo.setPosition(hoodPosition);
            }


            telemetry.addLine("--- Controls (gamepad1) ---");
            telemetry.addLine("Shooter (motor0): left stick Y (up = -, down = +), X = stop");
            telemetry.addLine("Hood (servo0): dpad up / down");

            telemetry.addLine("--- Motors ---");
            telemetry.addData("Shooter power (motor0)", "%.3f", shooterPower); // -0.47
            telemetry.addData("Shooter RPS (motor0)", "%.2f", shooterMotor.getRPS());

            telemetry.addLine("--- Servos (target / actual) ---");
            telemetry.addData("Hood (servo0)", "%.4f / %.4f", hoodPosition, hoodServo.getPosition());
            telemetry.update();
        }
        cleanupRobot();
    }
}
