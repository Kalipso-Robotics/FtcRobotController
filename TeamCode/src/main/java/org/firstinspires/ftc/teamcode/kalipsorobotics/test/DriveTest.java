package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

/**
 * Drivetrain only mecanum test.
 *
 * Left stick drives and strafes, right stick x turns.
 * Hold a button to spin one wheel. It should roll the robot forward. If not, flip its direction below.
 *   X = fLeft   Y = fRight
 *   A = bLeft   B = bRight
 */
@TeleOp(name = "DriveTest", group = "Test")
public class DriveTest extends LinearOpMode {

    // Change these to match the drivetrain. They start the same as DriveTrain.java.
    private static final Direction F_LEFT_DIRECTION = Direction.REVERSE;
    private static final Direction F_RIGHT_DIRECTION = Direction.FORWARD;
    private static final Direction B_LEFT_DIRECTION = Direction.REVERSE;
    private static final Direction B_RIGHT_DIRECTION = Direction.FORWARD;

    private static final double MAX_DRIVE_POWER = 1.0;
    private static final double SINGLE_MOTOR_POWER = 0.3;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor fLeft = setUpMotor("fLeft", F_LEFT_DIRECTION);
        DcMotor fRight = setUpMotor("fRight", F_RIGHT_DIRECTION);
        DcMotor bLeft = setUpMotor("bLeft", B_LEFT_DIRECTION);
        DcMotor bRight = setUpMotor("bRight", B_RIGHT_DIRECTION);

        telemetry.addLine("Hold to spin one wheel forward:");
        telemetry.addLine("X = fLeft   Y = fRight");
        telemetry.addLine("A = bLeft   B = bRight");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double fLeftPower;
            double fRightPower;
            double bLeftPower;
            double bRightPower;

            if (gamepad1.x || gamepad1.y || gamepad1.a || gamepad1.b) {
                fLeftPower = gamepad1.x ? SINGLE_MOTOR_POWER : 0;
                fRightPower = gamepad1.y ? SINGLE_MOTOR_POWER : 0;
                bLeftPower = gamepad1.a ? SINGLE_MOTOR_POWER : 0;
                bRightPower = gamepad1.b ? SINGLE_MOTOR_POWER : 0;
            } else {
                double forward = -gamepad1.left_stick_y; // stick up is negative
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                // Scale all four together so no wheel goes over full power
                double scale = MAX_DRIVE_POWER
                        / Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));

                fLeftPower = (forward + strafe + turn) * scale;
                fRightPower = (forward - strafe - turn) * scale;
                bLeftPower = (forward - strafe + turn) * scale;
                bRightPower = (forward + strafe - turn) * scale;
            }

            fLeft.setPower(fLeftPower);
            fRight.setPower(fRightPower);
            bLeft.setPower(bLeftPower);
            bRight.setPower(bRightPower);

            telemetry.addData("fLeft  (X)", "%.2f  %s", fLeftPower, F_LEFT_DIRECTION);
            telemetry.addData("fRight (Y)", "%.2f  %s", fRightPower, F_RIGHT_DIRECTION);
            telemetry.addData("bLeft  (A)", "%.2f  %s", bLeftPower, B_LEFT_DIRECTION);
            telemetry.addData("bRight (B)", "%.2f  %s", bRightPower, B_RIGHT_DIRECTION);
            telemetry.update();
        }
    }

    private DcMotor setUpMotor(String name, Direction direction) {
        DcMotor motor = hardwareMap.dcMotor.get(name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }
}
