package org.firstinspires.ftc.teamcode.kalipsorobotics.test.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.Odometry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.OdometryFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.OctoConfig;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;


@Disabled
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "OdometryEncoderCalcTest")
public class OdometryEncoderCalcTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        OpModeUtilities opModeUtilities = new OpModeUtilities(hardwareMap, this, telemetry);

        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);

        DriveAction driveAction = new DriveAction(driveTrain);

        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);

        Odometry.setInstanceNull();
        Odometry odometry = Odometry.getInstance(opModeUtilities, driveTrain, imuModule);

        // Raw pod counts come straight from the OctoQuad (the drive-port encoders are not wired to the pods anymore).
        OctoQuad octoQuad = hardwareMap.get(OctoQuad.class, OctoConfig.HARDWARE_NAME);
        OctoConfig.apply(octoQuad);
        OctoQuad.EncoderDataBlock encoderData = new OctoQuad.EncoderDataBlock();

        OdometryFileWriter odometryFileWriter = new OdometryFileWriter("OdometryTest", opModeUtilities);


        ExecutorService executorService = Executors.newSingleThreadExecutor();
        OpModeUtilities.runOdometryExecutorService(executorService, odometry);
        Position pos1 = SharedData.getOdometryWheelIMUPosition();
        Position pos2 = SharedData.getOdometryWheelIMUPosition();
        double power = 0;
        boolean calibrationComplete = false;
        String action;

        Turret.setInstanceNull();
        Turret turret = Turret.getInstance(opModeUtilities);

        AprilTagDetectionAction aprilTagDetectionAction = new AprilTagDetectionAction(opModeUtilities, turret, AllianceColor.RED);

        waitForStart();
        try {
            while (opModeIsActive()) {

//            while (SharedData.getOdometryPositionMap().get(OdometrySensorCombinations.WHEEL_IMU).getCurrentVelocity().getX() <  (50.0/1000.0) && !calibrationComplete) {
//                driveTrain.setPower(power);
//                power += 0.001;
//            }
//            calibrationComplete = true;
//            KLog.d("minimumPower", "minimum power " + power);
//            driveTrain.setPower(power);
                aprilTagDetectionAction.updateCheckDone();
                AprilTagDetectionAction finalAprilTagDetectionAction = aprilTagDetectionAction;
                KLog.d("OdoEncoderCalcTest", () -> "Successfully switched color to blue " + finalAprilTagDetectionAction);
                if (gamepad1.a) {
                    action = "Slamming";
                } else {
                    action = "normal";
                }

                if (gamepad1.x) {
                    aprilTagDetectionAction = new AprilTagDetectionAction(opModeUtilities, turret, AllianceColor.BLUE);
                    AprilTagDetectionAction finalAprilTagDetectionAction1 = aprilTagDetectionAction;
                    KLog.d("OdoEncoderCalcTest", () -> "Successfully switched color to blue " + finalAprilTagDetectionAction1);
                }
                if (gamepad1.b) {
                    aprilTagDetectionAction = new AprilTagDetectionAction(opModeUtilities, turret, AllianceColor.RED);
                    AprilTagDetectionAction finalAprilTagDetectionAction2 = aprilTagDetectionAction;
                    KLog.d("OdoEncoderCalcTest", () -> "Successfully switched color to red " + finalAprilTagDetectionAction2);
                }

                odometryFileWriter.writeOdometryPositionHistory(SharedData.getOdometryPositionMap(), action);
                driveAction.move(gamepad1);


                if (driveTrain.getfLeftPower() == 0) {
                    KLog.d("Odometry_Position_While_Stopped", () -> SharedData.getOdometryWheelIMUPosition() + ", power: fleft " + driveTrain.getfLeftPower() + ", fright " + driveTrain.getfRightPower() + ", bleft " + driveTrain.getbLeftPower() + ", bright " + driveTrain.getbRightPower());
                    pos1 = SharedData.getOdometryWheelIMUPosition();
                } else {
                    KLog.d("Odometry_Position_While_Moving", () -> SharedData.getOdometryWheelIMUPosition() + ", power: fleft " + driveTrain.getfLeftPower() + ", fright " + driveTrain.getfRightPower() + ", bleft " + driveTrain.getbLeftPower() + ", bright " + driveTrain.getbRightPower());
                    pos2 = SharedData.getOdometryWheelIMUPosition();
                }
                Position finalPos = pos1;
                Position finalPos1 = pos2;
                KLog.d("Calibration_Data", () -> "nurture distance " + finalPos.distanceTo(finalPos1) + " nurture angle " + Math.abs(finalPos.getTheta() - finalPos1.getTheta()));
                octoQuad.readAllEncoderData(encoderData);
                if (encoderData.isDataValid()) {
                    final int rawX = encoderData.positions[OctoConfig.CH_X];
                    final int rawX2 = encoderData.positions[OctoConfig.CH_X2];
                    final int rawY = encoderData.positions[OctoConfig.CH_Y];
                    final int velX = encoderData.velocities[OctoConfig.CH_X];
                    final int velX2 = encoderData.velocities[OctoConfig.CH_X2];
                    final int velY = encoderData.velocities[OctoConfig.CH_Y];
                    KLog.d("OctoRawEncoders", () -> "rawX " + rawX + " rawX2 " + rawX2 + " rawY " + rawY
                            + " velX " + velX + " velX2 " + velX2 + " velY " + velY);
                    KLog.d("OctoEncodersMM", () -> "x mm " + rawX / OctoConfig.COUNTS_PER_MM_X
                            + " x2 mm " + rawX2 / OctoConfig.COUNTS_PER_MM_X2
                            + " y mm " + rawY / OctoConfig.COUNTS_PER_MM_Y);
                    telemetry.addData("raw X (ch" + OctoConfig.CH_X + ")", rawX);
                    telemetry.addData("raw X2 (ch" + OctoConfig.CH_X2 + ")", rawX2);
                    telemetry.addData("raw Y (ch" + OctoConfig.CH_Y + ")", rawY);
                    telemetry.addData("vel X / X2 / Y", velX + " / " + velX2 + " / " + velY);
                } else {
                    telemetry.addLine("OctoQuad encoder data INVALID");
                    KLog.d("OctoRawEncoders", () -> "encoder data invalid");
                }
                telemetry.update();
                //KLog.d("Velocity", Objects.requireNonNull(SharedData.getOdometryPositionMap().get(OdometrySensorCombinations.WHEEL_IMU)).getCurrentVelocity().toString());
            }
        } finally {
            odometryFileWriter.close();
            OpModeUtilities.shutdownExecutorService(executorService);
        }

    }
}