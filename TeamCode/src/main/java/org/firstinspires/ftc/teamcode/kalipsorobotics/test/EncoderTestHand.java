package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

@TeleOp(name = "EncoderTestHand", group = "Check")
public class EncoderTestHand extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor fLeft = hardwareMap.get(DcMotor.class, "fLeft");
        DcMotor fRight = hardwareMap.get(DcMotor.class, "fRight");
        DcMotor bLeft = hardwareMap.get(DcMotor.class, "bLeft");
        DcMotor bRight = hardwareMap.get(DcMotor.class, "bRight");
        DcMotor intakeFront = hardwareMap.get(DcMotor.class, "intakeFront");
        DcMotor intakeBack = hardwareMap.get(DcMotor.class, "intakeBack");
        DcMotor shooter1 = hardwareMap.get(DcMotor.class, "shooter1");
        DcMotor shooter2 = hardwareMap.get(DcMotor.class, "shooter2");
        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        KLog.setDebug(true);
        int lastShooter1 = 0;
        int lastShooter2 = 0;
        int lastIntakeFront = 0;

        waitForStart();
        KLog.d("Test_EncoderHand", "started");
        while (opModeIsActive()) {
            int shooter1Ticks = shooter1.getCurrentPosition();
            int shooter2Ticks = shooter2.getCurrentPosition();
            int intakeFrontTicks = intakeFront.getCurrentPosition(); // same hub, to compare

            if (shooter1Ticks != lastShooter1) KLog.d("Test_EncoderHand", "shooter1 ticks=" + shooter1Ticks);
            if (shooter2Ticks != lastShooter2) KLog.d("Test_EncoderHand", "shooter2 ticks=" + shooter2Ticks);
            if (intakeFrontTicks != lastIntakeFront) KLog.d("Test_EncoderHand", "intakeFront ticks=" + intakeFrontTicks);
            lastShooter1 = shooter1Ticks;
            lastShooter2 = shooter2Ticks;
            lastIntakeFront = intakeFrontTicks;

            telemetry.addData("Shooter 1", shooter1Ticks);
            telemetry.addData("Shooter 2", shooter2Ticks);
            telemetry.update();
        }
    }
}
