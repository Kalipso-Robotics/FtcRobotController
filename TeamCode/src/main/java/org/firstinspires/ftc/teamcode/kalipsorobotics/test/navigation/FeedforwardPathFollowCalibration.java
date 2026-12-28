package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFrame;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.OdometryLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.FeedforwardFit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization.Localizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Measures kS, kV and kA in volts and mm for DriveConstants with the four WPILib SysId tests, driving straight:
 * a slow voltage ramp forward and backward (quasistatic) and a voltage step forward and
 * backward (dynamic). Each is started with A. B stops the robot.
 *
 * Give the robot MAX_DISTANCE_MM plus stopping room in front. Each backward test brings it
 * back near where the forward test started.
 */
@Config
@TeleOp(name = "FeedforwardPathFollowCalibration", group = "Tuning")
public class FeedforwardPathFollowCalibration extends KOpMode {
    /** Slow, so the ramp tests' acceleration and odometry's velocity lag bias kS less. */
    public static double RAMP_VOLTS_PER_S = 1.5;
    public static double STEP_VOLTS = 6;
    public static double MAX_VOLTS = 9;
    public static double MAX_DISTANCE_MM = 1200;
    /** A backstop; MAX_DISTANCE_MM normally ends each test first. */
    public static double MAX_SECONDS = 6;
    /** Rim speed below which samples are left out of the fit. */
    public static double MIN_SPEED_MM_S = 50;

    private static final String[] TEST_NAMES = {
            "quasistatic forward", "quasistatic backward", "dynamic forward", "dynamic backward"};

    @Override
    public void runOpMode() throws InterruptedException {
        super.initializeRobot();
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        ExecutorService executorService = Executors.newSingleThreadExecutor();
        OpModeUtilities.startOdometry(opModeUtilities, executorService, driveTrain, imuModule, new Position(0, 0, 0));

        Localizer localizer = new OdometryLocalizer();
        KFileWriter file = new KFileWriter("FeedforwardTuner", opModeUtilities);
        file.writeLine("test,seconds,volts,speedMmS");
        String result = "";
        FeedforwardFit fit = new FeedforwardFit(MIN_SPEED_MM_S);
        int test = 0;
        boolean wasA = false;

        telemetry.addLine("Feedforward Tuner. Press START, then A for each test.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive() && test < TEST_NAMES.length) {
            opModeUtilities.clearBulkCache();
            telemetry.addLine("Next: " + TEST_NAMES[test] + " (" + (test + 1) + " of " + TEST_NAMES.length + ")");
            telemetry.addLine("A runs it. B stops a running test.");
            telemetry.update();

            boolean a = gamepad1.a;
            if (a && !wasA) {
                boolean finished = runTest(driveTrain, localizer, fit, file, test);
                driveTrain.setPower(0, 0, 0, 0);
                sleep(700);
                if (finished) {
                    test++;
                }
            }
            wasA = a;
        }

        if (test == TEST_NAMES.length) {
            result = report(fit, file);
        }
        file.close();
        while (opModeIsActive()) {
            telemetry.addLine("Done. DriveConstants.FOLLOWER = new FollowerConfig(KS, KV * 25.4, KA * 25.4) with:");
            telemetry.addLine(result);
            telemetry.addLine("Saved to " + file.getPath());
            telemetry.update();
        }
        OpModeUtilities.shutdownExecutorService(executorService);
        cleanupRobot();
    }

    /** Runs one test and adds its samples to the fit. False if B stopped it, and then nothing is added. */
    private boolean runTest(DriveTrain driveTrain, Localizer localizer, FeedforwardFit fit, KFileWriter file, int kind) {
        double sign = kind % 2 == 0 ? 1 : -1;
        boolean quasistatic = kind < 2;
        Pose2d start = localizer.pose();
        long startNanos = System.nanoTime();
        List<double[]> samples = new ArrayList<>();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            SharedData.refreshVoltage(hardwareMap);
            if (gamepad1.b) {
                return false;
            }
            double seconds = (System.nanoTime() - startNanos) * 1e-9;
            double volts = quasistatic ? RAMP_VOLTS_PER_S * seconds : STEP_VOLTS;
            Pose2d pose = localizer.pose();
            if (seconds > MAX_SECONDS || volts > MAX_VOLTS || pose.distanceTo(start) * KalipsoFrame.MM_PER_INCH > MAX_DISTANCE_MM) {
                break;
            }
            // The SDK clips power to 1, so on a low battery the volts recorded are the volts the motors got.
            double power = sign * Math.min(1, volts / SharedData.getVoltage());
            double forwardSpeed = localizer.fieldVelocity().fieldToRobot(pose.heading).vx * KalipsoFrame.MM_PER_INCH;
            samples.add(new double[]{seconds, power * SharedData.getVoltage(), forwardSpeed});
            driveTrain.setPower(power, power, power, power);
        }

        double[] seconds = new double[samples.size()];
        double[] volts = new double[samples.size()];
        double[] speed = new double[samples.size()];
        for (int i = 0; i < samples.size(); i++) {
            seconds[i] = samples.get(i)[0];
            volts[i] = samples.get(i)[1];
            speed[i] = samples.get(i)[2];
            file.writeLine(String.format(Locale.US, "%s,%.4f,%.3f,%.1f", TEST_NAMES[kind], seconds[i], volts[i], speed[i]));
        }
        if (quasistatic) {
            fit.addQuasistaticRun(seconds, volts, speed);
        } else {
            fit.addDynamicRun(seconds, volts, speed);
        }
        return true;
    }

    private static String report(FeedforwardFit fit, KFileWriter file) {
        FeedforwardFit.Result result = fit.solve();
        String line = result == null || result.kV <= 0
                ? "No fit. Check that the robot drove straight forward and backward."
                : String.format(Locale.US, "KS = %.3f; KV = %.5f; KA = %.5f; // R2 %.3f, %d samples",
                result.kS, result.kV, result.kA, result.rSquared, fit.count());
        file.writeLine(line);
        KLog.d("Auto_Pursuit", line);
        return line;
    }
}
