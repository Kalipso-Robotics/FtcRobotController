package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.DriveConstants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.FeedforwardFit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Kinematics;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Localizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.OdometryLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Pose2d;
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
 * Measures kS, kV and kA for DriveConstants with the four WPILib SysId tests on each axis:
 * a slow voltage ramp forward and backward (quasistatic) and a voltage step forward and
 * backward (dynamic). Twelve tests in all, each started with A. B stops the robot.
 *
 * Give the robot MAX_DISTANCE_MM plus stopping room in front and to its left. Each backward
 * test brings it back near where the forward test started.
 */
@Config
@TeleOp(name = "Feedforward Tuner", group = "Tuning")
public class FeedforwardTuner extends KOpMode {
    public static double RAMP_VOLTS_PER_S = 3;
    public static double STEP_VOLTS = 6;
    public static double MAX_VOLTS = 9;
    public static double MAX_DISTANCE_MM = 1200;
    public static double MAX_SECONDS = 3;
    /** Rim speed below which samples are left out of the fit. */
    public static double MIN_SPEED_MM_S = 50;

    private static final String[] AXIS_NAMES = {"FORWARD", "STRAFE", "TURN"};
    private static final ChassisSpeeds[] AXIS_TWISTS = {
            new ChassisSpeeds(1, 0, 0), new ChassisSpeeds(0, 1, 0), new ChassisSpeeds(0, 0, 1)};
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
        Kinematics kinematics = DriveConstants.kinematics();
        KFileWriter file = new KFileWriter("FeedforwardTuner", opModeUtilities);
        file.writeLine("axis,test,seconds,volts,rimSpeedMmS");
        List<String> results = new ArrayList<>();
        FeedforwardFit fit = new FeedforwardFit(MIN_SPEED_MM_S);
        int test = 0;
        boolean wasA = false;

        telemetry.addLine("Feedforward Tuner. Press START, then A for each test.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive() && test < 12) {
            opModeUtilities.clearBulkCache();
            int axis = test / 4;
            int kind = test % 4;
            telemetry.addLine("Next: " + AXIS_NAMES[axis] + " " + TEST_NAMES[kind] + " (" + (test + 1) + " of 12)");
            telemetry.addLine("A runs it. B stops a running test.");
            for (String line : results) {
                telemetry.addLine(line);
            }
            telemetry.update();

            boolean a = gamepad1.a;
            if (a && !wasA) {
                double[] pattern = kinematics.toWheels(AXIS_TWISTS[axis]);
                double rimPerUnit = Kinematics.maxAbs(pattern);
                boolean finished = runTest(driveTrain, localizer, fit, file, axis, kind, pattern, rimPerUnit);
                driveTrain.setPower(0, 0, 0, 0);
                sleep(700);
                if (finished) {
                    test++;
                    if (kind == 3) {
                        results.add(report(AXIS_NAMES[axis], fit, file));
                        fit = new FeedforwardFit(MIN_SPEED_MM_S);
                    }
                }
            }
            wasA = a;
        }

        file.close();
        while (opModeIsActive()) {
            telemetry.addLine("Done. Copy these into DriveConstants:");
            for (String line : results) {
                telemetry.addLine(line);
            }
            telemetry.addLine("Saved to " + file.getPath());
            telemetry.update();
        }
        OpModeUtilities.shutdownExecutorService(executorService);
        cleanupRobot();
    }

    /** Runs one test and adds its samples to the fit. False if B stopped it, and then nothing is added. */
    private boolean runTest(DriveTrain driveTrain, Localizer localizer, FeedforwardFit fit, KFileWriter file,
                            int axis, int kind, double[] pattern, double rimPerUnit) {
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
            if (seconds > MAX_SECONDS || volts > MAX_VOLTS || pose.distanceTo(start) > MAX_DISTANCE_MM) {
                break;
            }
            ChassisSpeeds robot = localizer.fieldVelocity().fieldToRobot(pose.heading);
            double rimSpeed = new double[]{robot.vx, robot.vy, robot.omega}[axis] * rimPerUnit;
            samples.add(new double[]{seconds, sign * volts, rimSpeed});

            double power = sign * volts / SharedData.getVoltage() / rimPerUnit;
            driveTrain.setPower(pattern[0] * power, pattern[1] * power, pattern[2] * power, pattern[3] * power);
        }

        double[] seconds = new double[samples.size()];
        double[] volts = new double[samples.size()];
        double[] speed = new double[samples.size()];
        for (int i = 0; i < samples.size(); i++) {
            seconds[i] = samples.get(i)[0];
            volts[i] = samples.get(i)[1];
            speed[i] = samples.get(i)[2];
            file.writeLine(String.format(Locale.US, "%s,%s,%.4f,%.3f,%.1f",
                    AXIS_NAMES[axis], TEST_NAMES[kind], seconds[i], volts[i], speed[i]));
        }
        fit.addRun(seconds, volts, speed);
        return true;
    }

    private static String report(String axis, FeedforwardFit fit, KFileWriter file) {
        FeedforwardFit.Result result = fit.solve();
        String line = result == null || result.axis.kV <= 0
                ? axis + ": no fit. Check that the robot moved the way the test name says."
                : String.format(Locale.US, "%s_KS = %.3f; %s_KV = %.5f; %s_KA = %.5f; // R2 %.3f, %d samples",
                axis, result.axis.kS, axis, result.axis.kV, axis, result.axis.kA, result.rSquared, fit.count());
        file.writeLine(line);
        KLog.d("Auto_Pursuit", line);
        return line;
    }
}
