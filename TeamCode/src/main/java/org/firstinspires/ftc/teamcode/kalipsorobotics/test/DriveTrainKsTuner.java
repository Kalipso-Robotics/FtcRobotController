package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.Odometry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;

/**
 * Finds the lowest motor power that moves the robot (kS) along forward, strafe and turn, from odometry velocity.
 * Each power is tried TRIALS_PER_POWER times per axis; an axis is done at the first power where most trials moved.
 *
 * The reported constants are converted to the reference battery voltage, the inverse of the scaling the
 * vector-braking follower applies.
 *
 * SUPERVISED USE ONLY. Keep about 0.75 m of clear floor on every side. Trials alternate direction so the robot stays
 * near where it started, and the whole run aborts if it gets MAX_TOTAL_MM from that spot. Hold gamepad B to abort:
 * the motors go to 0. A trial also ends if the robot travels MAX_TRIAL_MM or turns 90 degrees, and the motors are
 * zeroed when the OpMode stops or throws. Motion is judged from odometry alone, so if the robot visibly moves while
 * telemetry keeps reporting no motion, odometry is dead: abort.
 */
@TeleOp(name = "DriveTrainKsTuner", group = "Test")
public class DriveTrainKsTuner extends KOpMode {
    private enum Motion {
        FORWARD("K_S_FORWARD"), STRAFE("K_S_STRAFE"), TURN("K_S_TURN");

        final String constant;

        Motion(String constant) {
            this.constant = constant;
        }

        void drive(DriveTrain driveTrain, double p) {
            switch (this) {
                case FORWARD:
                    driveTrain.setPower(p, p, p, p);
                    break;
                case STRAFE:
                    driveTrain.setPower(p, -p, -p, p);
                    break;
                default:
                    driveTrain.setPower(p, -p, p, -p);
            }
        }
    }

    private DriveTrain driveTrain;
    private KFileWriter fileWriter;
    private static final String LOG_TAG = "DriveTrainKsTuner";

    private static final double POWER_INCREMENT = 0.005;  // Small increments for precision
    private static final double MAX_POWER = 0.3; // a drivetrain that needs more than this to move is broken, not stiff
    private static final double MIN_POWER = 0.0;

    private static final double LINEAR_SPEED_THRESHOLD = 20.0;   // mm/s
    private static final double ANGULAR_SPEED_THRESHOLD = 0.03;  // rad/s
    private static final double MAX_TRIAL_MM = 300;
    private static final double MAX_TRIAL_RAD = Math.PI / 2;
    private static final double MAX_TOTAL_MM = 500; // from the pose at start, across all trials

    private static final double TEST_DURATION = 1.0;  // seconds to test each power level
    private static final double SETTLE_TIME = 0.5;    // seconds to wait before measurement
    private static final int TRIALS_PER_POWER = 3;    // number of trials to average
    private static final int SAMPLE_MS = 10;

    private final double[] minPower = {-1, -1, -1};
    private final double[] rawPower = new double[3];
    private final double[] foundVoltage = new double[3];
    private Position origin;
    private int trialsRun = 0;
    private String abortReason = null;

    @Override
    protected void initializeRobot() {
        super.initializeRobot();

        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);

        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);

        Odometry.setInstanceNull();
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, new Position(0, 0, 0));
    }

    @Override
    public void runOpMode() {
        initializeRobot();

        try {
            fileWriter = new KFileWriter("DriveTrainKsTuner", opModeUtilities);
        } catch (RuntimeException e) {
            KLog.e(LOG_TAG, "event=csv_init_failed", e);
            fileWriter = null;
        }

        telemetry.addLine("DriveTrainKsTuner: supervised, keep 0.75 m clear on every side, hold B to abort");
        telemetry.addData("Log File", fileWriter != null ? "Ready" : "FAILED TO CREATE");
        telemetry.update();

        waitForStart();

        origin = SharedData.getOdometryWheelIMUPosition();
        try {
            writeLog("event=start increment=" + POWER_INCREMENT + " max_power=" + MAX_POWER + " trials=" + TRIALS_PER_POWER);

            for (double power = MIN_POWER; active() && power <= MAX_POWER; power += POWER_INCREMENT) {
                for (Motion motion : Motion.values()) {
                    if (minPower[motion.ordinal()] < 0) {
                        testPower(motion, power);
                    }
                }
                if (allFound()) {
                    break;
                }
            }

            reportResults();
            while (opModeIsActive()) {
                sleep(100);
            }
        } finally {
            driveTrain.setPower(0.0);
            if (fileWriter != null) {
                fileWriter.close();
            }
            cleanupRobot();
        }
    }

    private boolean active() {
        if (abortReason == null && kGamePad1.isBPressed()) {
            abortReason = "B pressed";
        }
        if (abortReason == null && origin.distanceTo(SharedData.getOdometryWheelIMUPosition()) > MAX_TOTAL_MM) {
            abortReason = "left the " + (int) MAX_TOTAL_MM + " mm area";
        }
        return opModeIsActive() && abortReason == null;
    }

    private boolean allFound() {
        for (double p : minPower) {
            if (p < 0) {
                return false;
            }
        }
        return true;
    }

    private void testPower(Motion motion, double power) {
        int moved = 0;
        for (int trial = 0; trial < TRIALS_PER_POWER && active(); trial++) {
            if (testTrial(motion, power, trial)) {
                moved++;
            }
        }
        if (moved * 2 > TRIALS_PER_POWER && active()) {
            double voltage = SharedData.getVoltage();
            rawPower[motion.ordinal()] = power;
            foundVoltage[motion.ordinal()] = voltage;
            minPower[motion.ordinal()] = power / KMotor.voltageScale(voltage, PurePursuitConfig.DRIVE_VOLTAGE_COMP_EXPONENT);
        }
    }

    private boolean testTrial(Motion motion, double power, int trial) {
        telemetry.addData("Testing", motion);
        telemetry.addData("Power", String.format(Locale.US, "%.4f", power));
        telemetry.addData("Trial", (trial + 1) + "/" + TRIALS_PER_POWER);
        telemetry.update();

        SharedData.refreshVoltage(hardwareMap);
        Position start = SharedData.getOdometryWheelIMUPosition();
        ElapsedTime timer = new ElapsedTime();
        double direction = trialsRun++ % 2 == 0 ? 1 : -1;
        motion.drive(driveTrain, direction * power);

        boolean limitHit = false;
        while (active() && timer.seconds() < SETTLE_TIME && !limitHit) {
            limitHit = travelLimitHit(start);
            sleep(SAMPLE_MS);
        }

        double sum = 0;
        int count = 0;
        timer.reset();
        while (active() && timer.seconds() < TEST_DURATION && !limitHit) {
            sum += speed(motion);
            count++;
            limitHit = travelLimitHit(start);
            sleep(SAMPLE_MS);
        }
        driveTrain.setPower(0.0);

        double meanSpeed = count > 0 ? sum / count : 0;
        double threshold = motion == Motion.TURN ? ANGULAR_SPEED_THRESHOLD : LINEAR_SPEED_THRESHOLD;
        boolean moved = limitHit || meanSpeed > threshold;
        writeLog(String.format(Locale.US, "event=trial motion=%s power=%.4f trial=%d speed=%.3f moved=%b limit=%b",
                motion, power, trial + 1, meanSpeed, moved, limitHit));
        KLog.d(LOG_TAG, () -> String.format(Locale.US, "event=trial motion=%s power=%.4f trial=%d speed=%.3f moved=%b",
                motion, power, trial + 1, meanSpeed, moved));

        sleep(500);
        return moved;
    }

    private boolean travelLimitHit(Position start) {
        Position now = SharedData.getOdometryWheelIMUPosition();
        return start.distanceTo(now) > MAX_TRIAL_MM
                || Math.abs(MathFunctions.angleWrapRad(now.getTheta() - start.getTheta())) > MAX_TRIAL_RAD;
    }

    private static double speed(Motion motion) {
        Velocity v = SharedData.getOdometryWheelIMUVelocity();
        double perMs = motion == Motion.TURN ? Math.abs(v.getTheta()) : Math.hypot(v.getX(), v.getY());
        return perMs * 1000.0; // mm/ms to mm/s, rad/ms to rad/s
    }

    private void reportResults() {
        driveTrain.setPower(0.0);
        telemetry.clear();
        telemetry.addLine(abortReason != null ? "ABORTED (" + abortReason + "), results below are partial" : "TUNING COMPLETE");
        for (Motion motion : Motion.values()) {
            double p = minPower[motion.ordinal()];
            String line = p >= 0 ? String.format(Locale.US, "%s = %.4f; // raw %.4f at %.2f V", motion.constant, p,
                    rawPower[motion.ordinal()], foundVoltage[motion.ordinal()])
                    : motion.constant + " = not found";
            telemetry.addLine(line);
            writeLog(line);
            KLog.d(LOG_TAG, () -> "event=result " + line);
        }
        telemetry.update();
    }

    private void writeLog(String message) {
        if (fileWriter != null) {
            fileWriter.writeLine(message);
        }
    }
}
