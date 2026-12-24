package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter.FlywheelTuning.Constants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * One button tunes the flywheel's kF, kP and kA (FlywheelTuning has the method). No balls, nothing to adjust: about 3 minutes.
 *
 * 1. Guard the wheel, no balls loaded, charged battery. Check that the wheel is rated for SAFE_MAX_RPS.
 * 2. Press A. The wheel spins BY ITSELF after a countdown. B (or Stop) stops it.
 * 3. PASS shows three lines to copy into ShooterConfig. KEEP CURRENT and FAILED change nothing.
 *
 * Results also go to KLog (adb logcat -d | grep KLog_FlywheelTuner) and RobotLogs/FlywheelTuner_<date>.csv.
 * Nothing reads them back, and this OpMode never changes ShooterConfig.
 */
@Config
@TeleOp(name = "FlywheelTuner", group = "Tune")
public class FlywheelTuner extends KOpMode {
    private static final String TAG = "FlywheelTuner";

    // Motor RPS.
    /** Never go above this: the run stops itself. No test can find it. Keep it at or under what the wheel and hub are rated for. */
    public static double SAFE_MAX_RPS = 58; // TODO-measure: check the wheel's rating
    // 0 = found on the real motor, starting slow. Type a number only when real shots have shown which RPS you use.
    /** Lowest RPS you shoot at. */
    public static double MIN_RPS = 0;
    /** The RPS your autos spin up to. */
    public static double MAIN_RPS = 0;
    /** Highest RPS you shoot at. */
    public static double MAX_TUNE_RPS = 0;

    public static double TOLERANCE_RPS = 0.5;
    /** Counts per motor turn. KMotor.getRPS assumes 28 too: change both. */
    public static double COUNTS_PER_REV = 28;
    /** Only used to show the wheel's own speed. */
    public static double MOTOR_REVS_PER_WHEEL_REV = 1;
    /** Real match loop time (interval_ms in a ShooterLog CSV). It is part of the delay that limits kP. */
    public static double MATCH_LOOP_MS = 20;
    public static double MIN_BATTERY_V = 11.5;
    /** RPS per metre from the distance table, to show the tracking limit as a driving speed. 0 = not shown. */
    public static double TABLE_SLOPE_RPS_PER_M = 8.3; // TODO-measure, Kalipsim V2 average
    public static double COUNTDOWN_S = 3;

    private static final long SCREEN_MS = 100;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
        Shooter shooter = new Shooter(opModeUtilities);
        Stopper stopper = new Stopper(opModeUtilities);
        try {
            while (opModeInInit()) {
                show(readyScreen());
                sleep(SCREEN_MS);
            }
            stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
            List<String> result = null;
            while (opModeIsActive()) {
                if (kGamePad1.isButtonAFirstPressed()) {
                    result = tune(shooter);
                    kGamePad1.isButtonAFirstPressed(); // a press during the run must not start another one
                }
                show(result == null ? readyScreen() : result);
                sleep(SCREEN_MS);
            }
        } finally {
            shooter.stop();
            cleanupRobot();
        }
    }

    /** One full run. Returns the result screen. */
    private List<String> tune(Shooter shooter) {
        KLog.setDebug(true); // the results go to KLog; initializeRobot resets this for the next OpMode
        KFileWriter file = new KFileWriter("FlywheelTuner", opModeUtilities);
        try {
            // A copy: the run can compare against ShooterConfig but never change it.
            Constants current = new Constants(ShooterConfig.kf, ShooterConfig.kp, ShooterConfig.kA);
            RobotRig rig = new RobotRig(shooter, file);
            FlywheelTuning tuning = new FlywheelTuning(settings(), current, rig);
            rig.tuning = tuning;
            file.writeLine(FlywheelTuning.CSV_HEADER);
            tuning.run();
            List<String> screen = tuning.screen();
            screen.add("");
            screen.add("Full log: RobotLogs/" + new File(file.getPath()).getName());
            screen.add("Press A to run again");
            return screen;
        } finally {
            shooter.stop(); // whatever happened above
            file.close();
        }
    }

    private static FlywheelTuning.Settings settings() {
        FlywheelTuning.Settings s = new FlywheelTuning.Settings();
        s.minRps = MIN_RPS;
        s.mainRps = MAIN_RPS;
        s.maxTuneRps = MAX_TUNE_RPS;
        s.safeMaxRps = SAFE_MAX_RPS;
        s.toleranceRps = TOLERANCE_RPS;
        s.countsPerRev = COUNTS_PER_REV;
        s.motorRevsPerWheelRev = MOTOR_REVS_PER_WHEEL_REV;
        s.matchLoopMs = MATCH_LOOP_MS;
        s.minBatteryV = MIN_BATTERY_V;
        s.tableSlopeRpsPerM = TABLE_SLOPE_RPS_PER_M;
        s.countdownS = COUNTDOWN_S;
        s.shooterMaxRps = ShooterInterpolationConfig.MAX_RPS;
        return s;
    }

    private List<String> readyScreen() {
        List<String> s = new ArrayList<>();
        s.add("FLYWHEEL TUNER: finds kF, kP and kA (about 3 minutes)");
        s.add("");
        String problem = settings().problem();
        if (problem != null) {
            s.add("NOT READY. On Dashboard, under FlywheelTuner, fix:");
            for (String one : problem.split("; ")) {
                s.add("  - " + one);
            }
            return s;
        }
        s.add(String.format(Locale.US, "RPS: lowest %s, main %s, highest %s", orAutomatic(MIN_RPS), orAutomatic(MAIN_RPS), orAutomatic(MAX_TUNE_RPS)));
        s.add(String.format(Locale.US, "Aims for %.0f RPS at most. Stops itself above %.0f: is the wheel rated for that?",
                settings().topRps(), SAFE_MAX_RPS));
        s.add("1. Take out all balls");
        s.add("2. Keep hands, hair and sleeves away from the wheel");
        s.add(opModeIsActive() ? "3. Press A to start. The wheel spins BY ITSELF." : "3. Press START, then A. The wheel spins BY ITSELF.");
        s.add("Press B at any time to stop it");
        return s;
    }

    private static String orAutomatic(double rps) {
        return rps == 0 ? "automatic" : String.format(Locale.US, "%.1f", rps);
    }

    private void show(List<String> lines) {
        for (String line : lines) {
            telemetry.addLine(line);
        }
        telemetry.update();
    }

    /** The real shooter, through the same Shooter.goToRPS loop matches use. */
    private class RobotRig implements FlywheelTuning.Rig {
        private static final long VOLTS_NS = 50_000_000L; // a voltage read is a slow hub command

        private final Shooter shooter;
        private final KMotor motor;
        private final KFileWriter file;
        FlywheelTuning tuning;

        private double power = 0;
        private double volts = 0;
        private long voltsNs;
        private long loopNs = System.nanoTime();
        private long screenMs = 0;

        RobotRig(Shooter shooter, KFileWriter file) {
            this.shooter = shooter;
            this.motor = shooter.getShooterMotor();
            this.file = file;
            opModeUtilities.clearBulkCache();
            readVolts();
        }

        private void readVolts() {
            voltsNs = System.nanoTime();
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                volts = sensor.getVoltage(); // the same sensor SharedData.refreshVoltage uses
                return;
            }
        }

        @Override
        public long nowNs() {
            return System.nanoTime();
        }

        @Override
        public int counts() {
            return motor.getCurrentPosition();
        }

        @Override
        public double hubRps() {
            return motor.getRPS();
        }

        @Override
        public double volts() {
            return volts;
        }

        @Override
        public boolean cancelled() {
            return gamepad1.b || !opModeIsActive();
        }

        @Override
        public void drive(double targetRps, Constants constants) {
            motor.getPIDFController().setKf(constants.kf); // this controller only, not ShooterConfig
            motor.getPIDFController().setKp(constants.kp);
            shooter.setKa(constants.kA);
            shooter.goToRPS(targetRps);
            power = motor.getLastPower();
        }

        @Override
        public void openLoop(double power12V) {
            power = KMotor.shapePower(power12V, volts);
            shooter.setPower(power);
        }

        @Override
        public void stop() {
            power = 0;
            shooter.stop();
        }

        @Override
        public double lastPower() {
            return power;
        }

        @Override
        public void endLoop() {
            if (System.currentTimeMillis() - screenMs >= SCREEN_MS) {
                screenMs = System.currentTimeMillis();
                show(tuning.screen());
            }
            if (System.nanoTime() - voltsNs >= VOLTS_NS) {
                readVolts();
            }
            long next = loopNs + (long) (MATCH_LOOP_MS * 1e6);
            long waitMs = Math.round((next - System.nanoTime()) / 1e6);
            if (waitMs > 0) {
                sleep(waitMs);
            }
            loopNs = System.nanoTime();
            opModeUtilities.clearBulkCache();
        }

        @Override
        public void log(String event) {
            KLog.d(TAG, event);
            file.writeLine("# " + event);
            try {
                file.flush(); // once per trial, so a crash keeps everything before it
            } catch (IOException e) {
                KLog.e(TAG, "event=flushFailed", e);
            }
        }

        @Override
        public void row(String csv) {
            file.writeLine(csv);
        }
    }
}
