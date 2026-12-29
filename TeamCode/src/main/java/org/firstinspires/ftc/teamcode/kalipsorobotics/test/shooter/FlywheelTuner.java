package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.FieldOrientedDriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToPos;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter.FlywheelTuning.Constants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import org.ksuite.dash.KDash;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Measures the flywheel's kS, kV and kA by itself, the way PurePursuit's are measured (FlywheelTuning has the method).
 * kP is set in the middle of the run: by hand, or press Y to search for it automatically.
 * WITH_BALLS (X switches it): the stopper stays closed and both intakes push the balls against it while kS, kV and kP are
 * measured and in the final comparison, so they fit the battery sag and rubbing of a real shot. Without it: no balls, and the
 * intakes and stopper are not even started: starting them raises both intakes, and holding them up drains the battery.
 *
 * The flywheel has two motors with the same power. The run first turns the wheel with each one alone, and stops if the second is
 * dead or backwards. After adding or removing a motor, run it as a new flywheel (A alone), not as fine tuning.
 *
 * 1. Guard the wheel, load the balls (none if WITH_BALLS is off), charged battery. Check that the wheel is rated for SAFE_MAX_RPS.
 * 2. Press A. The wheel spins BY ITSELF after a countdown. B (or Stop) stops it.
 *    For a flywheel that is already tuned, hold BOTH TRIGGERS and press A: it checks the constants in ShooterConfig, searches
 *    kP closely around theirs and refits kA, with no step 3.
 * 3. When it says YOUR TURN, press Y to find kP automatically, or set it yourself: dpad up/down = KP_STEP, right/left =
 *    KP_FINE_STEP. After the search you can still change kP, or search again. The target jumps, then slides like in driving.
 *    Press A when you are happy with it. The rest runs by itself.
 *    Right trigger turns the intake on or off, here and in step 5, with or without WITH_BALLS.
 * 4. PASS shows four lines to copy into ShooterConfig. KEEP CURRENT and FAILED change nothing.
 * 5. Optional: Y tunes by hand for as long as you like, starting from the measured constants. A accepts, B stops.
 *    The sticks drive, as in TeleOp, and the target RPS follows the distance to the Hive through the shooter's distance table.
 *    RB slow, LB makes the way the robot faces "stick up", Back zeroes odometry in the loading-zone corner (robot facing +x),
 *    X switches between that target and automatic steps.
 *
 * Dashboard: every setting below is under FlywheelTuner. Settings are read when a run starts; the HAND_ ones apply live.
 * Graph targetRps, actualRps, errorRps, motorPower, powerFromKp, lastCycleErrorRps, robotSpeedMps, distanceM.
 *
 * K Dash (http://192.168.43.1:8003): graph flywheel/targetRps and flywheel/shooter1Rps together. Also there: errorRps, power
 * (of each motor), batteryV, kP, step and control (TARGET RPS, POWER or OFF). targetRps and errorRps are only there with a
 * target, so not while the motor is measured with plain power (step MODEL, control POWER).
 * Logs, tag KLog_FlywheelTuner: every result, and a line with the same numbers ten times a second (K Dash shows about two).
 *
 * Results also go to KLog (adb logcat -d | grep KLog_FlywheelTuner) and RobotLogs/FlywheelTuner_<date>.csv.
 * Nothing reads them back, and this OpMode never changes ShooterConfig.
 */
@Config
@TeleOp(name = "FlywheelTuner", group = "Tune")
public class FlywheelTuner extends KOpMode {
    private static final String TAG = "FlywheelTuner";

    /** Tune with balls loaded, the intake running and the stopper closed. */
    public static boolean WITH_BALLS = false;
    /** Power of both intakes while the wheel is powered. A shot feeds with IntakeConfig.SHOT_FEED_POWER. */
    public static double INTAKE_POWER = 1;
    /** An intake slower than this for INTAKE_JAM_S ends the run: a stalled motor burns out. Free speed is about 27. */
    public static double INTAKE_JAM_RPS = 2; // TODO-measure
    public static double INTAKE_JAM_S = 2;

    // Motor RPS.
    /** Never go above this: the run stops itself. No test can find it. Keep it at or under what the wheel and hub are rated for. */
    public static double SAFE_MAX_RPS = 58; // TODO-measure: check the wheel's rating
    // From ShooterInterpolationConfig.shooterData (49.3 to 59.1): change them when the table changes. 0 = found on the real
    // motor, but automatic stops at USABLE_POWER, about 45 RPS here. The 2293 mm row (59.1) is above the highest on
    // purpose: simulated runs that high ran out of power. Start at 12.8 V or more. With balls, use 47 / 51 / 54.
    /** Lowest RPS to tune at: a little under the lowest you shoot at. */
    public static double MIN_RPS = 49;
    /** The RPS of the starting spot, the middle of the table: kP is chosen here. */
    public static double MAIN_RPS = 53.5;
    /** Highest RPS to tune at: the motor must still have power to spare. */
    public static double MAX_TUNE_RPS = 55.6;

    // By hand. Filled in when a by-hand step starts, then live. During the run only HAND_KP counts; after it (Y) all four do.
    public static double HAND_KS = 0;
    public static double HAND_KV = 0;
    public static double HAND_KP = 0;
    public static double HAND_KA = 0;
    /** Dpad up/down and right/left. */
    public static double KP_STEP = 0.1;
    public static double KP_FINE_STEP = 0.01;
    /** Share of full stick power while tuning by hand; RB is slower still. */
    public static double DRIVE_POWER = 1;

    public static double TOLERANCE_RPS = 0.5;
    /** Counts per motor turn. KMotor.getRPS assumes 28 too: change both. */
    public static double COUNTS_PER_REV = 28;
    /** Only used to show the wheel's own speed. */
    public static double MOTOR_REVS_PER_WHEEL_REV = 1;
    /** Real match loop time (interval_ms in a ShooterLog CSV). It is part of the delay that limits kP. */
    public static double MATCH_LOOP_MS = 20;
    public static double MIN_BATTERY_V = 11.5;
    /** RPS per metre from the distance table, for the driving test and to show limits as driving speeds. 0 = unknown. */
    public static double TABLE_SLOPE_RPS_PER_M = 6.8; // shooterData, first row to last
    /** How fast the robot drives toward or away from the Hive in the driving test. With the slope above it sets how fast the target moves. */
    public static double DRIVE_MPS = 1.3; // TODO-measure
    /** What kP is chosen for: 0 = only sudden jumps, 1 = only driving, 0.5 = both equally. */
    public static double DRIVE_WEIGHT = 0.5;
    public static double COUNTDOWN_S = 3;

    // How the motor is measured. The defaults should do; FlywheelTuning.Settings explains each.
    public static double RAMP_POWER_PER_S = 0.05;
    public static double START_POWER = 0.35;
    public static double STEP_SHARE = 0.8;
    public static double SAFE_MARGIN = 1.15;
    public static double USABLE_POWER = 0.8;
    public static double LOWEST_SHARE = 0.3;
    public static double FIT_WARN_PCT = 3;
    public static double FIT_FAIL_PCT = 10;
    public static int AUTO_KP_VALUES = 5; // kPs the Y search tries. More is finer, but heats the loaded intakes for longer
    public static int AUTO_KP_REPEATS = 3; // times it tries each
    public static double AUTO_KP_TO = 3; // highest kP it tries: 2 = where shaking is calculated to start, 3 = the most allowed. It takes the highest one that stays calm, with room above
    public static int MEASURE_PASSES = 2; // step 1 repeats: more is slower and more accurate
    public static double KP_STEP_SHARE = 0.1;
    public static double BY_HAND_TIMEOUT_S = 600;

    private static final long SCREEN_MS = 100;

    private FlywheelTuning tuning; // the latest run, for tuning by hand after it
    private KFileWriter file;
    private Intake intake; // null = not needed yet, or not found: only tuning without balls works
    private boolean triedIntake = false;

    // Driving, only while tuning by hand after a run
    private DriveTrain driveTrain;
    private FieldOrientedDriveAction driveAction; // null = not started, or drive motors, IMU or odometry missing
    private ResetOdometryToPos zero;
    private boolean handTuning = false;
    private boolean followDistance = true;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
        Shooter shooter = new Shooter(opModeUtilities);
        try {
            while (opModeInInit()) {
                switchBalls();
                show(readyScreen());
                sleep(SCREEN_MS);
            }
            List<String> result = null;
            while (opModeIsActive()) {
                switchBalls();
                if (kGamePad1.isButtonAFirstPressed() && (intake != null || !WITH_BALLS)) {
                    result = tune(shooter, kGamePad1.isLeftTriggerPressed() && kGamePad1.isRightTriggerPressed());
                    kGamePad1.isButtonYFirstPressed();
                    kGamePad1.isButtonAFirstPressed(); // a press during the run must not start another one
                }
                if (kGamePad1.isButtonYFirstPressed() && tuning != null && tuning.canTuneByHand()) {
                    startDriving();
                    handTuning = true;
                    try {
                        result = tuning.tuneByHand();
                    } finally {
                        handTuning = false;
                        zero = null;
                        if (driveAction != null) driveTrain.setPower(0);
                    }
                    addFooter(result);
                    kGamePad1.isButtonAFirstPressed(); // the A that accepted must not start a run
                    kGamePad1.isButtonYFirstPressed();
                }
                show(result == null ? readyScreen() : result);
                sleep(SCREEN_MS);
            }
        } finally {
            shooter.stop();
            if (intake != null) intake.stop();
            if (file != null) file.close();
            cleanupRobot();
        }
    }

    private void switchBalls() {
        if (kGamePad1.isButtonXFirstPressed()) {
            WITH_BALLS = !WITH_BALLS;
            FtcDashboard.getInstance().updateConfig();
        }
        if (WITH_BALLS) startIntake(); // now, not at A: the stopper must be closed before the balls go in
    }

    /** Closes the stopper and raises both intakes, once per OpMode and only when needed: they draw power from then on. */
    private void startIntake() {
        if (triedIntake) return;
        triedIntake = true;
        try {
            new Stopper(opModeUtilities).setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
            intake = new Intake(opModeUtilities);
        } catch (RuntimeException e) {
            KLog.e(TAG, "event=noIntake", e);
        }
    }

    /** One run: for a new flywheel, or fine tuning the constants in ShooterConfig. Returns the result screen. */
    private List<String> tune(Shooter shooter, boolean fineTune) {
        KLog.setDebug(true); // the results go to KLog; initializeRobot resets this for the next OpMode
        if (file != null) file.close();
        file = new KFileWriter("FlywheelTuner", opModeUtilities); // stays open for tuning by hand
        file.writeLine(FlywheelTuning.CSV_HEADER);
        // A copy: the run can compare against ShooterConfig but never change it.
        Constants current = new Constants(ShooterConfig.ks, ShooterConfig.kV, ShooterConfig.kp, ShooterConfig.kA);
        FlywheelTuning.Settings settings = settings();
        settings.fineTune = fineTune;
        tuning = new FlywheelTuning(settings, current, new RobotRig(shooter));
        file.writeLine(String.format(Locale.US, "# event=load withBalls=%b intakePower=%.2f voltageExponent=%.3f",
                WITH_BALLS, INTAKE_POWER, ShooterConfig.VOLTAGE_COMP_EXPONENT));
        tuning.run(); // always ends with the motor off
        List<String> screen = tuning.screen();
        addFooter(screen);
        return screen;
    }

    /** Once per OpMode, and not before it is needed: the automatic run also works on a bench with no drivetrain. */
    private void startDriving() {
        if (driveAction != null) return;
        try {
            DriveTrain.setInstanceNull();
            driveTrain = DriveTrain.getInstance(opModeUtilities);
            IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
            OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, null); // the pose from the last OpMode, else the corner
            driveAction = new FieldOrientedDriveAction(driveTrain, imuModule);
        } catch (RuntimeException e) {
            KLog.e(TAG, "event=noDrivetrain", e);
        }
    }

    private void driveRobot() {
        if (kGamePad1.isLeftBumperFirstPressed()) driveAction.setForwardToCurrentHeading();
        if (kGamePad1.isBackButtonFirstPressed()) zero = new ResetOdometryToPos(new Position(FieldConfig.CORNER_ZERO_POSITION));
        if (zero != null && zero.updateCheckDone()) zero = null;
        driveAction.setPowerCoefficient(DRIVE_POWER * (kGamePad1.isRightBumperPressed() ? 0.3 : 1));
        driveAction.move(gamepad1);
    }

    private static double distanceMm() {
        return ShooterRun.getDistanceToTargetFromCurrentPos(SharedData.getTargetPoint()); // what TeleOp's shooter uses
    }

    private void addFooter(List<String> screen) {
        screen.add("");
        if (tuning.canTuneByHand()) screen.add("Press Y to drive around and tune by hand with live graphs");
        screen.add("Press A for a new flywheel, or hold both triggers + A to fine tune ShooterConfig's constants");
        screen.add("Full log: RobotLogs/" + new File(file.getPath()).getName());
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
        s.driveMps = DRIVE_MPS;
        s.driveWeight = DRIVE_WEIGHT;
        s.countdownS = COUNTDOWN_S;
        s.rampPowerPerS = RAMP_POWER_PER_S;
        s.startPower = START_POWER;
        s.stepShare = STEP_SHARE;
        s.safeMargin = SAFE_MARGIN;
        s.usablePower = USABLE_POWER;
        s.lowestShare = LOWEST_SHARE;
        s.fitWarnPct = FIT_WARN_PCT;
        s.fitFailPct = FIT_FAIL_PCT;
        s.measurePasses = MEASURE_PASSES;
        s.autoKpValues = AUTO_KP_VALUES;
        s.autoKpRepeats = AUTO_KP_REPEATS;
        s.autoKpTo = AUTO_KP_TO;
        s.kpStepShare = KP_STEP_SHARE;
        s.byHandTimeoutS = BY_HAND_TIMEOUT_S;
        s.shooterMaxRps = ShooterInterpolationConfig.MAX_RPS;
        return s;
    }

    private List<String> readyScreen() {
        List<String> s = new ArrayList<>();
        s.add("FLYWHEEL TUNER: finds kS, kV, kP and kA");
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
        if (WITH_BALLS && intake == null) {
            s.add("INTAKE NOT FOUND: A does nothing. Check the config, or press X to tune without balls");
        }
        s.add(WITH_BALLS ? "1. LOAD THE BALLS. The intakes run and the stopper stays closed (X = without balls)"
                : "1. Take out all balls (X = with balls: raises the intakes, closes the stopper)");
        s.add("2. Keep hands, hair and sleeves away from the wheel");
        s.add((opModeIsActive() ? "3. " : "3. Press START, then ") + "choose. The wheel spins BY ITSELF:");
        s.add("     A = new flywheel, measures everything");
        s.add("     Hold both triggers + A = fine tune the constants in ShooterConfig");
        if (ShooterConfig.kV > 0) {
            s.add(String.format(Locale.US, "     (now kS %.6f, kV %.6f, kP %.6f, kA %.6f)", ShooterConfig.ks, ShooterConfig.kV, ShooterConfig.kp, ShooterConfig.kA));
        }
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
        sendToDashboard(lines, null);
        KDash.update(); // between runs too, or K Dash would hold back changed settings
    }

    /** Same words as the Driver Station, plus numbers that Dashboard can graph. */
    private static void sendToDashboard(List<String> lines, Map<String, Double> numbers) {
        TelemetryPacket packet = new TelemetryPacket();
        if (numbers != null) {
            for (Map.Entry<String, Double> n : numbers.entrySet()) {
                packet.put(n.getKey(), n.getValue());
            }
        }
        for (String line : lines) {
            packet.addLine(line);
        }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    /** The real shooter, through the same Shooter.goToRPS loop matches use. */
    private class RobotRig implements FlywheelTuning.Rig {
        private static final long VOLTS_NS = 50_000_000L; // a voltage read is a slow hub command

        private final Shooter shooter;
        private final KMotor motor;
        private double power = 0;
        private double volts = 0;
        private long voltsNs;
        private long loopNs = System.nanoTime();
        private long screenMs = 0;
        private List<String> lines = new ArrayList<>();
        private final boolean withBalls = WITH_BALLS; // a run does not change halfway
        private boolean loaded = false;
        private boolean feeding = false;
        private boolean byHandLoop = false; // this loop is a by-hand one: the driver decides about the intake
        private boolean handFeed = false;
        private long feedOkNs;
        private String jam = null;

        RobotRig(Shooter shooter) {
            this.shooter = shooter;
            this.motor = shooter.getShooterMotor();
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
        public void load(boolean on) {
            loaded = on;
            jam = null; // tuning by hand after a jammed run may try again
        }

        /** The intake pushes only while the wheel is powered, so it rests whenever the wheel does. */
        private void feed(boolean on) {
            on &= intake != null && (byHandLoop ? handFeed : withBalls && loaded);
            if (on == feeding) return;
            feeding = on;
            feedOkNs = System.nanoTime();
            if (on) intake.run(INTAKE_POWER);
            else intake.stop();
        }

        private void checkJam() {
            if (!feeding || Math.min(intake.getRPSSideA(), intake.getRPSSideB()) >= INTAKE_JAM_RPS) {
                feedOkNs = System.nanoTime();
            } else if (System.nanoTime() - feedOkNs > INTAKE_JAM_S * 1e9) {
                jam = String.format(Locale.US, "Front intake %.1f RPS, back %.1f. Use fewer balls or a lower INTAKE_POWER",
                        intake.getRPSSideA(), intake.getRPSSideB());
            }
        }

        @Override
        public String loadProblem() {
            return jam;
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
        public void startByHand(Constants start, double suggestedKp) {
            HAND_KS = start.ks;
            HAND_KV = start.kV;
            HAND_KP = start.kp;
            HAND_KA = start.kA;
            FtcDashboard.getInstance().updateConfig(); // or Dashboard keeps showing the old numbers
            handFeed = withBalls;
            kGamePad1.isRightTriggerFirstPressed();
            kGamePad1.isButtonAFirstPressed(); // a press from before this step does not count
            kGamePad1.isButtonYFirstPressed();
        }

        @Override
        public Constants byHand() {
            byHandLoop = true;
            if (kGamePad1.isRightTriggerFirstPressed()) {
                handFeed = !handFeed;
                if (handFeed) startIntake();
            }
            int big = (kGamePad1.isDpadUpFirstPressed() ? 1 : 0) - (kGamePad1.isDpadDownFirstPressed() ? 1 : 0);
            int fine = (kGamePad1.isDpadRightFirstPressed() ? 1 : 0) - (kGamePad1.isDpadLeftFirstPressed() ? 1 : 0);
            if (big != 0 || fine != 0) {
                HAND_KP = Math.max(0, HAND_KP + big * KP_STEP + fine * KP_FINE_STEP);
                FtcDashboard.getInstance().updateConfig();
            }
            return new Constants(HAND_KS, HAND_KV, HAND_KP, HAND_KA);
        }

        @Override
        public boolean autoKpPressed() {
            return kGamePad1.isButtonYFirstPressed();
        }

        @Override
        public double drivingTargetRps() {
            return driveAction == null || !followDistance ? Double.NaN : shooter.getPrediction(distanceMm()).shooterRPS;
        }

        @Override
        public boolean accepted() {
            return kGamePad1.isButtonAFirstPressed();
        }

        @Override
        public boolean cancelled() {
            return gamepad1.b || !opModeIsActive();
        }

        @Override
        public void drive(double targetRps, Constants constants) {
            feed(true);
            byHandLoop = false; // byHand() sets it again every by-hand loop
            motor.getPIDFController().setKs(constants.ks); // this controller only, not ShooterConfig
            motor.getPIDFController().setKf(constants.kV);
            motor.getPIDFController().setKp(constants.kp);
            shooter.setKa(constants.kA);
            shooter.goToRPS(targetRps);
            power = motor.getLastPower();
        }

        @Override
        public void openLoop(double power12V) {
            feed(true);
            power = KMotor.shapePower(power12V, volts);
            shooter.setPower(power);
        }

        @Override
        public void openLoopOne(int which, double power12V) {
            power = KMotor.shapePower(power12V, volts);
            motor.setPowerOfOne(which - 1, power);
        }

        @Override
        public void stop() {
            power = 0;
            shooter.stop();
            feed(false);
        }

        @Override
        public double lastPower() {
            return power;
        }

        /** The same names every loop, so K Dash can graph the target and shooter1 on one graph. */
        private void sendToKDash(Map<String, Double> numbers, boolean logToo) {
            double target = numbers.get("targetRps"), shooter1 = numbers.get("actualRps"), error = numbers.get("errorRps");
            // Step MODEL drives with plain power. A target of 0 and an error of 0 would look like a perfect wheel, so send neither:
            // NaN breaks the line in K Dash. Leaving the signal out would join the parts before and after.
            boolean hasTarget = target > 0;
            String control = hasTarget ? "TARGET RPS" : power > 0 ? "POWER" : "OFF";
            KDash.put("flywheel/control", control);
            KDash.put("flywheel/targetRps", hasTarget ? target : Double.NaN);
            KDash.put("flywheel/shooter1Rps", shooter1);
            KDash.put("flywheel/errorRps", hasTarget ? error : Double.NaN);
            KDash.put("flywheel/power", power);
            KDash.put("flywheel/batteryV", volts);
            KDash.put("flywheel/step", tuning.stepName());
            if (numbers.containsKey("kP")) KDash.put("flywheel/kP", numbers.get("kP"));
            KDash.update();
            if (logToo) {
                KLog.d(TAG, () -> String.format(Locale.US, "event=rps step=%s%s shooter1Rps=%.2f power=%.3f batteryV=%.2f",
                        tuning.stepName(), hasTarget ? String.format(Locale.US, " targetRps=%.2f errorRps=%.2f", target, error) : "", shooter1, power, volts));
            }
        }

        @Override
        public void endLoop() {
            boolean showNow = System.currentTimeMillis() - screenMs >= SCREEN_MS;
            if (showNow) {
                screenMs = System.currentTimeMillis();
                checkJam();
                lines = tuning.screen();
                if (tuning.isByHand()) lines.add("Right trigger: intake on/off (now " + (feeding ? "ON" : "OFF") + "). ON also closes the stopper and raises the intakes");
                if (handTuning) {
                    lines.add("");
                    if (driveAction == null) {
                        lines.add("Driving is off: drive motors, IMU or OctoQuad not found. The target steps by itself");
                    } else {
                        lines.add(String.format(Locale.US, "Sticks drive. Target follows %s (X switches)", followDistance ? "DISTANCE" : "AUTOMATIC STEPS"));
                        lines.add(String.format(Locale.US, "Distance %.2f m,  at %s", distanceMm() / 1000, SharedData.getOdometryWheelIMUPosition().toCompactString()));
                        lines.add("RB slow,  LB this way is forward,  Back zero in the corner");
                    }
                }
                for (String line : lines) {
                    telemetry.addLine(line);
                }
                telemetry.update();
            }
            Map<String, Double> numbers = tuning.graph();
            if (handTuning && driveAction != null) {
                if (kGamePad1.isButtonXFirstPressed()) followDistance = !followDistance;
                driveRobot();
                PositionHistory.Motion m = SharedData.getOdometryWheelIMUMotion(80);
                if (m != null) numbers.put("robotSpeedMps", Math.hypot(m.vx, m.vy)); // mm per ms = m/s
                numbers.put("distanceM", distanceMm() / 1000);
            }
            sendToDashboard(lines, numbers); // every loop, so the graphs miss nothing
            sendToKDash(numbers, showNow);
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
            motor.getCurrentPosition(); // reads the hub now, so its delay is over before the next loop takes the time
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
