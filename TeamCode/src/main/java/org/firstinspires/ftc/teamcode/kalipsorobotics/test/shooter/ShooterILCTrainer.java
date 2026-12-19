package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.PID.PIDFController;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.pusher.PushBall;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterILC;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Map;
import java.util.TreeMap;

/**
 * Tagged volleys for the ILC portfolio (pythonScripts/shooter_ilc.py, shooter_ilc_report.py). Logs every loop to
 * RobotLogs/ShooterILC_<date>.csv with MODE and the ball tag on each row.
 *
 * MODE (Dashboard): the phase being measured.
 *   OPEN_LOOP       power = target / 77, no feedback (PIDFDataGraph's "before")
 *   PID             kF = 0, PID_KP / PID_KI
 *   PIDF            ShooterConfig gains (today's robot)
 *   PIDF_ILC        + ilc_profile.csv playback
 *   PIDF_ILC_TUNED  + playback, TUNED_KF / TUNED_KP from the learn report
 * Gamepad 1: Y flywheel on/off, RB/LB next/previous target RPS, dpad up/right/down = 1/2/3 balls, X big/small,
 * A = one volley through the real PushBall (only after SPINUP_MS at the target, so every phase fires alike).
 * Load the balls the protocol sheet says, set the tag, press A.
 */
@Config
@Disabled
@TeleOp(name = "ShooterILCTrainer", group = "Data")
public class ShooterILCTrainer extends KOpMode {
    private static final String TAG = "ShooterILCTrainer";

    public static String MODE = "PIDF";
    /** Near / mid / far LUT shots. */
    public static double NEAR_RPS = ShooterInterpolationConfig.NEAR_SHOOT_RPS;
    public static double MID_RPS = 40.1;
    public static double FAR_RPS = 41.1;
    public static double PID_KP = 0.14250; // TODO-measure: KpTuner-style run with kF = 0
    public static double PID_KI = 0;
    public static double TUNED_KF = ShooterConfig.kf; // from learn_report.json
    public static double TUNED_KP = ShooterConfig.kp; // from learn_report.json
    public static double OPEN_LOOP_POWER_PER_RPS = 1 / 77.0;
    public static double SPINUP_MS = 2000;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Intake intake = new Intake(new IntakeModule(opModeUtilities, IntakeSide.FRONT, IntakeConfig.SIDE_FRONT),
                new IntakeModule(opModeUtilities, IntakeSide.BACK, IntakeConfig.SIDE_BACK), null);
        Stopper stopper = new Stopper(opModeUtilities);
        Shooter shooter = new Shooter(opModeUtilities);
        PIDFController pidf = shooter.getShooterMotor().getPIDFController();
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        intake.lower();

        boolean wasLog = ShooterConfig.ILC_LOG, wasPlayback = ShooterConfig.ILC_PLAYBACK;
        Map<String, Integer> volleys = new TreeMap<>();
        int targetIndex = 0, tagCount = 1;
        boolean big = true, spinning = false;
        long readySinceMs = Long.MAX_VALUE;
        PushBall volley = null;

        telemetry.addLine("ShooterILCTrainer: set MODE, press start. Y = flywheel on.");
        telemetry.update();
        waitForStart();
        ShooterConfig.ILC_LOG = true;

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            long nowMs = System.currentTimeMillis();

            if (kGamePad1.isButtonYFirstPressed()) {
                spinning = !spinning;
                readySinceMs = nowMs;
            }
            boolean next = kGamePad1.isRightBumperFirstPressed(), previous = kGamePad1.isLeftBumperFirstPressed();
            if (next || previous) { // FirstPressed reads consume the press: read each once
                targetIndex = (targetIndex + (next ? 1 : 2)) % 3;
                readySinceMs = nowMs;
            }
            if (kGamePad1.isDpadUpFirstPressed()) tagCount = 1;
            if (kGamePad1.isDpadRightFirstPressed()) tagCount = 2;
            if (kGamePad1.isDpadDownFirstPressed()) tagCount = 3;
            if (kGamePad1.isButtonXFirstPressed()) big = !big;
            String size = big ? "big" : "small";
            ShooterILC.setTag(tagCount, size);
            ShooterILC.setMode(MODE);

            double target = spinning ? new double[]{NEAR_RPS, MID_RPS, FAR_RPS}[targetIndex] : 0;
            boolean ready = spinning && nowMs - readySinceMs >= SPINUP_MS;
            if (kGamePad1.isButtonAFirstPressed() && ready && !isPending(volley)) {
                volley = new PushBall(stopper, intake);
                volley.setName("ilcVolley");
                setLastShooterAction(volley);
                String key = MODE + " " + tagCount + size + " @" + target;
                volleys.merge(key, 1, Integer::sum);
                KLog.d(TAG, () -> "event=volley " + key + " volleyId=" + (ShooterILC.getVolleyId() + 1));
            }

            double rps = drive(shooter, pidf, target);

            telemetry.addData("mode", MODE);
            telemetry.addData("target / rps", "%.1f / %.2f %s", target, rps, ready ? "READY" : spinning ? "spinning up" : "off");
            telemetry.addData("tag (dpad, X)", "%d %s", tagCount, size);
            telemetry.addData("volley", isPending(volley) ? "feeding" : "A to fire");
            for (Map.Entry<String, Integer> e : volleys.entrySet()) {
                telemetry.addData(e.getKey(), e.getValue());
            }
            telemetry.update();
            updateActions();
        }

        shooter.stop();
        shooter.getILC().close();
        ShooterConfig.ILC_LOG = wasLog;
        ShooterConfig.ILC_PLAYBACK = wasPlayback;
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        cleanupRobot();
    }

    /** One flywheel loop in MODE's controller. Gains are re-set every loop so Dashboard edits apply at once. */
    private double drive(Shooter shooter, PIDFController pidf, double target) {
        boolean tuned = MODE.equals("PIDF_ILC_TUNED");
        ShooterConfig.ILC_PLAYBACK = MODE.startsWith("PIDF_ILC");
        if (MODE.equals("OPEN_LOOP")) {
            double power = OPEN_LOOP_POWER_PER_RPS * target;
            shooter.setPower(power);
            double rps = shooter.getRPS();
            shooter.getILC().record(target, rps, power, power, SharedData.getVoltage());
            return rps;
        }
        boolean pid = MODE.equals("PID");
        pidf.setKf(pid ? 0 : tuned ? TUNED_KF : ShooterConfig.kf);
        pidf.setKp(pid ? PID_KP : tuned ? TUNED_KP : ShooterConfig.kp);
        pidf.setKi(pid ? PID_KI : ShooterConfig.ki);
        shooter.goToRPS(target);
        return shooter.getRPS();
    }
}
