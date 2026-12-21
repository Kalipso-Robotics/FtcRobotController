package org.firstinspires.ftc.teamcode.kalipsorobotics.test.octoquad;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryPathFlow;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryPathTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Scores every odometry method on the same lap (spec 008). Odometry runs through the normal
 * producer with the comparison on ({@code startOdometry(..., START, true)}), so one lap gives the
 * error of all five poses (BOARD, MATCH, WHEEL, WHEEL_HUB, WHEEL_FUSED) and three headings (octo,
 * hub, pod). See localization.OdometryComparer for what each one is.
 *
 * <p>Protocol: tape a mark on the floor and keep the robot still during init (OctoQuad IMU
 * calibration). Put the robot on the mark and press B to zero every estimator (and the match pose)
 * to (0,0,0) and start a lap; B works at any time. Drive a lap with gamepad1, put the robot back on
 * the mark and press A to log a TRIAL row with each method's error. Optional: press X at a second
 * taped mark (CHECK_X/Y_MM from the start mark) for a CHECK row: return-to-start can't see a
 * uniform scale error, this can. The heading at the second mark isn't known, so CHECK heading
 * errors are NaN. B and A only count with the robot at rest; the screen says when a press is refused.
 *
 * <p>Output: RobotLogs/OdoCompare_&lt;time&gt;.csv (a row every tick, TRIAL/CHECK/reset event rows;
 * format in specs/008-odometry-comparer/contracts/output-format.md) and logcat tag OdoCompare. Each
 * TRIAL is also appended to RobotLogs/OdometryPathSummary.csv as a FREEFORM row from the BOARD pose,
 * as before. After B you'll see a reset row then a match_reset row: B rewrites the match pose too.
 *
 * <p>The hub is mounted logo LEFT, USB UP; IMUModule already initializes it that way (DrivetrainConfig).
 *
 *   adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs ~/
 */
@TeleOp(name = "CompareOdometryTest", group = "Tune")
public class CompareOdometryTest extends LinearOpMode {

    /** Second taped mark for the CHECK row (X button), tape-measured from the start mark in the
     *  start frame (x forward, y right). Set both to the real measurement before running. */
    private static final double CHECK_X_MM = 2438;  // 4 tiles forward
    private static final double CHECK_Y_MM = 0;

    /** Odometer steps: only moves of 5 mm / 0.5 deg count, so jitter at rest adds nothing. */
    private static final double PATH_STEP_MM = 5, TURN_STEP_DEG = 0.5;
    private static final String[] NAMES = {"BOARD", "MATCH", "WHEEL", "WHEEL_HUB", "WHEEL_FUSED"};

    private OdometryComparer comparer;
    private DcMotor intakeFront, intakeBack;
    private double speed = 1;
    private boolean running;
    private int trialNum;
    private String note = "";

    private double pathMm, turnedDeg, prevX, prevY, lastHeadRad;
    private boolean prevSeeded, headingSeeded;
    private double[] lastErr;
    private String lastErrKind = "";

    @Override
    public void runOpMode() {
        intakeFront = hardwareMap.get(DcMotor.class, "intakeFront");
        intakeBack = hardwareMap.get(DcMotor.class, "intakeBack");
        OpModeUtilities opModeUtilities = new OpModeUtilities(hardwareMap, this, telemetry);
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);

        telemetry.addLine("KEEP ROBOT STILL: OctoQuad IMU calibrating (up to 15 s)");
        telemetry.update();
        ExecutorService exec = Executors.newSingleThreadExecutor();
        try {
            comparer = OpModeUtilities.startOdometry(opModeUtilities, exec, driveTrain, imuModule,
                    new Position(0, 0, 0), true);
            if (comparer == null) {
                telemetry.addLine("Needs OdometryConfig.USE_OCTOQUAD = true. Nothing to compare.");
                telemetry.update();
                waitForStart();
                return;
            }

            while (opModeInInit()) {
                telemetry.addLine("COMPARE ODOMETRY. After START: B on the mark = zero + start lap,");
                telemetry.addLine("A back on the mark = TRIAL, X at the 2nd mark = CHECK.");
                telemetry.update();
            }

            DriveAction drive = new DriveAction(driveTrain);
            while (opModeIsActive()) {
                OdometryComparer.Snapshot s = comparer.getSnapshot();
                boolean still = isStill();
                if (running) updateOdometer(s);

                drive.move(gamepad1);
                handleButtons(opModeUtilities, still);
                runIntake();
                render(s, still);
            }
        } finally {
            exec.shutdownNow(); // the odometry thread closes the comparer's file on its way out
        }
    }

    /** At rest by the board's own velocity and the board gyro's turn rate. */
    private static boolean isStill() {
        RawSensors.OctoLocalizer loc = SharedData.getOctoLocalizer();
        RawSensors.OctoImu imu = SharedData.getOctoImu();
        return loc.valid && imu.valid
                && Math.hypot(loc.vxMmS, loc.vyMmS) < OdometryPathFlow.STILL_MM_S
                && Math.abs(imu.turnRateRadS) < CalibrationMath.STILL_RAD_S;
    }

    private void handleButtons(OpModeUtilities opModeUtilities, boolean still) {
        if (gamepad1.bWasPressed()) {
            if (!still) {
                note = "hold still: NOT zeroed";
            } else {
                comparer.reset(new Position(0, 0, 0));
                SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
                pathMm = turnedDeg = 0;
                prevSeeded = headingSeeded = false;
                running = true;
                note = "ZEROED: lap " + (trialNum + 1) + " running";
            }
        } else if (gamepad1.xWasPressed()) {
            if (running) {
                lastErr = comparer.mark("CHECK", new Position(CHECK_X_MM, CHECK_Y_MM, Double.NaN));
                lastErrKind = "CHECK";
                note = "CHECK logged";
            }
        } else if (gamepad1.aWasPressed()) {
            if (!running) {
                note = "no lap running: B first";
            } else if (!still) {
                note = "hold still: NOT logged";
            } else {
                trialNum++;
                lastErr = comparer.mark("TRIAL", new Position(0, 0, 0));
                lastErrKind = "TRIAL " + trialNum;
                double closure = Math.hypot(lastErr[OdometryComparer.E_BOARD], lastErr[OdometryComparer.E_BOARD + 1]);
                OdometryPathTest.appendSummary(opModeUtilities, OdometryPathFlow.Summary.freeform(
                        pathMm, turnedDeg, closure, Math.toDegrees(lastErr[OdometryComparer.E_BOARD + 2])));
                note = String.format(Locale.US, "TRIAL %d: BOARD %.1f mm = %.2f%% of %.1f m", trialNum, closure,
                        pathMm > 0 ? 100 * closure / pathMm : 0, pathMm / 1000.0);
                running = false;
            }
        }
    }

    private void runIntake() {
        // Signs match SpeedController: front +, back - = intake in.
        if (gamepad1.right_trigger > 0.1) {
            intakeFront.setPower(speed);
            intakeBack.setPower(-speed);
        } else if (gamepad1.right_bumper) {
            intakeFront.setPower(-1);   // regurgitate
            intakeBack.setPower(1);
        } else {
            intakeFront.setPower(0);
            intakeBack.setPower(0);
        }
        if (gamepad1.dpadDownWasPressed()) {
            speed = MathFunctions.clamp(speed - 0.1, 0, 1);
        } else if (gamepad1.dpadUpWasPressed()) {
            speed = MathFunctions.clamp(speed + 0.1, 0, 1);
        }
    }

    /** Path length and angle turned this lap, from the BOARD pose and octo heading. */
    private void updateOdometer(OdometryComparer.Snapshot s) {
        double step = Math.hypot(s.board.x - prevX, s.board.y - prevY);
        if (!prevSeeded || step >= PATH_STEP_MM) {
            if (prevSeeded) pathMm += step;
            prevX = s.board.x;
            prevY = s.board.y;
            prevSeeded = true;
        }
        if (!headingSeeded) {
            lastHeadRad = s.headOcto;
            headingSeeded = true;
            return;
        }
        double d = Math.abs(Math.toDegrees(s.headOcto - lastHeadRad));
        if (d >= TURN_STEP_DEG) {
            turnedDeg += d;
            lastHeadRad = s.headOcto;
        }
    }

    private void render(OdometryComparer.Snapshot s, boolean still) {
        telemetry.addData("headings octo / hub / pod", "%7.2f / %7.2f / %7.2f deg",
                Math.toDegrees(s.headOcto), Math.toDegrees(s.headHub), Math.toDegrees(s.headPod));
        OdometryComparer.P[] poses = {s.board, s.match, s.wheel, s.wheelHub, s.wheelFused};
        for (int i = 0; i < poses.length; i++) {
            telemetry.addData(NAMES[i], "%8.1f / %8.1f mm / %7.2f deg",
                    poses[i].x, poses[i].y, Math.toDegrees(poses[i].th));
        }
        telemetry.addData("WHEEL_FUSED heading from", s.fusedSrc == 'o' ? "octo" : s.fusedSrc == 'h' ? "HUB" : "PODS");
        telemetry.addData("spread", "%.1f mm, %.2f deg", s.spreadMM, Math.toDegrees(s.spreadHeadRad));
        telemetry.addData("file / hub", "%s / %s", s.fileOk ? "ok" : "FAILED", s.hubValid ? "ok" : "NO DATA");
        telemetry.addData("this lap", "%.1f m driven, %.0f deg turned", pathMm / 1000.0, turnedDeg);
        if (lastErr != null) {
            telemetry.addLine("--- " + lastErrKind + " error: closure mm / heading deg ---");
            for (int i = 0; i < NAMES.length; i++) {
                telemetry.addData(NAMES[i], "%7.1f mm / %7.2f deg",
                        Math.hypot(lastErr[3 * i], lastErr[3 * i + 1]), Math.toDegrees(lastErr[3 * i + 2]));
            }
            telemetry.addData("heading octo / hub / pod", "%7.2f / %7.2f / %7.2f deg",
                    Math.toDegrees(lastErr[OdometryComparer.E_HEAD]),
                    Math.toDegrees(lastErr[OdometryComparer.E_HEAD + 1]),
                    Math.toDegrees(lastErr[OdometryComparer.E_HEAD + 2]));
        }
        telemetry.addLine(still ? "at rest" : "moving...");
        if (!note.isEmpty()) telemetry.addLine("! " + note);
        telemetry.addLine(running
                ? ">>> LAP RUNNING <<<  back on the mark -> A = TRIAL.  B = restart.  X at 2nd mark = CHECK."
                : "IDLE. Robot on the mark -> B = zero + start.");
        telemetry.addLine("Intake speed (dpad up/down): " + speed + "  RT = in, RB = regurgitate");
        telemetry.update();
    }
}
