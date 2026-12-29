package org.firstinspires.ftc.teamcode.kalipsorobotics.test.octoquad;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryPathFlow;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryPathTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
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
 * error of all five poses (BOARD, MATCH, WHEEL, WHEEL_HUB, WHEEL_AND_HEADING_VOTE) and three headings (octo,
 * hub, pod). See localization.OdometryComparer for what each one is.
 *
 * <p>Protocol: tape a mark on the floor and keep the robot still during init (OctoQuad IMU
 * calibration). Put the robot on the mark and press B to zero every estimator (and the match pose)
 * to (0,0,0) and start a lap; B works at any time. Drive a lap with gamepad1, put the robot back on
 * the mark and press A to log a TRIAL row with each method's error. Optional: press X at a second
 * taped mark (CHECK_X/Y_MM from the start mark) for a CHECK row: return-to-start can't see a
 * uniform scale error, this can. The heading at the second mark isn't known, so CHECK heading
 * errors are NaN. B and A only count with the robot at rest, and no button counts without fresh board
 * data; the screen says when a press is refused. The screen shows OCTO (BOARD), WHEEL (pods only),
 * WHL+HUB (WHEEL_HUB) and WHL+HEAD VOTE (WheelAndHeadingVote, what autos and TeleOp drive with).
 * MATCH is that same method plus rezeroes, so it is only in the CSV.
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
@TeleOp(name = "OdometryCompareTest", group = "Calibration")
public class OdometryCompareTest extends LinearOpMode {

    /** Second taped mark for the CHECK row (X button), tape-measured from the start mark in the
     *  start frame (x forward, y right). Set both to the real measurement before running. */
    private static final double CHECK_X_MM = 2438;  // 4 tiles forward
    private static final double CHECK_Y_MM = 0;

    /** Odometer steps: only moves of 5 mm / 0.5 deg count, so jitter at rest adds nothing. */
    private static final double PATH_STEP_MM = 5, TURN_STEP_DEG = 0.5;
    private static final String[] NAMES = {"OCTO", "WHEEL", "WHL+HUB", "WHL+HEAD VOTE"};
    /** Where each shown pose's (x, y, th) error starts in mark()'s result. */
    private static final int[] ERR_AT = {OdometryComparer.E_BOARD, OdometryComparer.E_WHEEL, OdometryComparer.E_WHUB,
            OdometryComparer.E_WVOTE};
    /** Board data older than this means the odometry thread stalled. */
    private static final double STALE_MS = 500;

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
    private long zeroSeq = -1; // board read at the last B; -1 = match pose zero confirmed

    @Override
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE); // columns line up, 44 wide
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
                telemetry.addLine("COMPARE ODOMETRY: ready, press START");
                telemetry.addLine("B on the mark      = zero + start lap");
                telemetry.addLine("A back on the mark = TRIAL (ends lap)");
                telemetry.addLine("X at the 2nd mark  = CHECK (optional)");
                telemetry.addLine(String.format(Locale.US, "2nd mark: x %.0f, y %.0f mm from the mark",
                        CHECK_X_MM, CHECK_Y_MM));
                telemetry.addLine("WHL+HEAD VOTE = what the robot drives with");
                telemetry.update();
            }

            DriveAction drive = new DriveAction(driveTrain);
            while (opModeIsActive()) {
                OdometryComparer.Snapshot s = comparer.getSnapshot();
                boolean still = isStill();
                if (running) updateOdometer(s);
                confirmMatchZero(s);

                drive.move(gamepad1);
                handleButtons(opModeUtilities, still, boardOk(s));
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

    /** The last read was valid and recent; false when the board or the odometry thread died. */
    private static boolean boardOk(OdometryComparer.Snapshot s) {
        return s.boardValid && (System.nanoTime() - s.tNanos) / 1e6 < STALE_MS;
    }

    private void zeroMatchPose() {
        SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
        zeroSeq = comparer.getSnapshot().seq;
    }

    /** An odometry tick already in flight at B can overwrite the match pose zero. The second read
     *  after it can't have been: if MATCH and BOARD still disagree there, zero again. */
    private void confirmMatchZero(OdometryComparer.Snapshot s) {
        if (zeroSeq < 0 || s.seq < zeroSeq + 2) return;
        zeroSeq = -1;
        if (Math.hypot(s.match.x - s.board.x, s.match.y - s.board.y) > 1
                || Math.abs(MathFunctions.angleWrapRad(s.match.th - s.board.th)) > Math.toRadians(0.5)) {
            zeroMatchPose();
        }
    }

    private void handleButtons(OpModeUtilities opModeUtilities, boolean still, boolean boardOk) {
        if (!boardOk) {
            // Non-short-circuit: clear all three latches so a refused press can't fire later.
            if (gamepad1.bWasPressed() | gamepad1.xWasPressed() | gamepad1.aWasPressed()) {
                note = "no board data: press IGNORED";
            }
        } else if (gamepad1.bWasPressed()) {
            if (!still) {
                note = "hold still: NOT zeroed";
            } else {
                comparer.reset(new Position(0, 0, 0));
                zeroMatchPose();
                pathMm = turnedDeg = 0;
                prevSeeded = headingSeeded = false;
                running = true;
                note = "ZEROED";
            }
        } else if (gamepad1.xWasPressed()) {
            if (!running) {
                note = "no lap running: B first";
            } else {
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
                note = String.format(Locale.US, "TRIAL %d: OCTO %.0f mm = %.2f%% of %.1f m", trialNum, closure,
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

    /** Status and prompts first: the Driver Station cuts off the bottom. Lines stay within 44 columns. */
    private void render(OdometryComparer.Snapshot s, boolean still) {
        boolean boardOk = boardOk(s);
        telemetry.addLine((running ? ">>> LAP " + (trialNum + 1) + " RUNNING <<<" : "IDLE")
                + (!boardOk ? "   NO BOARD DATA" : still ? "   at rest" : "   moving..."));
        telemetry.addLine(running ? "A on mark=TRIAL  X 2nd mark=CHECK  B=redo" : "Robot on the mark, then B = zero + start");
        telemetry.addLine(note.isEmpty() ? " " : "! " + note);

        telemetry.addLine(String.format(Locale.US, "%-7s%9s%9s%9s", "HEADING", "octo", "hub", "pods"));
        telemetry.addLine(headingRow("deg", s.headOcto, s.headHub, s.headPod));
        if (lastErr != null) {
            telemetry.addLine(headingRow("ERR", lastErr[OdometryComparer.E_HEAD],
                    lastErr[OdometryComparer.E_HEAD + 1], lastErr[OdometryComparer.E_HEAD + 2]));
        }
        telemetry.addLine(" ");

        // ERR = distance from the mark in mm and heading error at the last TRIAL / CHECK.
        String header = String.format(Locale.US, "%-13s%7s%7s%5s", "POSE", "x mm", "y mm", "deg");
        telemetry.addLine(lastErr == null ? header : header + String.format(Locale.US, "%5s%7s", "ERR", "deg"));
        OdometryComparer.P[] poses = {s.board, s.wheel, s.wheelHub, s.wheelAndVote};
        for (int i = 0; i < poses.length; i++) {
            String row = String.format(Locale.US, "%-13s%7.0f%7.0f%5.0f", NAMES[i], poses[i].x, poses[i].y,
                    Math.toDegrees(MathFunctions.angleWrapRad(poses[i].th)));
            int e = ERR_AT[i];
            telemetry.addLine(lastErr == null ? row : row + String.format(Locale.US, "%5.0f%7.2f",
                    Math.hypot(lastErr[e], lastErr[e + 1]), Math.toDegrees(lastErr[e + 2])));
        }
        if (lastErr != null) telemetry.addLine("ERR = " + lastErrKind);

        if (!s.hubValid) telemetry.addLine("! HUB IMU: NO DATA");
        if (!s.fileOk) telemetry.addLine("! CSV FILE FAILED");
        telemetry.update();
    }

    private static String headingRow(String name, double octo, double hub, double pod) {
        return String.format(Locale.US, "%-7s%9.2f%9.2f%9.2f", name,
                Math.toDegrees(octo), Math.toDegrees(hub), Math.toDegrees(pod));
    }
}
