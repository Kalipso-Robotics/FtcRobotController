package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import android.os.Process;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ThreadConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.beambreak.BallCountAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive.AdaptivePurePursuitAction;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Base class for TeleOp modes that handles common initialization and action management
 */
public abstract class KOpMode extends LinearOpMode {

    protected OpModeUtilities opModeUtilities;
    protected ExecutorService odoExecutorService;
    protected ExecutorService aprilTagExecutorService;
    protected ExecutorService sotmExecutorService;
    /** true = the SOTM thread updates turretAutoAlignTeleOp and shooterRun, so updateActions() leaves them alone. */
    protected boolean aimOnSotmThread = false;
    protected ExecutorService ballCountExecutorService;
    protected KGamePad kGamePad1;
    protected KGamePad kGamePad2;
    protected AllianceColor allianceColor = AllianceColor.RED; //defaults to red
    protected Action lastIntakeAction = null;
    protected Action lastMoveAction = null;
    protected Action lastShooterAction = null;
    protected Action lastStopperAction = null;
    protected Action lastZeroAction = null;
    protected TurretAutoAlign turretAutoAlignTeleOp = null;
    protected ShooterRun shooterRun = null;
    protected AprilTagDetectionAction aprilTagDetectionAction = null;     // sees the tags
    protected HiveStateDetectionAction hiveStateDetectionAction = null;   // tags -> Hive state + position fix on SharedData
    protected ResetOdometryToLimelight resetOdometryToPosition = null;
    protected BallCountAction ballCountAction = null; // null until startBallCount()


    /**
     * Initialize hardware and utilities before waitForStart()
     * This is called automatically - override to add custom initialization after calling super.initializeRobot()
     */
    protected void initializeRobot() {
        Process.setThreadPriority(ThreadConfig.MAIN_LOOP_PRIORITY);
        // Statics survive between OpMode runs, so drop any AdaptivePurePursuitActions left over
        // from a previous run before this run registers its own.
        AdaptivePurePursuitAction.clearInstanceRegistry();
        // Same for the goal state: the up Cell from an earlier auto may be stale.
        SharedData.resetHiveState();

        KLog.resetDebug(); // a test that turned logging on must not leave it on for the next OpMode
        initializeRobotConfig();
        opModeUtilities = new OpModeUtilities(hardwareMap, this, telemetry);

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        opModeUtilities.setAllHubs(allHubs);

        odoExecutorService = Executors.newSingleThreadExecutor();
        aprilTagExecutorService = Executors.newSingleThreadExecutor();
        sotmExecutorService = Executors.newSingleThreadExecutor();
        ballCountExecutorService = Executors.newSingleThreadExecutor();

        kGamePad1 = new KGamePad(gamepad1);
        kGamePad2 = new KGamePad(gamepad2);
    }

    protected void initializeRobotConfig() {
    }

    /** A line only while both shooter encoders are dead; the caller sends the telemetry. */
    protected void addShooterEncoderTelemetry() {
        if (shooterRun != null && shooterRun.getShooter().hasNoEncoderSignal()) {
            telemetry.addLine(String.format(java.util.Locale.US,
                    "!! BOTH SHOOTER ENCODERS: NO SIGNAL !! Backup shot: %.1f RPS, hood %.3f. Shoot from about %.0f mm",
                    shooterRun.getTargetRPS(), shooterRun.getTargetHoodPosition(), ShooterInterpolationConfig.NO_ENCODER_DISTANCE_MM));
        }
    }

    /** Goal state the Limelight tracks (up Cell, tipping) as telemetry lines; the caller sends the telemetry. */
    protected void addGoalStateTelemetry() {
        addShooterEncoderTelemetry(); // here, so every auto shows it
        if (aprilTagDetectionAction == null) {
            telemetry.addLine("Goal state: Limelight off");
            return;
        }
        double ageMs = SharedData.getHiveUpCellAgeMs();
        String read = Double.isInfinite(ageMs) ? "never read" : String.format(java.util.Locale.US, "read %.1fs ago", ageMs / 1000);
        telemetry.addData("Up CELL ", SharedData.getHiveUpCell() + " (" + SharedData.getHiveUpCellSource() + ", " + read + ")");
        telemetry.addData("Hive tipping ", SharedData.isHiveTipping());
    }

    /** Starts the Limelight on its own thread (hive state, tipping, re-zero fixes). Call after the turret exists; cleanupRobot() stops it. */
    protected void startAprilTagDetection(Turret turret) {
        aprilTagDetectionAction = new AprilTagDetectionAction(opModeUtilities, allianceColor);
        hiveStateDetectionAction = new HiveStateDetectionAction(aprilTagDetectionAction, turret, allianceColor);
        OpModeUtilities.runAprilTagExecutorService(aprilTagExecutorService, aprilTagDetectionAction, hiveStateDetectionAction);
    }

    /**
     * Counts the balls held from here on (intake, reverse and shots, see BallCountAction) on its own thread; read it with
     * intake.getBallCount(). Goes on from the last OpMode's count if that is recent. cleanupRobot() stops it.
     */
    protected void startBallCount(Intake intake, Stopper stopper) {
        ballCountAction = new BallCountAction(opModeUtilities, intake, stopper);
        OpModeUtilities.runBallCountExecutorService(ballCountExecutorService, ballCountAction);
    }

    /** Same, starting from a known count (auto: the preload). */
    protected void startBallCount(Intake intake, Stopper stopper, int startCount) {
        ballCountAction = new BallCountAction(opModeUtilities, intake, stopper, startCount);
        OpModeUtilities.runBallCountExecutorService(ballCountExecutorService, ballCountAction);
    }

    /**
     * Drop-in replacement for waitForStart() that also drives AdaptivePurePursuitAction path
     * planning (inject/smooth/distance/velocity profile) while idling on START. Every
     * AdaptivePurePursuitAction constructed in this OpMode is picked up automatically, so
     * nothing needs to be listed here; if the OpMode builds none, this behaves like
     * waitForStart(). Build the actions and add their points BEFORE calling this.
     */
    protected void waitForStartPrecomputingPaths() {
        while (!isStarted() && !isStopRequested()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            initLoop();
            telemetry.addLine(AdaptivePurePursuitAction.precomputeStatus()); // first line: says whether it is safe to press START
            addOdometryTelemetry();
            telemetry.update();
            idle();
        }
    }

    /** Live odometry pose as a telemetry line, so a wrong start pose or a bumped robot shows before START; the caller sends the telemetry. */
    protected void addOdometryTelemetry() {
        telemetry.addData("Odometry ", SharedData.getOdometryWheelIMUPosition().toCompactString());
    }

    /** Runs every loop of waitForStartPrecomputingPaths(), before START. Override for init-time work (e.g. turret aim). */
    protected void initLoop() {
    }

    /**
     * Cleanup after opMode ends
     * Override this method to add custom cleanup after calling super.cleanupRobot()
     */
    protected void cleanupRobot() {
        try {
            KLog.d("CleanupRobot", () -> "Executor service shutdown started. Executor Service: " + odoExecutorService);
            OpModeUtilities.shutdownExecutorService(odoExecutorService);
            OpModeUtilities.shutdownExecutorService(aprilTagExecutorService);
            OpModeUtilities.shutdownExecutorService(sotmExecutorService);
            OpModeUtilities.shutdownExecutorService(ballCountExecutorService);
            //darren cant digest cheese
        } catch (InterruptedException e) {
            // InterruptedException is expected during shutdown - restore interrupt status
            KLog.d("KOpMode", "Executor service shutdown interrupted (normal during stop)");
        }
    }



    /**
     * Set the last intake action and update it
     * Cancels any previous intake action
     * @param action the new action to set, or null to cancel current action
     */
    protected void setLastIntakeAction(Action action) {
        lastIntakeAction = action;
    }

    /**
     * Set the last move action and update it
     * Cancels any previous move action
     * @param action the new action to set, or null to cancel current action
     */
    protected void setLastMoveAction(Action action) {
        lastMoveAction = action;
    }

    /**
     * Set the last shooter action and update it
     * Cancels any previous shooter action
     * @param action the new action to set, or null to cancel current action
     */
    protected void setLastShooterAction(Action action) {
        lastShooterAction = action;
    }
    protected void setLastStopperAction(Action action) {
        lastStopperAction = action;
    }
    protected void setLastZeroAction(Action action) {
        lastZeroAction = action;
    }

    /**
     * Update all active actions
     * Call this at the end of your loop() method
     * Automatically prevents duplicate updates if the same action is referenced in multiple slots
     */
    protected void updateActions() {
        SharedData.refreshVoltage(opModeUtilities.getHardwareMap());

        if (lastIntakeAction != null) {
            lastIntakeAction.updateCheckDone();
        }

        if (lastMoveAction != null && lastMoveAction != lastIntakeAction) {
            lastMoveAction.updateCheckDone();
        }

        if (lastShooterAction != null && lastShooterAction != lastIntakeAction && lastShooterAction != lastMoveAction) {
            lastShooterAction.updateCheckDone();
        }

        if (lastStopperAction != null && lastStopperAction != lastIntakeAction && lastStopperAction != lastMoveAction && lastStopperAction != lastShooterAction) {
            KLog.d("KOpMode", "lastStopperAction updateCheckDone");
            lastStopperAction.updateCheckDone();
        }

        if (shooterRun != null && !aimOnSotmThread) {
            shooterRun.updateCheckDone();
        }

        if (lastZeroAction != null) {
            lastZeroAction.updateCheckDone();
        }

        if (resetOdometryToPosition != null) {
            resetOdometryToPosition.updateCheckDone();
        }
        
        if (turretAutoAlignTeleOp != null && !aimOnSotmThread) {
            turretAutoAlignTeleOp.updateCheckDone();
        }


    }


    /**
     * Check if gamepad drive joystick is at zero position
     * @return true if all drive joystick inputs are zero
     */
    protected boolean isGamePadDriveJoystickZero() {
        return gamepad1.left_stick_y == 0 && gamepad1.right_stick_x == 0 && gamepad1.left_stick_x == 0;
    }

    /**
     * Check if gamepad drive joystick is being used
     * @return true if any drive joystick input is non-zero
     */
    protected boolean isDriving() {
        return !isGamePadDriveJoystickZero();
    }

    protected boolean isPending(Action action) {
        return (action != null && !action.getIsDone());
    }

}
