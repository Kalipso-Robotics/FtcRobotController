package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode.SHOOT_USING_CURRENT_POINT;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode.SHOOT_USING_TARGET_RPS_HOOD;

import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeReady;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper.CloseStopperAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper.OpenStopperAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretReady;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;


public class ShootAllAction extends KActionSet {
    public static final String TAG = "Shooting_ShootAction";

    private final Turret turret;
    private final Stopper stopper;
    private final Intake intake;
    private final Shooter shooter;
    private final ShooterRun shooterRun;
    private final TurretAutoAlign turretAutoAlign;

    private ShooterReady shooterReady;
    private ShooterRunMode shooterRunMode;

    private TurretReady turretReady;

    private IntakeRun intakeRun;
    private IntakeReady intakeReady;
    private boolean intakeNeverReady = false;

    private OpenStopperAction openStopper;
    private WaitAction shootTimeWait;
    private CloseStopperAction closeStopper;
    private IntakeStop intakeStop;

    private ResetOdometryToLimelight resetOdometryToPosition;

    // Turret mode and target when the shot started: the turret is stopped during the feed (and aimed at this shot's
    // target) and put back to both once the stopper closes (or the shot is cancelled), so callers that never turn it
    // back on (autos) keep aiming, at what they aimed at before (null = SharedData.getTargetPoint(), the near Cell).
    private TurretRunMode turretModeBeforeShot = null;
    private Point turretTargetBeforeShot = null;
    private boolean turretRestored = false;

    // Hive Cell this shot aims at (e.g. ShooterConfig.TARGET_POINT_1 = Cell A, TARGET_POINT_2 = Cell B); null = leave
    // the shooter's / turret's targets as they are.
    private Point targetPoint = null;

    // Intake sides to raise when this shot starts; empty = leave the intake where it is.
    private IntakeSide[] sidesToRaise = {};

    public void setEnableLimelightZeroing(boolean enableLimelightZeroing) {
        this.enableLimelightZeroing = enableLimelightZeroing;
    }

    // SOTM shot: the stopper opens right away, no wait for shooter or turret (both keep tracking).
    private boolean sotmShot = false;
    private boolean fireLogged = false;
    private boolean lockTurret = false; // see setLockTurret
    private static final double FEED_LOG_MS = 50;
    private double lastFeedLogMs = 0;
    private final ElapsedTime sotmShotTimer = new ElapsedTime();

    // For the shot log only. The number goes on from auto into TeleOp, until the app restarts.
    private static int shotsStarted = 0;
    private int shotNumber = 0; // 0 = not started
    private boolean endLogged = false;
    private int ballsAtStart = 0;
    private double firedAtMs = 0, rpsMin = Double.NaN, rpsMax = Double.NaN, worstRpsBelow = 0, worstTurretDeg = 0;
    // ms from the start of the shot until each was first in tolerance, NaN = not (yet). See logTolerances.
    private double shooterInTolMs = Double.NaN, shooterReadyMs = Double.NaN, turretReadyMs = Double.NaN, bothReadyMs = Double.NaN;

    private boolean enableLimelightZeroing = false; // TeleOp's TELEOP_AUTO_REZERO_DEFAULT sets this; autos never rezero


    public ShootAllAction(Turret turret, Stopper stopper, Intake intake, Shooter shooter, ShooterRun shooterRun, TurretAutoAlign turretAutoAlign, double targetRPS, double targetHoodPos) {
        this.stopper = stopper;
        this.intake = intake;
        this.shooter = shooter;
        this.shooterRun = shooterRun;
        this.turretAutoAlign = turretAutoAlign;
        this.turret = turret;

        shooterRunMode = SHOOT_USING_TARGET_RPS_HOOD;
        shooterRun.setTargetRPS(targetRPS);
        shooterRun.setTargetHoodPosition(targetHoodPos);

        generateBasicAction(shooterRun, stopper, intake, turretAutoAlign);
    }

    public ShootAllAction(Turret turret, Stopper stopper, Intake intake, Shooter shooter, ShooterRun shooterRun, TurretAutoAlign turretAutoAlign) {
        this.stopper = stopper;
        this.intake = intake;
        this.shooter = shooter;
        this.shooterRun = shooterRun;
        this.turretAutoAlign = turretAutoAlign;
        this.turret = turret;

        shooterRunMode = SHOOT_USING_CURRENT_POINT;

        generateBasicAction(shooterRun, stopper, intake, turretAutoAlign);
    }

    /**
     * Picks the Hive Cell this shot aims at (ShooterConfig.TARGET_POINT_1 = Cell A, TARGET_POINT_2 = Cell B).
     * When the shot starts, the shared ShooterRun (RPS / hood) and the TurretAutoAlign both
     * switch to it. After the shot the ShooterRun keeps it, but the turret goes back to the target it had before
     * (usually null = follow SharedData.getTargetPoint(), the Cell on the robot's end), so the camera on it looks at
     * the near Cell again for the next Hive check.
     * Not set (null) = the shooter keeps its own target and the turret keeps whatever it was following.
     */
    public void setTargetPoint(Point targetPoint) {
        this.targetPoint = targetPoint;
    }

    public Point getTargetPoint() {
        return targetPoint;
    }

    /**
     * Raises these intake sides when the shot starts, so no extra balls roll in. The shot does not wait for them.
     * The next IntakeFullAction lowers them again.
     * Raising BACK while the Flower arm is down raises the arm first (the OpMode loop must call intake.update()),
     * so use only FRONT when shooting from inside a Flower.
     */
    public void setRaiseIntake(IntakeSide... sides) {
        this.sidesToRaise = sides;
    }

    public ShooterRun getShooterRun() {
        return shooterRun;
    }

    public ShooterReady getShooterReady() {
        return shooterReady;
    }

    public IntakeRun getIntakeRun() {
        return intakeRun;
    }

    public IntakeReady getIntakeReady() {
        return intakeReady;
    }

    /** Started = shooter and turret are ready and the stopper is opening; the intake starts once it is open. */
    public OpenStopperAction getOpenStopper() {
        return openStopper;
    }

    /** Done = the feed is over and the stopper starts to close. The shot itself is done once the stopper is closed. */
    public WaitAction getFeedTime() {
        return shootTimeWait;
    }

    /** The intake never got in tolerance during the feed (or took longer than IntakeConfig.FEED_GATE_TIMEOUT_MS). */
    public boolean intakeTimedOut() {
        return intakeReady.timedOut() || intakeNeverReady;
    }

    /** Cancel / abort: IntakeRun keeps the intake spinning until IntakeStop, so stop it here if IntakeStop never ran. Same for the stopper: never left open. */
    @Override
    public void setIsDone(boolean isDone) {
        if (isDone && !this.isDone && !intakeStop.getIsDone()) {
            intakeRun.stop();
        }
        if (isDone && !this.isDone && !closeStopper.getIsDone()) {
            stopper.close();
        }
        if (isDone && !this.isDone) {
            logShotEnd(!closeStopper.getIsDone());
            shooter.setFeedBoost(0);
            restoreTurretMode();
        }
        super.setIsDone(isDone);
    }

    /**
     * Cancel like setIsDone(true), but leave the turret in STOP: setIsDone aims it again at once, while the stopper is
     * still closing, and a ball on its way out would be sprayed. The caller turns the turret back on.
     */
    public void abortWithTurretStopped() {
        turretAutoAlign.stop();
        turretRestored = true;
        setIsDone(true);
    }

    /**
     * For auto fire: the turret is locked from the moment the stopper starts to open until it is closed, also while SOTM is on, and the
     * shot waits for shooter and turret as long as it takes (no firing on a timeout). Call before the action starts.
     */
    public void setLockTurret() {
        lockTurret = true;
        shooterReady.setTimeOutMs(Double.MAX_VALUE);
        turretReady.setTimeOutMs(Double.MAX_VALUE);
    }

    /** Driver's SOTM shot in TeleOp: fire right away even if there is no fresh SOTM solution at this moment. Autos must not call it. */
    public void setMovingShot() {
        sotmShot = true;
    }

    public void setShooterReadyTimeoutMs(double ms) {
        shooterReady.setTimeOutMs(ms);
    }

    public void setTurretReadyTimeoutMs(double ms) {
        turretReady.setTimeOutMs(ms);
    }

    /**
     * This shot's feed window (stopper open -> close). Default IntakeConfig.shootTimeMS. A shorter window shoots only
     * part of what is loaded (e.g. 2 of 4); the rest stays behind the closed stopper. Call before the action starts.
     */
    public void setShootTimeMs(double ms) {
        shootTimeWait.setWaitTimeMS(ms);
    }



    private void generateBasicAction(ShooterRun shooterRun, Stopper stopper, Intake intake, TurretAutoAlign turretAutoAlign) {

        shooterReady = new ShooterReady(shooterRun);
        shooterReady.setName("shooterReady");
        this.addAction(shooterReady);

        turretReady = new TurretReady(turretAutoAlign);
        turretReady.setName("turretReady");
        this.addAction(turretReady);

        openStopper = new OpenStopperAction(stopper);
        openStopper.setName("openStopper");
        openStopper.setDependentActions(shooterReady, turretReady);
        this.addAction(openStopper);

        // The intake stays off (stopped in beforeUpdate) until the stopper is open, then feeds.
        // Same feed at every distance: SHOT_FEED_POWER, open loop (FEED_RPS is only held when that power is 0).
        intakeRun = new IntakeRun(intake, IntakeConfig.FEED_RPS);
        intakeRun.setName("intakeRun");
        intakeRun.setPower(IntakeConfig.SHOT_FEED_POWER);
        intakeRun.setDependentActions(openStopper);
        this.addAction(intakeRun);

        // Only watches whether the feed reached its RPS (intakeTimedOut); nothing waits for it. Added after intakeRun so
        // it sees this loop's RPS check. afterUpdate ends it with the feed.
        intakeReady = new IntakeReady(intakeRun);
        intakeReady.setName("intakeReady");
        intakeReady.setDependentActions(openStopper);
        this.addAction(intakeReady);

        // The feed time: starts with the intake, once the stopper is open.
        shootTimeWait = new WaitAction(IntakeConfig.shootTimeMS);
        shootTimeWait.setName("shootTimeWait");
        shootTimeWait.setDependentActions(openStopper);
        this.addAction(shootTimeWait);

        closeStopper = new CloseStopperAction(stopper);
        closeStopper.setName("closeStopper");
        closeStopper.setDependentActions(shootTimeWait);
        this.addAction(closeStopper);

        intakeStop = new IntakeStop(intakeRun);
        intakeStop.setName("intakeStop");
        intakeStop.setDependentActions(shootTimeWait);
        this.addAction(intakeStop);

        // Re-zero x/y to the Limelight once the balls are gone (turret still). Off unless TeleOp turns it on; autos never do.
        resetOdometryToPosition = new ResetOdometryToLimelight(turret, AprilTagConfig.REZERO_HEADING_AFTER_SHOT, "shootAll");
        resetOdometryToPosition.setName("resetOdometryToPosition");
        resetOdometryToPosition.setDependentActions(closeStopper, intakeStop);
        this.addAction(resetOdometryToPosition);
    }

    @Override
    public void beforeUpdate() {
        if (isDone) {
            return;
        }
        if (!hasStarted) {
            turretTargetBeforeShot = turretAutoAlign.getFixedTargetPoint();
            if (targetPoint != null) {
                shooterRun.setTargetPoint(targetPoint);
                turretAutoAlign.setTargetPoint(targetPoint);
                KLog.d(TAG, () -> "event=target name=" + getName() + " target=" + targetPoint);
            }
            //Refresh targetRPS
            shooterRun.setShooterRunMode(shooterRunMode);
            shooterRun.update();
            hasStarted = true;
            turretModeBeforeShot = turretAutoAlign.getTurretRunMode();
            stopper.close(); // stays shut until shooter and turret are ready
            intake.stop(); // off until the stopper is open, so end whatever it was doing
            for (IntakeSide side : sidesToRaise) {
                intake.getModule(side).raise();
            }
            if (!enableLimelightZeroing) {
                resetOdometryToPosition.setIsDone(true);
            }
            sotmShotTimer.reset();
            shotNumber = ++shotsStarted;
            ballsAtStart = SharedData.getBallCount();
            logShot("Shot_Start", "start");
        }

        // Checked until the stopper opens, so one stale solution at the LB press does not bring the waits back.
        if (!lockTurret && !openStopper.getHasStarted() && (sotmShot || SOTM.isActive())) {
            sotmShot = true;
            turretReady.setIsDone(true);
            shooterReady.setIsDone(true);
        }

        KLog.d(TAG, () -> "event=status shooterReady=" + shooterReady.getIsDone() + " turretReady=" + turretReady.getIsDone()
                + " intakeReady=" + intakeReady.getIsDone() + " stopperOpened=" + openStopper.getHasStarted()
                + " stopperClosed=" + closeStopper.getIsDone() + " intakeStopped=" + intakeStop.getIsDone());
    }

    @Override
    public void afterUpdate() {
        logTolerances(); // before the turret is stopped for the feed
        // Once only: setShooterRunMode also runs update(), so calling it every loop doubles the shooter update.
        if (closeStopper.getIsDone() && shooterRun.getShooterRunMode() != SHOOT_USING_CURRENT_POINT) {
//            double maintainRPSValue = shooterRun.getTargetRPS() * 0.925;
//            shooterRun.setTargetRPS(maintainRPSValue);
            shooterRun.setShooterRunMode(SHOOT_USING_CURRENT_POINT);
            //KLog.d("ShooterRun", "Maintaining " + maintainRPSValue + " RPS after Running ShootAllAction");
        }
        KLog.d(TAG, () -> String.format("event=update stopperOpen=%s turretDeltaDeg=%.2f turretWithinRange=%s deltaRps=%.2f",
                (openStopper.getIsDone()),
                (turretAutoAlign.getDeltaAngleDeg()),
                (turretAutoAlign.isWithinRange()),
                (shooterRun.getTargetRPS() - shooter.getRPS())));
        shooter.setFeedBoost(openStopper.getHasStarted() && !closeStopper.getIsDone() ? ShooterConfig.FEED_BOOST_RPS : 0);
        if (openStopper.getHasStarted() && !fireLogged) {
            fireLogged = true;
            firedAtMs = lastFeedLogMs = sotmShotTimer.milliseconds();
            logShot("SOTM_Fire", "fire");
        }
        if (openStopper.getHasStarted() && !closeStopper.getIsDone()) {
            double rps = shooter.getRPS();
            rpsMin = Double.isNaN(rpsMin) ? rps : Math.min(rpsMin, rps);
            rpsMax = Double.isNaN(rpsMax) ? rps : Math.max(rpsMax, rps);
            worstRpsBelow = Math.max(worstRpsBelow, shooterRun.getTargetRPS() - rps);
            worstTurretDeg = Math.max(worstTurretDeg, Math.abs(turretAutoAlign.getDeltaAngleDeg()));
            if (sotmShotTimer.milliseconds() - lastFeedLogMs >= FEED_LOG_MS) {
                lastFeedLogMs = sotmShotTimer.milliseconds();
                logShot("SOTM_Feed", "feed"); // the balls leave over the whole feed, not only at its start
            }
        }
        if (closeStopper.getIsDone()) logShotEnd(false);
        if (shootTimeWait.getIsDone() && !intakeReady.getIsDone()) {
            intakeNeverReady = true;
            intakeReady.setIsDone(true); // the feed is over: don't hold the shot open for it
        }
        if (lockTurret && openStopper.getHasStarted() && !closeStopper.getIsDone()) {
            turretAutoAlign.stop();
        } else if (openStopper.getIsDone() && !closeStopper.getIsDone()) {
            if (!sotmShot) { // not isActive(): one stale solution would freeze the turret for the rest of the feed
                turretAutoAlign.stop(); // hold still while the balls feed
            }
        }
        if (closeStopper.getIsDone()) {
            restoreTurretMode();
        }
    }

    /**
     * How long the shooter and turret take from the start of the shot, one Shot_Tolerance line the first time each is there:
     * shooterInTol (RPS in tolerance), shooterReady (and held for timeToStabilize), turretReady, bothReady (at the same moment).
     * Measured here, not in ShooterReady / TurretReady: a SOTM shot skips those. The turret has no encoder, so its time is
     * the servo's estimated travel.
     */
    private void logTolerances() {
        if (shotNumber == 0 || closeStopper.getIsDone()) return;
        boolean shooterOk = shooterRun.isWithinRange(), turretOk = turretAutoAlign.isAimedAtTarget();
        shooterInTolMs = firstMs(shooterInTolMs, shooterOk || shooterRun.isAtTargetRPS(), "shooterInTol");
        shooterReadyMs = firstMs(shooterReadyMs, shooterOk, "shooterReady");
        turretReadyMs = firstMs(turretReadyMs, turretOk, "turretReady");
        bothReadyMs = firstMs(bothReadyMs, shooterOk && turretOk, "bothReady");
    }

    private double firstMs(double already, boolean inTolerance, String what) {
        if (!inTolerance || !Double.isNaN(already)) return already;
        double ms = sotmShotTimer.milliseconds();
        KLog.d("Shot_Tolerance", () -> String.format(Locale.US,
                "event=%s shotNum=%d ms=%.0f predictMs=%.0f sotmShot=%b fired=%b targetRps=%.2f rps=%.2f turretDeltaDeg=%.2f",
                what, shotNumber, ms, predictMs(), sotmShot, fireLogged, shooterRun.getTargetRPS(), shooter.getRPS(), turretAutoAlign.getDeltaAngleDeg()));
        return ms;
    }

    /** How far ahead the aim looks right now, 0 = prediction off. */
    private static double predictMs() {
        return SharedData.getPredictedPosition() != null ? OdometryConfig.PREDICTION_MS : 0;
    }

    String toleranceTimes() {
        return String.format(Locale.US, " shooterInTolMs=%.0f shooterReadyMs=%.0f turretReadyMs=%.0f bothReadyMs=%.0f",
                shooterInTolMs, shooterReadyMs, turretReadyMs, bothReadyMs);
    }

    /**
     * Everything needed to read a miss, for every shot in auto and TeleOp. Lines of one shot have the same shotNum:
     * start (asked for), fire (stopper opens), feed (every FEED_LOG_MS while the balls leave), then end or aborted.
     * What the fields mean: docs/shoot-on-the-move.md.
     */
    private void logShot(String tag, String event) {
        if (!KLog.isDebug()) return;
        try {
            KLog.d(tag, shotLine(event));
            KLog.d("Shot_Detail", detailLine(event.split(" ")[0]));
        } catch (RuntimeException e) {
            KLog.e(TAG, "event=shotLogFailed", e); // a log line must never stop a shot
        }
    }

    String shotLine(String event) {
        SOTM.Solution s = SOTM.usableSolution();
        Position pose = SharedData.getOdometryWheelIMUPosition();
        PositionHistory.Motion m = SharedData.getShotMotion();
        Point target = turretAutoAlign.getTargetPoint();
        Point pivot = Turret.launcherPoint(pose);
        double staticDeg = Math.toDegrees(Math.atan2(target.getY() - pivot.getY(), target.getX() - pivot.getX()));
        double vx = m != null ? m.vx : Double.NaN, vy = m != null ? m.vy : Double.NaN;
        // Robot velocity split relative to the goal line: radial (+ = toward goal) and sideways (+ = to the right looking at goal: +y is right of +x here).
        double ux = Math.cos(Math.toRadians(staticDeg)), uy = Math.sin(Math.toRadians(staticDeg));
        String line = String.format(Locale.US,
                "event=" + event + " shot=" + getName() + " sotmShot=%b sotmNow=%b K=%.2f kFlywheel=%.2f waitedMs=%.0f poseX=%.0f poseY=%.0f headingDeg=%.1f"
                        + " vx=%.2f vy=%.2f vTowardGoal=%.2f vRight=%.2f realDist=%.0f shotDist=%.0f leadMs=%.0f"
                        + " staticDeg=%.2f sotmAimDeg=%.2f leadDeg=%.2f turretDeltaDeg=%.2f turretWithinRange=%b"
                        + " targetRps=%.2f rps=%.2f hood=%.3f omegaDegS=%.0f volts=%.2f",
                sotmShot, s != null, SOTMConfig.K, SOTMConfig.K_FLYWHEEL, sotmShotTimer.milliseconds(),
                pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()),
                vx, vy, vx * ux + vy * uy, -vx * uy + vy * ux, pivot.distanceTo(target),
                s != null ? s.shotDistanceMM : Double.NaN, s != null ? s.flightTimeMS : Double.NaN,
                staticDeg, s != null ? Math.toDegrees(s.aimHeadingRad) : Double.NaN,
                s != null ? Math.toDegrees(MathFunctions.angleWrapRad(s.aimHeadingRad - Math.toRadians(staticDeg))) : Double.NaN,
                turretAutoAlign.getDeltaAngleDeg(), turretAutoAlign.isWithinRange(),
                shooterRun.getTargetRPS(), shooter.getRPS(), shooterRun.getTargetHoodPosition(),
                m != null ? Math.toDegrees(m.omega) * 1000 : Double.NaN, SharedData.getVoltage());

        Turret t = turretAutoAlign.getTurret();
        KMotor flywheel = shooter.getShooterMotor();
        String cell = target.distanceTo(ShooterConfig.TARGET_POINT_1) < 1 ? "A" : target.distanceTo(ShooterConfig.TARGET_POINT_2) < 1 ? "B" : "other";
        double[] cameraOffset = SharedData.getLimelightOffset();
        BeamBreakData balls = SharedData.getBeamBreakData();
        Position aimPose = SharedData.getAimPosition(); // = pose when prediction is off
        return line + String.format(Locale.US, " predictMs=%.0f aimX=%.0f aimY=%.0f aimHeadingDeg=%.1f",
                predictMs(), aimPose.getX(), aimPose.getY(), Math.toDegrees(aimPose.getTheta()))
                + String.format(Locale.US,
                " shotNum=%d cell=%s targetX=%.0f targetY=%.0f hiveUp=%s hiveSource=%s hiveTipping=%b"
                        + " turretDeg=%.2f turretTargetDeg=%.2f turretMoving=%b turretClamped=%b turretMode=%s trimDeg=%.2f bearingTrimDeg=%.2f"
                        + " lookupDist=%.0f runMode=%s hoodServo=%.4f flywheelPower=%.3f"
                        + " cameraAgeMs=%.0f cameraOffX=%.0f cameraOffY=%.0f cameraOffHeadingDeg=%.2f odoJumps=%d"
                        + " balls=%d ballsReliable=%b shooterTimedOut=%b turretTimedOut=%b intakeFrontRps=%.1f intakeBackRps=%.1f",
                shotNumber, cell, target.getX(), target.getY(), SharedData.getHiveUpCell(), SharedData.getHiveUpCellSource(), SharedData.isHiveTipping(),
                t != null ? t.getAngleDeg() : Double.NaN, Math.toDegrees(turretAutoAlign.getTargetAngleRad()),
                t != null && t.isMoving(), t != null && t.isClamped(), turretAutoAlign.getTurretRunMode(),
                TurretConfig.TURRET_OFFSET_DEG, TurretAutoAlign.bearingTurretOffsetDeg(target, aimPose.toPoint()),
                shooterRun.getDistanceMM(), shooterRun.getShooterRunMode(),
                shooter.getHood() != null ? shooter.getHoodPosition() : Double.NaN, flywheel != null ? flywheel.getLastPower() : Double.NaN,
                SharedData.getLimelightFixAgeMs(), cameraOffset[0], cameraOffset[1], Math.toDegrees(SharedData.getLimelightHeadingOffsetRad()),
                SharedData.getOdometryJumpCount(),
                balls.getCount(), balls.isReliable(), shooterReady.timedOut(), turretReady.timedOut(),
                intake.getModule(IntakeSide.FRONT).getRPS(), intake.getModule(IntakeSide.BACK).getRPS());
    }

    /**
     * To find out if a miss comes from odometry: where this shot points if odometry is right, and if the camera is right.
     * aimErr + = points too far right (looking at the goal), miss = that error in mm at the goal. cam = odometry x/y moved by the last
     * camera offset (check camAgeMs), same heading. NaN = no camera fix yet. Also the raw odometry sensors, to compare between shots.
     * The turret has no encoder: both errors use its estimated angle, so a turret that is really off does not show here.
     */
    String detailLine(String event) {
        Position pose = SharedData.getOdometryWheelIMUPosition();
        Point target = turretAutoAlign.getTargetPoint();
        Turret t = turretAutoAlign.getTurret();
        double trimDeg = TurretConfig.TURRET_OFFSET_DEG + TurretAutoAlign.bearingTurretOffsetDeg(target, SharedData.getAimPosition().toPoint());
        double pointsDeg = Math.toDegrees(pose.getTheta()) + (t != null ? t.getAngleDeg() : Double.NaN) - trimDeg;
        double camAgeMs = SharedData.getLimelightFixAgeMs();
        double[] offset = SharedData.getLimelightOffset();
        boolean hasCam = !Double.isInfinite(camAgeMs);
        Position cam = new Position(hasCam ? pose.getX() + offset[0] : Double.NaN, hasCam ? pose.getY() + offset[1] : Double.NaN, pose.getTheta());
        RawSensors.OctoImu imu = SharedData.getOctoImu();
        RawSensors.PodCounts pods = SharedData.getPodCounts();
        return String.format(Locale.US, "event=%s shot=%s shotNum=%d cell=%s ms=%.0f pointsDeg=%.2f", event, getName(), shotNumber,
                target.distanceTo(ShooterConfig.TARGET_POINT_1) < 1 ? "A" : target.distanceTo(ShooterConfig.TARGET_POINT_2) < 1 ? "B" : "other",
                sotmShotTimer.milliseconds(), pointsDeg)
                + aimFrom("odo", pose, target, pointsDeg) + aimFrom("cam", cam, target, pointsDeg)
                + String.format(Locale.US, " camAgeMs=%.0f", camAgeMs)
                + (imu == null ? " imu=none" : String.format(Locale.US, " imuDeg=%.2f imuRateDegS=%.2f imuValid=%b",
                        -Math.toDegrees(imu.headingRad), -Math.toDegrees(imu.turnRateRadS), imu.valid))
                + (pods == null ? " pods=none" : String.format(Locale.US, " podX=%d podX2=%d podY=%d podValid=%b", pods.x, pods.x2, pods.y, pods.valid));
    }

    /** Distance and aim error to the target if the robot really is at pose. */
    static String aimFrom(String name, Position pose, Point target, double pointsDeg) {
        Point pivot = Turret.launcherPoint(pose);
        double dist = pivot.distanceTo(target);
        double errDeg = Math.toDegrees(MathFunctions.angleWrapRad(Math.toRadians(pointsDeg)
                - Math.atan2(target.getY() - pivot.getY(), target.getX() - pivot.getX())));
        return String.format(Locale.US, " %sX=%.1f %sY=%.1f %sDist=%.0f %sAimErrDeg=%.2f %sMissMm=%.0f",
                name, pose.getX(), name, pose.getY(), name, dist, name, errDeg, name, dist * Math.sin(Math.toRadians(errDeg)));
    }

    /** One line when the shot is over: how the flywheel and turret did while the balls left. aborted = cancelled before the stopper closed again. */
    private void logShotEnd(boolean aborted) {
        if (endLogged || shotNumber == 0) return;
        endLogged = true;
        logShot("Shot_End", (aborted ? "aborted" : "end") + String.format(Locale.US,
                " fired=%b feedMs=%.0f rpsMin=%.2f rpsMax=%.2f worstRpsBelow=%.2f worstTurretDeg=%.2f ballsAtStart=%d",
                fireLogged, fireLogged ? sotmShotTimer.milliseconds() - firedAtMs : 0, rpsMin, rpsMax, worstRpsBelow, worstTurretDeg, ballsAtStart) + toleranceTimes());
    }

    /**
     * Once per shot: put the turret back in the mode it had before the shot (stop() above left it in STOP) and, if
     * this shot picked its own target, back on the target it had before.
     */
    private void restoreTurretMode() {
        if (turretRestored || turretModeBeforeShot == null) {
            return;
        }
        turretRestored = true;
        if (targetPoint != null) {
            turretAutoAlign.setTargetPoint(turretTargetBeforeShot);
        }
        turretAutoAlign.setTurretRunMode(turretModeBeforeShot);
        KLog.d(TAG, () -> "event=turretRestored mode=" + turretModeBeforeShot
                + " target=" + (turretTargetBeforeShot == null ? "nearCell" : turretTargetBeforeShot));
    }

    public void setTurretReady(boolean isDone) {
        turretReady.setIsDone(isDone);
    }



}
