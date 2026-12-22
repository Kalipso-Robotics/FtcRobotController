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
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.PoseHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import com.qualcomm.robotcore.util.ElapsedTime;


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

    // SOTM shot (latched at start): short shooter stabilize, then force-fire at SOTMConfig.SHOT_MAX_WAIT_MS.
    // Off = one boolean check per loop, nothing else.
    private boolean sotmShot = false;
    private boolean fireLogged = false;
    private final ElapsedTime sotmShotTimer = new ElapsedTime();

    private boolean enableLimelightZeroing = false; // TeleOp's auto-rezero toggle sets this; autos never rezero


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

        // Fixed shooter RPS (pass / data collection): no distance to go by, so the intake runs at IntakeConfig.FEED_RPS.
        generateBasicAction(shooterRun, stopper, intake, turretAutoAlign, new IntakeRun(intake, IntakeConfig.FEED_RPS));
    }

    public ShootAllAction(Turret turret, Stopper stopper, Intake intake, Shooter shooter, ShooterRun shooterRun, TurretAutoAlign turretAutoAlign) {
        this.stopper = stopper;
        this.intake = intake;
        this.shooter = shooter;
        this.shooterRun = shooterRun;
        this.turretAutoAlign = turretAutoAlign;
        this.turret = turret;

        shooterRunMode = SHOOT_USING_CURRENT_POINT;

        // Intake RPS from the distance to the shooter's goal (Intake.getIntakeRPSPrediction); FEED_RPS if there is no goal.
        IntakeRun intakeRun = shooterRun.getTargetPoint() != null
                ? new IntakeRun(intake, shooterRun.getTargetPoint())
                : new IntakeRun(intake, IntakeConfig.FEED_RPS);
        generateBasicAction(shooterRun, stopper, intake, turretAutoAlign, intakeRun);

        KLog.d("Intake Target RPS", () -> String.format("%.2f", this.intakeRun.getTargetRPS()));
    }

    /**
     * Picks the Hive Cell this shot aims at (ShooterConfig.TARGET_POINT_1 = Cell A, TARGET_POINT_2 = Cell B).
     * When the shot starts, the shared ShooterRun (RPS / hood), the TurretAutoAlign and this shot's IntakeRun all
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

    /** Started = the feed has begun (shooter, turret and intake all ready). */
    public OpenStopperAction getOpenStopper() {
        return openStopper;
    }

    /** The intake never got in tolerance and the shot went on after IntakeConfig.FEED_GATE_TIMEOUT_MS. */
    public boolean intakeTimedOut() {
        return intakeReady.timedOut();
    }

    /** Cancel / abort: IntakeRun keeps the intake spinning until IntakeStop, so stop it here if IntakeStop never ran. */
    @Override
    public void setIsDone(boolean isDone) {
        if (isDone && !this.isDone && !intakeStop.getIsDone()) {
            intakeRun.stop();
        }
        if (isDone && !this.isDone) {
            restoreTurretMode();
        }
        super.setIsDone(isDone);
    }

    public void setShooterReadyTimeoutMs(double ms) {
        shooterReady.setTimeOutMs(ms);
    }

    /**
     * This shot's feed window (stopper open -> close). Default IntakeConfig.shootTimeMS. A shorter window shoots only
     * part of what is loaded (e.g. 2 of 4); the rest stays behind the closed stopper. Call before the action starts.
     */
    public void setShootTimeMs(double ms) {
        shootTimeWait.setWaitTimeMS(ms);
    }



    private void generateBasicAction(ShooterRun shooterRun, Stopper stopper, Intake intake, TurretAutoAlign turretAutoAlign, IntakeRun intakeRun) {

        shooterReady = new ShooterReady(shooterRun);
        shooterReady.setName("shooterReady");
        this.addAction(shooterReady);

        turretReady = new TurretReady(turretAutoAlign);
        turretReady.setName("turretReady");
        this.addAction(turretReady);


        // Spins the intake from the start, against the closed stopper; keeps running through the feed until intakeStop.
        this.intakeRun = intakeRun;
        intakeRun.setName("intakeRun");
        this.addAction(intakeRun);

        // Added after intakeRun so it sees this loop's RPS check. Done when either side is at intakeRun's target RPS.
        intakeReady = new IntakeReady(intakeRun);
        intakeReady.setName("intakeReady");
        this.addAction(intakeReady);

        openStopper = new OpenStopperAction(stopper);
        openStopper.setName("openStopper");
        openStopper.setDependentActions(shooterReady, turretReady, intakeReady);
        this.addAction(openStopper);

        // Same dependencies as openStopper so it starts the same loop the stopper starts opening: the feed time.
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
                if (intakeRun.getIntakeRunMode() == IntakeRunMode.RUN_USING_CURRENT_POINT) {
                    intakeRun.setTargetPoint(targetPoint); // fixed-RPS shots keep FEED_RPS
                }
                KLog.d(TAG, () -> "event=target name=" + getName() + " target=" + targetPoint);
            }
            //Refresh targetRPS
            shooterRun.setShooterRunMode(shooterRunMode);
            shooterRun.update();
            hasStarted = true;
            turretModeBeforeShot = turretAutoAlign.getTurretRunMode();
            stopper.close(); // IntakeRun spins the intake from the start: an open stopper would feed early
            for (IntakeSide side : sidesToRaise) {
                intake.getModule(side).raise();
            }
            if (!enableLimelightZeroing) {
                resetOdometryToPosition.setIsDone(true);
            }
            sotmShot = SOTM.isActive();
            sotmShotTimer.reset();
        }

        if (sotmShot && !openStopper.getHasStarted()) {
            updateSotmShotGates();
        }

        KLog.d(TAG, () -> "event=status shooterReady=" + shooterReady.getIsDone() + " turretReady=" + turretReady.getIsDone()
                + " intakeReady=" + intakeReady.getIsDone() + " stopperOpened=" + openStopper.getHasStarted()
                + " stopperClosed=" + closeStopper.getIsDone() + " intakeStopped=" + intakeStop.getIsDone());
    }

    @Override
    public void afterUpdate() {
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
        if (openStopper.getHasStarted() && !fireLogged) {
            fireLogged = true;
            logFire();
        }
        if (openStopper.getIsDone() && !closeStopper.getIsDone()) {
            if (!SOTM.isActive()) {
                turretAutoAlign.stop(); // hold still while the balls feed
            }
        }
        if (closeStopper.getIsDone()) {
            restoreTurretMode();
        }
    }

    /**
     * One line per shot, when the stopper opens: everything needed to read a miss. leadDeg = SOTM aim minus the
     * static aim (sign = which side it led); realDist vs shotDist = how much it shortened/lengthened the shot.
     */
    private void logFire() {
        SOTM.Solution s = SOTM.usableSolution();
        Position pose = SharedData.getOdometryWheelIMUPosition();
        PoseHistory.Motion m = SharedData.getOdometryWheelIMUMotion((long) SOTMConfig.MOTION_FIT_WINDOW_MS);
        Point target = turretAutoAlign.getTargetPoint();
        Point pivot = Turret.launcherPoint(pose);
        double staticDeg = Math.toDegrees(Math.atan2(target.getY() - pivot.getY(), target.getX() - pivot.getX()));
        double vx = m != null ? m.vx : Double.NaN, vy = m != null ? m.vy : Double.NaN;
        // Robot velocity split relative to the goal line: radial (+ = toward goal) and sideways (+ = to the left looking at goal).
        double ux = Math.cos(Math.toRadians(staticDeg)), uy = Math.sin(Math.toRadians(staticDeg));
        KLog.d("SOTM_Fire", String.format(
                "event=fire sotmShot=%b sotmNow=%b K=%.2f adjustRPS=%b waitedMs=%.0f poseX=%.0f poseY=%.0f headingDeg=%.1f"
                        + " vx=%.2f vy=%.2f vTowardGoal=%.2f vLeft=%.2f realDist=%.0f shotDist=%.0f leadMs=%.0f"
                        + " staticDeg=%.2f sotmAimDeg=%.2f leadDeg=%.2f turretDeltaDeg=%.2f turretWithinRange=%b"
                        + " targetRps=%.2f rps=%.2f",
                sotmShot, s != null, SOTMConfig.K, SOTMConfig.adjustShooterRPS, sotmShotTimer.milliseconds(),
                pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()),
                vx, vy, vx * ux + vy * uy, -vx * uy + vy * ux, pivot.distanceTo(target),
                s != null ? s.shotDistanceMM : Double.NaN, s != null ? s.flightTimeMS : Double.NaN,
                staticDeg, s != null ? Math.toDegrees(s.aimHeadingRad) : Double.NaN,
                s != null ? Math.toDegrees(MathFunctions.angleWrapRad(s.aimHeadingRad - Math.toRadians(staticDeg))) : Double.NaN,
                turretAutoAlign.getDeltaAngleDeg(), turretAutoAlign.isWithinRange(),
                shooterRun.getTargetRPS(), shooter.getRPS()));
    }

    /** SOTM shot: shooter ready after SHOT_STABILIZE_MS in tolerance; any gate still waiting at SHOT_MAX_WAIT_MS is forced. */
    private void updateSotmShotGates() {
        if (!shooterReady.getIsDone() && shooterRun.getInRangeMs() >= SOTMConfig.SHOT_STABILIZE_MS) {
            shooterReady.setIsDone(true);
        }
        double waitedMs = sotmShotTimer.milliseconds();
        if (waitedMs < SOTMConfig.SHOT_MAX_WAIT_MS
                || (shooterReady.getIsDone() && turretReady.getIsDone() && intakeReady.getIsDone())) {
            return;
        }
        KLog.d(TAG, () -> String.format("event=sotmForce waitedMs=%.0f shooterReady=%b turretReady=%b intakeReady=%b rpsErr=%.2f turretDeltaDeg=%.2f",
                waitedMs, shooterReady.getIsDone(), turretReady.getIsDone(), intakeReady.getIsDone(),
                shooterRun.getTargetRPS() - shooter.getRPS(), turretAutoAlign.getDeltaAngleDeg()));
        shooterReady.setIsDone(true);
        turretReady.setIsDone(true);
        intakeReady.setIsDone(true);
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
