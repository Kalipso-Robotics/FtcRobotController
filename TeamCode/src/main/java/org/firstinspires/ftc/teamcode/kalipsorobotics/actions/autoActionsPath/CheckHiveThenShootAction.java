package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveCheck;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;

/**
 * One shot that first checks the Hive:
 *   1. drive the toLook waypoints (none = look from where the robot is) and look at the near Cell; the turret
 *      (and the camera on it) points at it;
 *   2. HiveCheck.decide: near Cell up -> shoot it;
 *      far Cell up / near Cell down / swinging away from us -> drive the cross waypoints to the far side, wait out
 *      any swing, then shoot the far Cell (whatever the second look says).
 * Where it shoots: on the Cell A side, right where it looked (the garden check spot). On the Cell B side, from the
 * B wall spot, unless it looked in place (then right there).
 *
 * The waypoints come from the OpMode (ShootSecondCheckAuto, tune them there). Every path is built in the
 * constructor, so they all plan during init. getNearEndPose / getFarEndPose say where the robot ends, so the next
 * move can be built from both (PickBySideAction).
 */
public class CheckHiveThenShootAction extends Action {
    public static final String TAG = "Auto_HiveCheck";

    // B wall spot (x; y follows from the heading): the start pose, where the preload is shot.
    public static final double WALL_SPOT_B_X = 784;
    /** Gap between the robot and the wall at the wall spot. 12.5 = the start pose (784, 181) at heading 0. */
    public static final double WALL_GAP_MM = 12.5;

    /**
     * What the robot last worked out about the Hive, shared by every check in one auto. The camera's own last
     * reading wins when it is newer (the Hive can tip while we are away intaking).
     */
    public static final class HiveMemory {
        private Cell up;
        private long upNanos;

        public HiveMemory(Cell assumedUpAtStart) {
            set(assumedUpAtStart);
        }

        public Cell lastUp() {
            Cell seen = SharedData.getHiveUpCell();
            double ourAgeMs = (System.nanoTime() - upNanos) / 1e6;
            return seen != null && SharedData.getHiveUpCellAgeMs() < ourAgeMs ? seen : up;
        }

        void set(Cell cell) {
            up = cell;
            upNanos = System.nanoTime();
        }
    }

    private enum State { DRIVE_TO_CHECK, LOOK_NEAR, DRIVE_TO_NEAR_WALL, SHOOT_NEAR, CROSS, LOOK_FAR, DRIVE_TO_FAR_WALL, SHOOT_FAR }

    private final Cell nearCell;
    private final Cell farCell;
    private final HiveMemory memory;
    private final Turret turret;
    private final TurretAutoAlign turretAutoAlign;
    private final ShooterRun shooterRun;

    private final IPurePursuitAction toCheck;    // null = look in place
    private final IPurePursuitAction nearToWall; // null = shoot where it looked
    private final IPurePursuitAction cross;
    private final IPurePursuitAction farToWall;  // null = shoot where it looked
    private final ShootAllAction shootNear;
    private final ShootAllAction shootFar;
    private final Position nearEndPose;
    private final Position farEndPose;

    private State state = null;
    private long arrivedNanos;     // the look started (never reset during the look)
    private long lookStartNanos;   // readings older than this do not count (arrival, then every loop of a swing or turret move)
    private long tipStartNanos = -1;
    private Cell upBeforeTip = null;

    /**
     * @param name      also prefixes the inner actions' names in the log
     * @param nearCell  the Cell on the end of the Hive where the trip's intake ends
     * @param startPose where the robot is when this starts (the trip's end), so every path plans during init
     * @param toLook    waypoints to the near look spot; empty = look (and shoot, if the near Cell is up) in place
     * @param cross     waypoints from the near look spot to the far look spot; empty = never cross, shoot the far Cell from the near look spot
     */
    public CheckHiveThenShootAction(String name, Cell nearCell, Position startPose, Position[] toLook, Position[] cross, HiveMemory memory,
                                    DriveTrain driveTrain, Turret turret, Stopper stopper, Intake intake, Shooter shooter,
                                    ShooterRun shooterRun, TurretAutoAlign turretAutoAlign) {
        this.name = name;
        this.nearCell = nearCell;
        this.farCell = HiveCheck.other(nearCell);
        this.memory = memory;
        this.turret = turret;
        this.turretAutoAlign = turretAutoAlign;
        this.shooterRun = shooterRun;

        boolean lookInPlace = toLook.length == 0;
        Position lookPose = lookInPlace ? new Position(startPose) : toLook[toLook.length - 1];
        boolean stayInPlace = cross.length == 0; // no cross: the far Cell is shot from the near look spot
        Position farLookPose = stayInPlace ? lookPose : cross[cross.length - 1];
        // Cell B is shot from the B wall spot (keeping the heading), except when the robot looked in place.
        boolean nearGoesToWall = nearCell == Cell.B && !lookInPlace;
        boolean farGoesToWall = farCell == Cell.B && !stayInPlace;
        nearEndPose = nearGoesToWall ? wallSpot(Cell.B, lookPose.getTheta()) : lookPose;
        farEndPose = farGoesToWall ? wallSpot(Cell.B, farLookPose.getTheta()) : farLookPose;

        toCheck = lookInPlace ? null : path(name + "_toCheck", driveTrain, startPose, 5000, toLook);
        nearToWall = nearGoesToWall ? path(name + "_nearToWall", driveTrain, lookPose, 3000, nearEndPose) : null;
        this.cross = stayInPlace ? null : path(name + "_cross", driveTrain, lookPose, 8000, cross);
        farToWall = farGoesToWall ? path(name + "_farToWall", driveTrain, farLookPose, 3000, farEndPose) : null;

        shootNear = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shootNear.setName(name + "_shootNear");
        shootNear.setTargetPoint(targetPoint(nearCell));
        shootFar = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        shootFar.setName(name + "_shootFar");
        shootFar.setTargetPoint(targetPoint(farCell));
    }

    /** Where the robot ends if it shoots the near Cell. */
    public Position getNearEndPose() {
        return nearEndPose;
    }

    /** Where the robot ends if it crosses and shoots the far Cell. */
    public Position getFarEndPose() {
        return farEndPose;
    }

    public static Point targetPoint(Cell cell) {
        return cell == Cell.A ? ShooterConfig.TARGET_POINT_1 : ShooterConfig.TARGET_POINT_2;
    }

    /** The wall spot for this Cell's side, with the robot at this heading WALL_GAP_MM off the wall (only B is used). */
    public static Position wallSpot(Cell cell, double headingRad) {
        double halfAlongY = Math.abs(Math.sin(headingRad)) * Math.max(RobotFootprint.FRONT_MM, RobotFootprint.BACK_MM)
                + Math.abs(Math.cos(headingRad)) * RobotFootprint.WIDTH_MM / 2;
        double offWall = halfAlongY + WALL_GAP_MM;
        return new Position(WALL_SPOT_B_X, cell == Cell.A ? FieldConfig.FIELD_MM - offWall : offWall, headingRad);
    }

    /** Field pose with the heading in degrees, for writing waypoints. */
    public static Position deg(double x, double y, double headingDeg) {
        return new Position(x, y, Math.toRadians(headingDeg));
    }

    private static IPurePursuitAction path(String name, DriveTrain driveTrain, Position from, double timeoutMs, Position... to) {
        IPurePursuitAction path = new AdaptivePurePursuitAction(driveTrain);
        path.setName(name);
        path.setMaxTimeOutMS(timeoutMs); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        path.setPlanStartPosition(from);
        for (Position p : to) path.addPosition(p.getX(), p.getY(), Math.toDegrees(p.getTheta()));
        return path;
    }

    @Override
    protected void update() {
        if (isDone) return;
        long now = System.nanoTime();
        if (state == null) {
            aimAt(nearCell); // the camera rides on the turret: point it at the near Cell's tags
            if (toCheck == null) startLook(now, State.LOOK_NEAR);
            else enter(State.DRIVE_TO_CHECK);
        }

        switch (state) {
            case DRIVE_TO_CHECK:
                if (toCheck.updateCheckDone()) startLook(now, State.LOOK_NEAR);
                break;

            case LOOK_NEAR: {
                trackTippingAndTurret(now);
                Cell fresh = freshUpCell(now);
                boolean alive = SharedData.getHiveCameraFrameAgeMs() <= HiveCheck.CAMERA_ALIVE_MS;
                boolean tipping = SharedData.isHiveTipping();
                Cell lastUp = tipping && upBeforeTip != null ? upBeforeTip : memory.lastUp();
                HiveCheck.Decision decision = HiveCheck.decide(nearCell, fresh, tipping, ms(now - lookStartNanos),
                        tipping ? ms(now - tipStartNanos) : 0, alive, lastUp, ms(now - arrivedNanos));
                if (decision == HiveCheck.Decision.WAIT) break;

                Cell up = decision == HiveCheck.Decision.SHOOT_NEAR ? nearCell : farCell;
                KLog.d(TAG, () -> String.format("[%s] event=decided %s near=%s fresh=%s tipping=%s cameraAlive=%s lastUp=%s lookedMs=%.0f",
                        name, decision, nearCell, fresh, tipping, alive, lastUp, ms(now - arrivedNanos)));
                memory.set(up);
                aimAt(up);
                if (decision == HiveCheck.Decision.CROSS) {
                    if (cross == null) startLook(now, State.LOOK_FAR); // stay put: wait out any swing, shoot the far Cell from here
                    else enter(State.CROSS);
                }
                else enter(nearToWall == null ? State.SHOOT_NEAR : State.DRIVE_TO_NEAR_WALL);
                break;
            }

            case DRIVE_TO_NEAR_WALL:
                if (nearToWall.updateCheckDone()) enter(State.SHOOT_NEAR);
                break;

            case SHOOT_NEAR:
                if (shootNear.updateCheckDone()) finish();
                break;

            case CROSS:
                if (cross.updateCheckDone()) startLook(now, State.LOOK_FAR);
                break;

            case LOOK_FAR: {
                trackTippingAndTurret(now);
                boolean tipping = SharedData.isHiveTipping();
                if (!HiveCheck.farLookDone(tipping, tipping ? ms(now - tipStartNanos) : 0, ms(now - arrivedNanos))) break;
                Cell fresh = freshUpCell(now);
                KLog.d(TAG, () -> String.format("[%s] event=farLook shooting=%s fresh=%s tipping=%s lookedMs=%.0f",
                        name, farCell, fresh, tipping, ms(now - arrivedNanos)));
                enter(farToWall == null ? State.SHOOT_FAR : State.DRIVE_TO_FAR_WALL);
                break;
            }

            case DRIVE_TO_FAR_WALL:
                if (farToWall.updateCheckDone()) enter(State.SHOOT_FAR);
                break;

            case SHOOT_FAR:
                if (shootFar.updateCheckDone()) finish();
                break;
        }
    }

    /** The up Cell the camera reported after the look started, else null. */
    private Cell freshUpCell(long now) {
        return SharedData.getHiveUpCellAgeMs() <= ms(now - lookStartNanos) ? SharedData.getHiveUpCell() : null;
    }

    /**
     * Remember the up Cell from before a swing, and let no reading from during a swing count. The look also only
     * starts once the turret has stopped (looking in place, it is still swinging onto the Cell); LOOK_MAX_MS caps it.
     */
    private void trackTippingAndTurret(long now) {
        if (SharedData.isHiveTipping()) {
            if (tipStartNanos < 0) {
                tipStartNanos = now;
                Cell before = memory.lastUp();
                upBeforeTip = before;
                KLog.d(TAG, () -> "[" + name + "] event=tipping upBefore=" + before);
            }
            lookStartNanos = now;
        } else if (tipStartNanos >= 0) {
            tipStartNanos = -1;
            KLog.d(TAG, () -> "[" + name + "] event=tipOver");
        }
        if (turret.isMoving()) lookStartNanos = now;
    }

    private void startLook(long now, State look) {
        arrivedNanos = now;
        lookStartNanos = now;
        tipStartNanos = -1;
        upBeforeTip = null;
        enter(look);
    }

    /** Turret (camera) on this Cell, and the flywheel spinning up for it already. */
    private void aimAt(Cell cell) {
        turretAutoAlign.setTargetPoint(targetPoint(cell));
        turretAutoAlign.setTurretRunMode(TurretRunMode.RUN_USING_ODOMETRY); // a shot can leave it stopped
        shooterRun.setTargetPoint(targetPoint(cell));
    }

    private void enter(State next) {
        State previous = state;
        KLog.d(TAG, () -> "[" + name + "] state " + previous + " -> " + next);
        state = next;
    }

    private void finish() {
        isDone = true;
        KLog.d(TAG, () -> "[" + name + "] done");
    }

    private static double ms(long nanos) {
        return nanos / 1e6;
    }
}
