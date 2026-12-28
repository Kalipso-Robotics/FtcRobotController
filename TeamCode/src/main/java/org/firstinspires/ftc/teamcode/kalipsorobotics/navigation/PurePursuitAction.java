package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.PID.PidNav;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DoneStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Segment;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Vector;

import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

public class PurePursuitAction extends IPurePursuitAction {
    public static final double P_XY = 1.0/350.0;
    public static final double P_ANGLE = (1.0 / Math.toRadians(90));
    public static final double D_XY = 1.0/200;
    public static final double P_XY_FAST = P_XY * 2;
    public static final double P_ANGLE_FAST = P_ANGLE * 2;
    public static final double P_XY_SLOW = P_XY / 2;
    public static final double P_ANGLE_SLOW = P_ANGLE / 2;
    private static final double MINIMUM_POWER = 0.12;

    private double lastSearchRadiusMM = LAST_RADIUS_MM;
    private double lookAheadRadius = LOOK_AHEAD_RADIUS_MM;

    private final List<Position> pathPoints = new ArrayList<>();

    private final DriveTrain driveTrain;

    private final PidNav pidX;
    private final PidNav pidY;
    private PidNav pidAngle;

    int maxCheckDoneCounter = 1;
    int checkDoneCounter = 0;

    private Path path;
    Segment lastLine;
    static final private double LOOK_AHEAD_RADIUS_MM = 75;

    private double currentLookAheadRadius;
    static final private double LAST_RADIUS_MM = 15;
    Optional<Position> follow;
    Optional<Position> prevFollow;

    private long sleepTimeMS = 0;

    private double maxTimeOutMS = 1000000000;

    final private int maxUnstuckCounter = 2;


    private final int unstuckCounter = 0;

    //private int farthestPointReached = 0;

    private final double FINAL_ANGLE_LOCKING_THRESHOLD_DEGREE = 1;

    private double finalAngleLockingThresholdDegree = 0;

    private double startTimeMS = System.currentTimeMillis();

    private Position currentPosition = new Position(SharedData.getOdometryWheelIMUPosition());
    private Position lastPosition;
    private double lastMilli = 0;
    ElapsedTime timeoutTimer;
    ElapsedTime actionTime;

    private double xVelocity;
    private double yVelocity;
    private double prevXVelocity;
    private double prevYVelocity;
    private double thetaVelocity;

    private final double withinRangeRadiusMM;

    private boolean enablePowerScalingForPath = false;
//    private final double threshold = 10;

    private boolean hasOvershot = false;

    ElapsedTime timer;
    private double pathAngleToleranceRadian;

    /**
     * Should not do more than 24 inches or 600mm moves in X and Y (single move)
     * Should not turn more than 90 deg (single move)
     * If move more than normal range --> add more waypoints
     */

    public PurePursuitAction(DriveTrain driveTrain) {
        this.driveTrain = driveTrain;
        this.pidX = new PidNav(P_XY, 0, 0, 0.1000);
        this.pidY = new PidNav(P_XY, 0, 0, 0.1000);
        this.pidAngle = new PidNav(P_ANGLE, 0, 0, 0.0050);

        finalAngleLockingThresholdDegree = FINAL_ANGLE_LOCKING_THRESHOLD_DEGREE;
        this.pathAngleToleranceRadian = Path.PATH_ANGLE_TOLERANCE;
        this.timeoutTimer = new ElapsedTime();
        this.actionTime = new ElapsedTime();
        this.prevFollow = Optional.empty();

        //Log.d("purepursaction", "constructed");

        this.dependentActions.add(new DoneStateAction());
        this.withinRangeRadiusMM = lastSearchRadiusMM;
    }

    public PurePursuitAction(DriveTrain driveTrain, double pidXY, double pidAngle) {
        this.driveTrain = driveTrain;
        this.pidX = new PidNav(pidXY, 0,0,0.1000);
        this.pidY = new PidNav(pidXY, 0, 0, 0.1000);
        this.pidAngle = new PidNav(pidAngle, 0, 0, 0.0050);

        finalAngleLockingThresholdDegree = FINAL_ANGLE_LOCKING_THRESHOLD_DEGREE;
        this.pathAngleToleranceRadian = Path.PATH_ANGLE_TOLERANCE;

        this.timeoutTimer = new ElapsedTime();
        this.actionTime = new ElapsedTime();

        this.prevFollow = Optional.empty();

        //Log.d("purepursaction", "constructed");

        this.dependentActions.add(new DoneStateAction());
        this.withinRangeRadiusMM = lastSearchRadiusMM;
    }

    public List<Position> getPathPoints() {
        return pathPoints;
    }

    public void clearPoints() {
        pathPoints.clear();
    }

    @Override
    public void rebuildPath() {
        if ((path != null) && hasStarted) {
            path = new Path(pathPoints);
            path.setPathAngleTolerance(pathAngleToleranceRadian);
            prevFollow = Optional.empty();
            checkDoneCounter = 0;
            KLog.d("PurePursuitAction", () -> "Path rebuilt with " + pathPoints.size() + " points");
        }
    }

    public boolean nearEndPoint(Position robotPosition) {
        Position endPoint = pathPoints.get(pathPoints.size()-1);
        double distance = Math.sqrt(Math.pow(Math.abs(robotPosition.getX() - endPoint.getX()), 2) + Math.pow(Math.abs(robotPosition.getY() - endPoint.getY()), 2));
        return distance < 300;
    }

    public boolean isTargetLast(Position target) {
        // Use index comparison instead of exact position equality (floating point comparison fails)
        if (path == null) {
            return false;
        }
        int targetIndex = path.getIndex(target);
        int lastIndex = path.numPoints() - 1;
        KLog.d("PurePursuitWithinRange", () -> String.format("isTargetLast: targetIndex=%d, lastIndex=%d, result=%b",
                targetIndex, lastIndex, targetIndex == lastIndex));
        return targetIndex == lastIndex;
    }

    private double calcAdaptivePAngle(double theta) {
        Position pos = pathPoints.isEmpty() ? new Position(0, 0, 0) : pathPoints.get(pathPoints.size() - 1);
        double headingDelta = Math.abs(pos.getTheta() - theta);
        if (headingDelta < Math.toRadians(finalAngleLockingThresholdDegree)) {
            return P_ANGLE_SLOW;
        }
        return 1.0 / headingDelta;
    }

    public double[] calcAdaptiveP(double x, double y, double theta) {
        final double SLOW = 1.0/600;
        final double FAST = 1.0/120;
        final double MAX = 1.0/70;
        final double ANGLE_THRESHOLD = Math.toRadians(45);
        final double MAX_ANGLE_THRESHOLD = Math.toRadians(180);

        Position pos = pathPoints.isEmpty() ? new Position(0, 0, 0) : pathPoints.get(pathPoints.size() - 1);
        double actionDistance = pos.distanceTo(new Position(x, y, theta));
        double headingDelta = Math.abs(pos.getTheta() - theta);

        double adaptiveXY;
        if (actionDistance < 100) {
            adaptiveXY = SLOW;
        } else if (actionDistance < 300) {
            adaptiveXY = SLOW + (actionDistance - 100) * (FAST - SLOW) / 200;
        } else if (actionDistance < 1000) {
            adaptiveXY = FAST + (actionDistance - 300) * (MAX - FAST) / 700;
        } else {
            adaptiveXY = FAST;
        }

        double adaptiveTheta = P_ANGLE;
        if (headingDelta > ANGLE_THRESHOLD) {
            adaptiveTheta += (headingDelta - ANGLE_THRESHOLD) / (MAX_ANGLE_THRESHOLD - ANGLE_THRESHOLD) * (1 - P_ANGLE);
        }

        //Log.d("purepursaction_adaptiveP", String.format("action distance %f, P increased from %f to %f", actionDistance, P_XY, adaptiveXY));
        //Log.d("purepursaction_adaptiveP", String.format("heading delta %f, P increased from %f to %f", headingDelta, P_ANGLE, adaptiveTheta));
        return new double[] {adaptiveXY, adaptiveTheta};
    }

    @Override
    public void setFinalSearchRadiusMM(double searchRadiusMM){
        this.lastSearchRadiusMM = searchRadiusMM;
    }

    @Override
    public void setLookAheadRadius(double radiusMM){
        this.lookAheadRadius = radiusMM;
    }


    public void setPAngle(double p) {
        this.pidAngle = new PidNav(p, 0,0);
    }

    private void targetPosition(Position target, Position currentPos) {
        //Position currentPos = wheelOdometry.getCurrentPosition();
        Vector currentToTarget = Vector.between(currentPos, target);

        double distanceToTarget = currentToTarget.getLength();
        double targetDirection = currentToTarget.getHeadingDirection();
        double directionError = MathFunctions.angleWrapRad(targetDirection - currentPos.getTheta());

        double targetAngle;
        if (path.getIndex(target) != 0) {
            KLog.d("PurePursuitTargeting", "Interpolating Angle");
//            targetAngle = interpolateAngleWithLock(target, currentPos);
            targetAngle = target.getTheta();
        } else{
            KLog.d("PurePursuitTargeting", "Target 0, no interpolation");
            targetAngle = target.getTheta();
        }

        double angleError = MathFunctions.angleWrapRad(targetAngle - currentPos.getTheta());
        double xError = Math.cos(directionError) * distanceToTarget;
        double yError = Math.sin(directionError) * distanceToTarget;

        double powerAngle = target.getPidAngle().getPower(angleError);
        double powerX = target.getPidX().getPower(xError);
        double powerY = target.getPidY().getPower(yError);

        if (!isTargetLast(target) || (isTargetLast(target) && !nearEndPoint(currentPosition))) {
            powerX *= 1.5;
            powerY *= 1.5;
            powerAngle *= 1.5;
            KLog.d("PurePursuitScale", "Scaling UP x and y");
        }

        double finalPowerX = powerX;
        double finalPowerY = powerY;
        double finalPowerAngle = powerAngle;
        KLog.d("directionalpowerlook", () -> String.format("power x=%.4f, power y=%.5f, powertheta=%.6f", finalPowerX, finalPowerY, finalPowerAngle));

        double fLeftPower = powerX + powerY + powerAngle;
        double bLeftPower = powerX - powerY + powerAngle;
        double fRightPower = powerX - powerY - powerAngle;
        double bRightPower = powerX + powerY - powerAngle;

        if (enablePowerScalingForPath && (distanceToTarget > (Math.max(currentLookAheadRadius, lastSearchRadiusMM) * 2))) {
            double max = Math.max(Math.max(Math.abs(fLeftPower), Math.abs(bLeftPower)), Math.max(Math.abs(fRightPower), Math.abs(bRightPower)));
            double scale = 1/max * 0.93;
            fLeftPower = fLeftPower * scale;
            bLeftPower = bLeftPower * scale;
            fRightPower = fRightPower * scale;
            bRightPower = bRightPower * scale;
        }
        double finalFLeftPower = fLeftPower;
        double finalFRightPower = fRightPower;
        double finalBLeftPower = bLeftPower;
        double finalBRightPower = bRightPower;
        KLog.d("PurePursuit_Log", () ->
                "running " + name + "set power values " + finalFLeftPower + " " + finalFRightPower + " " + finalBLeftPower + " " +
                        finalBRightPower);

        driveTrain.setPowerWithRangeClippingMinThreshold(fLeftPower, fRightPower, bLeftPower, bRightPower, MINIMUM_POWER);
//        driveTrain.setPower(fLeftPower, fRightPower, bLeftPower, bRightPower);
        //Log.d("purepursactionlog", "target position " + target.getX() + " " + target.getY() + " " + targetAngle);
        prevFollow = Optional.of(target);
    }

    @Override
    public void setIsDone(boolean isDone) {
        this.isDone = isDone;
        if (isDone) {
            driveTrain.setPower(0);
        }
    }

    @Override
    public void update() {
        if (isDone) {
            return;
        }

        if (!hasStarted) {
            pathPoints.add(0, new Position(SharedData.getOdometryWheelIMUPosition())); //add starting position
            path = new Path(pathPoints);
            path.setPathAngleTolerance(pathAngleToleranceRadian);
            startTimeMS = System.currentTimeMillis();
            hasStarted = true;
            //lastPosition = wheelOdometry.getCurrentPosition();
            lastPosition = new Position(SharedData.getOdometryWheelIMUPosition());
            timeoutTimer.reset();
            timer = new ElapsedTime();
            actionTime.reset();
        }

        currentPosition = new Position(SharedData.getOdometryWheelIMUPosition());

        double elapsedTime = System.currentTimeMillis() - startTimeMS;

        if (elapsedTime >= maxTimeOutMS) {
            setIsDone(true);
            KLog.d("ActionTime", () -> this.getName() + " done in " + actionTime.milliseconds() + " ms");
            //Log.d("purepursaction_debug_follow", "done timeout  " + getName());
            return;
        }


        currentLookAheadRadius = lookAheadRadius;

        Position lastPoint = path.getLastPoint();

        if (prevFollow.isPresent() && (path.getIndex(prevFollow.get()) > (path.numPoints() - 2))) {
            currentLookAheadRadius = lastSearchRadiusMM;
        }
        follow = path.lookAhead(currentPosition, prevFollow, currentLookAheadRadius);

        //prevFollow.ifPresent(position -> farthestPointReached = path.getIndex(position));
        if (follow.isPresent()) {
            Position followPos = follow.get();
            double distToLast = currentPosition.distanceTo(path.getLastPoint());
            KLog.d("purepursaction_debug_follow", () ->
                    "Follow lookahead point:  " + followPos + "current pos:    " + currentPosition.toString());
            targetPosition(follow.get(), currentPosition);

            xVelocity = (Math.abs(lastPosition.getX() - currentPosition.getX())) / (Math.abs(lastMilli - timeoutTimer.milliseconds()));
            yVelocity = (Math.abs(lastPosition.getY() - currentPosition.getY())) / (Math.abs(lastMilli - timeoutTimer.milliseconds()));
            thetaVelocity = (Math.abs(lastPosition.getTheta() - currentPosition.getTheta())) / (Math.abs(lastMilli - timeoutTimer.milliseconds()));

            // this is not smart
            if ((xVelocity < 0.005 && yVelocity < 0.005 && thetaVelocity < 0.0001)) {
                KLog.d("purepursuit", () -> "Low velocity detected. Unstucking " + xVelocity + " | yVelocity " + yVelocity + " | thetaVelocity " + thetaVelocity);
//                    finishedMoving();
                if (timeoutTimer.milliseconds() > 250) {
                    path.incrementCurrentSearchWayPointIndex();
                    KLog.d("purepursuit", "unstucking incrementing to next way point");

//                    if (unstuckCounter < maxUnstuckCounter/* && !(path.decrementCurrentSearchWayPointIndex() < farthestPointReached - 2)*/) {
//                        unstuckCounter++;
//                        path.decrementCurrentSearchWayPointIndex();
//                        KLog.d("purepursuit", "unstucking decrementing to previous way point");
//                    } else {
//                        //unstuckCounter = 0;
//                        path.incrementCurrentSearchWayPointIndex();
//                        KLog.d("purepursuit", "unstucking incrementing to next way point");
//                    }
                    timeoutTimer.reset();
                } else {
                    KLog.d("purepursuit", "Waiting for velocity timeout");
                }
            } else {
                timeoutTimer.reset();
            }

        } else {
            double distToLast = currentPosition.distanceTo(lastPoint);
            // wrapped: unwrapped, a +180 target vs -179.5 reads 359.5 deg and the leg never finishes
            double angleError = Math.abs(MathFunctions.angleWrapRad(lastPoint.getTheta() - currentPosition.getTheta()));
            KLog.d("purepursaction_debug_follow", () ->
                    "Lookahead returns nothing. Last point " + lastPoint + "current pos:    " + currentPosition.toString());
            KLog.d("PurePursuitWithinRange", () -> String.format("[%s] follow EMPTY | distToLast=%.1f | withinRadiusMM=%.1f | angleError=%.1fdeg | threshold=%.1fdeg",
                    name, distToLast, withinRangeRadiusMM, Math.toDegrees(angleError), finalAngleLockingThresholdDegree));


            //11-22 13:04:54.212  3107  3301 D KLog_purepursaction_debug_follow: locking final angle:  x=2598.00 (102.28 in), y=441.38 (17.38 in), theta=-2.4136 (-138.3 deg)
            //11-22 13:04:54.213  3107  3301 D KLog_purepursaction_debug_follow: current pos:    x=2616.11 (103.00 in), y=432.30 (17.02 in), theta=-2.4347 (-139.5 deg)
            if (angleError < Math.toRadians(finalAngleLockingThresholdDegree) ) {
                KLog.d("purepursaction_debug_follow", () ->
                        "Final angle is within range. Finish moving. Last point  " + lastPoint + "current pos:    " + currentPosition.toString());
                finishedMoving();
                return;
            } else {
                KLog.d("purepursaction_debug_follow", () ->
                        "Locking final angle:  " + lastPoint + "current pos:    " + currentPosition.toString());
                targetPosition(lastPoint, currentPosition);
            }
        }

        lastMilli = timeoutTimer.milliseconds();
        lastPosition = currentPosition;

    }

    public double interpolateAngleWithLock(Position target, Position currentPosition) {
        Position prevWayPoint = path.getPoint(path.getIndex(target)- 1);
        double segmentLength = path.getSegment(path.getIndex(prevWayPoint)).getVector().getLength();
        if (segmentLength == 0) {
            return target.getTheta();
        } else {
            double distanceFromPrev = Math.hypot(prevWayPoint.getX() - currentPosition.getX(), prevWayPoint.getY() - currentPosition.getY());

            double targetAngle;
            if (distanceFromPrev <= segmentLength && !hasOvershot) {
                double thetaAngle = MathFunctions.angleWrapRad(target.getTheta() - prevWayPoint.getTheta());
                targetAngle = prevWayPoint.getTheta() + thetaAngle * distanceFromPrev/segmentLength;
            } else {
                hasOvershot = true;
                targetAngle = target.getTheta();
            }

            KLog.d("PurePursuitTargeting", () -> String.format("Target index: %d | Target theta: %.2f | distanceFromPrev: %.2f | segmentLength: %.2f | targetAngle: %.2f",
                    path.getIndex(target), target.getTheta(), distanceFromPrev, segmentLength, targetAngle));

            return targetAngle;
        }
    }

    public void setMaxCheckDoneCounter (int maxCheckDoneCounter) {
        this.maxCheckDoneCounter = maxCheckDoneCounter;
    }

    public void finishedMoving() {
        driveTrain.setPower(0);
        //Log.d("purepursaction_debug_follow", "timeout");
        //Log.d("purepursaction_debug_follow", "current pos:    " + currentPosition.toString());
        checkDoneCounter++;

        //Log.d("purepursaction_debug_checkDone", "checkDoneCounter: " + checkDoneCounter + "name:" +  name);

        if (checkDoneCounter >= maxCheckDoneCounter) {
            //Log.d("purepursaction_debug_checkDone",
            //"Done" + checkDoneCounter + "name:" +  name + "Pos: " + currentPosition);
            isDone = true;
            KLog.d("ActionTime", () -> this.getName() + " done in " + actionTime.milliseconds() + " ms");
            KLog.d("PurePursuitTime", () -> "Finished at: " + timer.milliseconds());
        }

        if (sleepTimeMS != 0) {
            try {
                Thread.sleep(sleepTimeMS);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }
    }

    @Override
    public void setEnablePowerScalingForPath(boolean enablePowerScalingForPath) {
        this.enablePowerScalingForPath = enablePowerScalingForPath;
    }

    @Override
    public void setPlanStartPosition(Position start) {

    }

    public void setSleep(long sleepTimeMS) {
        this.sleepTimeMS = sleepTimeMS;
    }

    public double getMaxTimeOutMS() {
        return maxTimeOutMS;
    }

    @Override
    public void setMaxTimeOutMS(double maxTimeOutMS) {
        this.maxTimeOutMS = maxTimeOutMS;
    }

    public double getFinalAngleLockingThresholdDegree() {
        return finalAngleLockingThresholdDegree;
    }

    @Override
    public void setFinalAngleLockingThresholdDeg(double finalAngleLockingThresholdDegree) {
        this.finalAngleLockingThresholdDegree = finalAngleLockingThresholdDegree;
    }

    @Override
    public void setPathAngleToleranceDeg(double pathAngleToleranceDeg) {
        this.pathAngleToleranceRadian = Math.toRadians(pathAngleToleranceDeg);
    }

    public int getLastPointIndex() {
        return path.getPath().size() - 1;
    }

    public boolean isWithinDistancePoint(int index, double distanceThreshold) {
        if (index < 0 || index >= pathPoints.size()) {
            return false;
        }
        if (path.getCurrentSearchWayPointIndex() == index) {
            double distanceToPoint = pathPoints.get(index).distanceTo(currentPosition);
            if ((distanceToPoint < distanceThreshold)) {
                KLog.d("PurePursuitAction_WithinDistancePoint", () ->
                        "distanceToPoint: " + distanceToPoint +
                                " targetPosition " + path.getPoint(index));
                return true;
            }
        }
        return false;
    }


    public double getLastSearchRadiusMM() {
        return lastSearchRadiusMM;
    }
}