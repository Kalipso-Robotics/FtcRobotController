package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.AutoToBallsPathingAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.VisionPickupAction.EndReason;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullDetector;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PathPlanning;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallCluster;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

import java.util.ArrayList;
import java.util.List;

/**
 * CV V2 pickup, drop-in for VisionPickupAction (same setTimeoutMs / getEndReason / getStops / getBallEstimate).
 *
 * LOOK (a few frames into BallTracker) -> PLAN (PickupRoutePlanner, ends toward the exits) -> EXECUTE step k:
 *   a swath first drives to APPROACH_MM before its first ball, lined up with the swath, then
 *   AutoToBallsPathingAction(first ball).setIntakeFromStart(true).setOvershootMm(pass + OVERSHOOT_MM).
 * Event-triggered receding horizon: replan when a track is born/killed, a planned ball moves > REPLAN_MM,
 * the intake count changes, or a step finishes; switch only past the hysteresis.
 *
 * shadow(watched, ...) never drives: it tracks and plans next to V1 and logs what it would do (tag CvV2),
 * and is done when the watched action is.
 */
public class VisionRouteAction extends Action {
    public static final String TAG = BallTracker.TAG;

    private enum State { LOOK, PLAN, EXECUTE }

    private final DriveTrain driveTrain;
    private final Stopper stopper;
    private final Intake intake;
    private final List<Point> exits;
    private final Action watched; // shadow mode: the V1 action we ride along with
    private final BallTracker tracker = new BallTracker();
    private final PickupRoutePlanner planner;
    private final IntakeFullDetector fullDetector = new IntakeFullDetector();

    private double timeoutMs = 0;
    private State state = State.LOOK;
    private long startMs, lookStartMs;
    private int lookFrames;
    private int stops;
    private EndReason endReason = EndReason.NONE;

    private PickupRoutePlanner.Plan plan = PickupRoutePlanner.EMPTY;
    private int stepIndex;
    private AdaptivePurePursuitAction approach;
    private AutoToBallsPathingAction pickup;
    // replan triggers
    private int seenVersion;
    private int seenBalls;
    private final List<Point> plannedAt = new ArrayList<>();

    public VisionRouteAction(DriveTrain driveTrain, Stopper stopper, Intake intake, AllianceColor alliance, List<Point> exits) {
        this(driveTrain, stopper, intake, alliance, exits, null);
    }

    private VisionRouteAction(DriveTrain driveTrain, Stopper stopper, Intake intake, AllianceColor alliance,
                              List<Point> exits, Action watched) {
        this.driveTrain = driveTrain;
        this.stopper = stopper;
        this.intake = intake;
        this.exits = exits;
        this.watched = watched;
        this.planner = new PickupRoutePlanner(PathPlanning.forFieldAuto(AutoToBallsPathingAction.BUFFER_MM,
                RobotFootprint.WIDTH_MM / 2 + AutoToBallsPathingAction.AUTO_MIDLINE_MARGIN_MM), alliance);
    }

    /** Log-only V2 next to a V1 action. Add it to the same set with the same dependencies. */
    public static VisionRouteAction shadow(Action watched, AllianceColor alliance, List<Point> exits) {
        return new VisionRouteAction(null, null, null, alliance, exits, watched);
    }

    public VisionRouteAction setTimeoutMs(double timeoutMs) {
        this.timeoutMs = timeoutMs;
        return this;
    }

    @Override
    protected void update() {
        if (isDone) {
            return;
        }
        long now = System.currentTimeMillis();
        if (!hasStarted) {
            hasStarted = true;
            startMs = now;
            lookStartMs = now;
        }
        if (watched != null && watched.getIsDone()) {
            KLog.d(TAG, () -> "name=" + getName() + " event=shadowDone lastPlan=" + plan);
            finish(EndReason.DROPPED);
            return;
        }
        if (timeoutMs > 0 && now - startMs >= timeoutMs) {
            finish(EndReason.TIMEOUT);
            return;
        }
        boolean newFrame = tracker.poll();

        switch (state) {
            case LOOK:
                if (newFrame && SharedData.getBallInformationTimeMs() >= lookStartMs) {
                    lookFrames++;
                }
                if (lookFrames >= CvV2Config.LOOK_FRAMES || now - lookStartMs >= CvV2Config.LOOK_TIMEOUT_MS) {
                    state = State.PLAN;
                }
                break;
            case PLAN:
                replan(now, true);
                break;
            case EXECUTE:
                if (watched != null) {
                    if (triggered()) {
                        replan(now, false);
                    }
                    break;
                }
                execute(now);
                break;
        }
    }

    private void execute(long now) {
        if (approach != null && !approach.getIsDone()) {
            approach.updateCheckDone();
            if (!approach.getIsDone()) {
                if (triggered()) {
                    replan(now, false);
                }
                return;
            }
        }
        if (pickup == null) {
            startPickup(now);
        }
        pickup.updateCheckDone();
        IntakeModule side = pickup.getPickupSide();
        if (side != null) {
            fullDetector.update(side.getCurrentMA(), side.getRPS(), now);
            if (fullDetector.isFull()) {
                side.raise(); // packed: same as V1
                finish(EndReason.FULL);
                return;
            }
            tracker.removeInIntake(SharedData.getOdometryWheelIMUPosition(), side.getSide() == IntakeSide.BACK);
        }
        if (pickup.getIsDone()) {
            // taken or unreachable: never choose these again (V1's forgetNear)
            List<Integer> ids = new ArrayList<>();
            for (int id : plan.steps.get(stepIndex).ids) {
                ids.add(id);
            }
            tracker.remove(ids);
            approach = null;
            pickup = null;
            if (stops >= CvV2Config.MAX_STOPS) {
                finish(EndReason.MAX_STOPS);
                return;
            }
            replan(now, true); // a step finished
        } else if (triggered()) {
            replan(now, false);
        }
    }

    private boolean triggered() {
        if (tracker.getConfirmedVersion() != seenVersion || fullDetector.estimateBalls() != seenBalls) {
            return true;
        }
        int i = 0;
        for (PickupRoutePlanner.Step s : plan.steps.subList(stepIndex, plan.steps.size())) {
            BallTracker.Track t = tracker.get(s.entryId);
            if (t != null && i < plannedAt.size() && Point.distance(t.mean(), plannedAt.get(i)) > CvV2Config.REPLAN_MM) {
                return true;
            }
            i++;
        }
        return false;
    }

    /** @param fresh true when there is no current step to keep (start, or a step just finished). */
    private void replan(long now, boolean fresh) {
        seenVersion = tracker.getConfirmedVersion();
        seenBalls = fullDetector.estimateBalls();
        Position pose = SharedData.getOdometryWheelIMUPosition();
        int room = BallCluster.INTAKE_CAPACITY - seenBalls;
        double budget = CvV2Config.ROUTE_BUDGET_S - (now - startMs) / 1000.0;
        long t0 = System.nanoTime();
        PickupRoutePlanner.Plan next = planner.plan(tracker.getTracks(), pose, room, budget, exits);
        double ms = (System.nanoTime() - t0) / 1e6;
        if (!fresh) {
            PickupRoutePlanner.Plan current = remaining();
            double cur = planner.rescore(current, tracker.getTracks(), pose, exits);
            if (!PickupRoutePlanner.shouldSwitch(cur, next.score)) {
                snapshot(current);
                KLog.d(TAG, () -> "name=" + getName() + " event=keepPlan cur=" + cur + " new=" + next.score);
                return;
            }
            if (approach != null) {
                approach.setIsDone(true);
            }
            if (pickup != null) {
                pickup.setIsDone(true); // stops the wheels and the intake, the next step restarts them
            }
            approach = null;
            pickup = null;
        }
        plan = next;
        stepIndex = 0;
        snapshot(plan);
        KLog.d(TAG, () -> String.format(java.util.Locale.US, "name=%s event=plan%s ms=%.1f room=%d budget=%.2f plan=%s",
                getName(), watched != null ? " (shadow: V2 would go)" : "", ms, room, budget, next));
        if (plan.isEmpty()) {
            if (watched == null) {
                finish(EndReason.NOTHING_TO_PICK);
            } else {
                state = State.EXECUTE; // shadow: keep watching
            }
            return;
        }
        state = State.EXECUTE;
        if (watched == null) {
            startApproach();
        }
    }

    /** The plan from the current step on. */
    private PickupRoutePlanner.Plan remaining() {
        return new PickupRoutePlanner.Plan(new ArrayList<>(plan.steps.subList(stepIndex, plan.steps.size())), 0, 0, 0, 0);
    }

    private void snapshot(PickupRoutePlanner.Plan p) {
        plannedAt.clear();
        for (PickupRoutePlanner.Step s : p.steps) {
            BallTracker.Track t = tracker.get(s.entryId);
            plannedAt.add(t == null ? s.entry : t.mean());
        }
        if (p != plan) {
            plan = p;
            stepIndex = 0;
        }
    }

    /** A swath gets a lined-up approach point first, so the pass runs along its line (not side-on). */
    private void startApproach() {
        PickupRoutePlanner.Step s = plan.steps.get(stepIndex);
        if (Double.isNaN(s.headingRad)) {
            return;
        }
        Point pre = new Point(s.entry.getX() - CvV2Config.APPROACH_MM * Math.cos(s.headingRad),
                s.entry.getY() - CvV2Config.APPROACH_MM * Math.sin(s.headingRad));
        approach = new AdaptivePurePursuitAction(driveTrain);
        approach.setName(getName() + "_approach" + (stops + 1));
        approach.setMaxTimeOutMS(3000); // TODO-measure, same idea as V1's drives: never keep pushing
        approach.setPlanStartFrom(null);
        List<Point> route = planner.pathOrNull(SharedData.getOdometryWheelIMUPosition().toPoint(), pre);
        double headingDeg = Math.toDegrees(s.headingRad);
        if (route != null) {
            for (int i = 0; i < route.size() - 1; i++) {
                approach.addPosition(route.get(i).getX(), route.get(i).getY(), headingDeg);
            }
        }
        approach.addPosition(pre.getX(), pre.getY(), headingDeg);
    }

    private void startPickup(long now) {
        PickupRoutePlanner.Step s = plan.steps.get(stepIndex);
        BallTracker.Track t = tracker.get(s.entryId);
        Point entry = t == null ? s.entry : t.mean();
        stops++;
        pickup = new AutoToBallsPathingAction(driveTrain, stopper, intake, entry, true)
                .setIntakeFromStart(true)
                .setOvershootMm(s.passMm + CvV2Config.OVERSHOOT_MM);
        pickup.setName(getName() + "_stop" + stops);
        SharedData.setTargetClusterXY(entry);
        if (stops == 1) {
            fullDetector.reset(now); // the intake starts now; the latch carries over later steps
        }
        KLog.d(TAG, () -> "name=" + getName() + " event=step stop=" + stops + " step=" + s);
    }

    private void finish(EndReason reason) {
        endReason = reason;
        KLog.d(TAG, () -> "name=" + getName() + " event=done reason=" + reason + " stops=" + stops
                + " ballEstimate=" + fullDetector.estimateBalls() + " tracks=" + tracker.getTracks());
        setIsDone(true);
    }

    @Override
    public void setIsDone(boolean isDone) {
        super.setIsDone(isDone);
        if (!isDone) {
            return;
        }
        if (endReason == EndReason.NONE) {
            endReason = EndReason.DROPPED;
        }
        if (approach != null && !approach.getIsDone()) {
            approach.setIsDone(true);
        }
        if (pickup != null && !pickup.getIsDone()) {
            pickup.setIsDone(true);
        }
    }

    public EndReason getEndReason() {
        return endReason;
    }

    public int getStops() {
        return stops;
    }

    public int getBallEstimate() {
        return fullDetector.estimateBalls();
    }

    public BallTracker getTracker() {
        return tracker;
    }
}
