package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.beambreak;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakPairReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BallCountTracker;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;
import java.util.function.Function;

/**
 * Keeps count of the balls held for the whole OpMode: intaking adds, reversing subtracts, shooting takes them off.
 * Nothing else has to tell it anything; it watches the beams, the intake direction and the stopper by itself.
 *
 * <pre>
 *   // in any KOpMode (TeleOp or auto), once intake and stopper exist. That is all.
 *   startBallCount(intake, stopper);       // TeleOp: goes on from auto's count
 *   startBallCount(intake, stopper, 4);    // auto: 4 preloaded
 *
 *   // anywhere, any thread
 *   intake.getBallCount(); intake.isFull();
 *
 *   // in any KActionSet
 *   auto.addAction(IntakeToBallCountAction.intakeUntilFull(intake, 4000));
 *   shoot.setDependentActions(WaitForBallCountAction.subscribing(Comparison.AT_LEAST, 3, 4000));
 * </pre>
 *
 * Never done, so run it beside a KActionSet, not in one (the set would never finish). If the sensors are not in the
 * robot configuration it logs that once and does nothing: it never crashes an OpMode. Don't also run a
 * BeamBreakCountAction, both publish to SharedData.
 */
public class BallCountAction extends Action {
    public static final String TAG = "BeamBreak_BallCount";

    private final OpModeUtilities opModeUtilities;
    private final BallCountTracker tracker;
    private final BeamBreakPairReader reader; // null = not available
    private final String unavailableReason;
    private volatile boolean pausesWhenIdle = false;
    private volatile boolean paused = false;
    private long lastMoveNanos = System.nanoTime();

    /** Goes on from the last OpMode's count if it is recent (BallCountConfig.CARRY_OVER_MS), else starts at 0. */
    public BallCountAction(OpModeUtilities opModeUtilities, Intake intake, Stopper stopper) {
        this(opModeUtilities, intake, stopper, carryOverCount());
    }

    /** stopper may be null: then shots are not seen, call setCount(0) after one. */
    public BallCountAction(OpModeUtilities opModeUtilities, Intake intake, Stopper stopper, int startCount) {
        this(opModeUtilities, tracker -> new BeamBreakPairReader(opModeUtilities.getHardwareMap(), intake, stopper, tracker), startCount);
    }

    /** Direct-injection constructor (unit tests). */
    BallCountAction(OpModeUtilities opModeUtilities, Function<BallCountTracker, BeamBreakPairReader> readerFactory, int startCount) {
        this.opModeUtilities = opModeUtilities;
        this.name = "BallCountAction";
        this.tracker = new BallCountTracker();
        SharedData.resetBeamBreakData(); // never serve the last OpMode's snapshot as if it were this one's
        tracker.setCount(startCount);

        BeamBreakPairReader created = null;
        String reason = "off (BallCountConfig.ENABLED)";
        if (BallCountConfig.ENABLED) {
            try {
                created = readerFactory.apply(tracker);
                reason = null;
            } catch (RuntimeException e) {
                reason = e.getMessage();
                KLog.e(TAG, "event=unavailable reason=" + reason);
            }
        }
        reader = created;
        unavailableReason = reason;
        KLog.d(TAG, () -> "event=init available=" + isAvailable() + " startCount=" + startCount);
    }

    private static int carryOverCount() {
        BeamBreakData last = SharedData.getBeamBreakData();
        return last.isFresh(BallCountConfig.CARRY_OVER_MS) ? last.getCount() : 0;
    }

    /** One read of the beams. OpModeUtilities.runBallCountExecutorService() calls it every few ms; the main loop is too slow. */
    @Override
    protected void update() {
        if (reader != null) {
            hasStarted = true;
            // Before START people load balls by hand, so never pause then. A failed read never counts as a good count to hold.
            if (reader.canBallsMove() || !opModeUtilities.getOpMode().isStarted() || !SharedData.getBeamBreakData().isFresh(WaitForBallCountAction.MAX_DATA_AGE_MS)) {
                lastMoveNanos = System.nanoTime();
            }
            boolean pause = pausesWhenIdle && System.nanoTime() - lastMoveNanos > BallCountConfig.PAUSE_AFTER_MS * 1e6;
            if (pause != paused) {
                paused = pause;
                KLog.d(TAG, () -> "event=" + (pause ? "paused" : "resumed") + " count=" + getCount());
            }
            if (paused) {
                reader.hold();
            } else {
                reader.update();
            }
        }
    }

    /** Stop reading the beams while no ball can move (BallCountConfig.PAUSE_AFTER_MS). Off by default: tests push balls through by hand. */
    public void setPausesWhenIdle(boolean pausesWhenIdle) {
        this.pausesWhenIdle = pausesWhenIdle;
    }

    /** False = no sensors (or switched off): the count stays unknown and this action does nothing. */
    public boolean isAvailable() {
        return reader != null;
    }

    public OpModeUtilities getOpModeUtilities() {
        return opModeUtilities;
    }

    public int getCount() {
        return tracker.getCount();
    }

    /** Driver correction, or a count you know: what is held now. */
    public void setCount(int balls) {
        tracker.setCount(balls);
        KLog.d(TAG, () -> "event=setCount count=" + balls);
    }

    /** After a partial shot the count is a guess from the feed time, until the next full shot or setCount. */
    public boolean isEstimated() {
        return tracker.isEstimated();
    }

    /** False when unavailable or a beam looks stuck. */
    public boolean isCountReliable() {
        return isAvailable() && tracker.isReliable();
    }

    /** Null when unavailable. For read timing and failed reads. */
    public BeamBreakPairReader getReader() {
        return reader;
    }

    /** One line for the driver station: "3/4", "~2/4" (estimated), or what is wrong. */
    public String getTelemetryLine() {
        if (!isAvailable()) {
            return "no count: " + unavailableReason;
        }
        BeamBreakData data = SharedData.getBeamBreakData();
        return String.format(Locale.US, "%s%d/%d %s  %s%s%s", isEstimated() ? "~" : "", getCount(), data.getCapacity(),
                data.getOccupancyString(), paused ? "paused (intake off)" : String.format(Locale.US, "read every %.1f ms", reader.getReadPeriodMs()), tracker.isReliable() ? "" : "  BEAM STUCK",
                data.isFresh(WaitForBallCountAction.MAX_DATA_AGE_MS) ? "" : "  NOT READING");
    }
}
