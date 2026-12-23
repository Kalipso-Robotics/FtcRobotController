package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * One update() = one bulk read of one hub, into the BallCountTracker and out to SharedData. BallCountAction runs it on
 * its own thread, because the main loop (~35 ms) is too slow: a whole balls can pass between two of its reads.
 */
public class BeamBreakPairReader {

    public static final String RAW_TAG = "BeamBreak_Raw"; // tune_ball_count.py reads these lines

    private final BooleanSupplier bulkRead; // reads the hub once, false = failed
    private final IntakeModule front;
    private final IntakeModule back;
    private final Stopper stopper;
    private final DigitalChannel[] sensors;
    private final BallCountTracker tracker;

    private volatile double readPeriodMs = 0;
    private volatile double worstReadPeriodMs = 0;
    private volatile int failedReads = 0;
    private double lastUpdateMs = Double.NaN;
    private double lastReadMs = System.nanoTime() / 1e6;
    private int loggedMask = 0;
    private int loggedCount = 0;

    /** Throws IllegalStateException when a sensor or the hub is not in the robot configuration. */
    public BeamBreakPairReader(HardwareMap hardwareMap, Intake intake, Stopper stopper, BallCountTracker tracker) {
        this(findSensors(hardwareMap), bulkRead(findHub(hardwareMap)), intake, stopper, tracker);
    }

    /** Direct-injection constructor (unit tests). Sensors in BallCountConfig.DEVICE_NAMES order. */
    public BeamBreakPairReader(DigitalChannel[] sensors, BooleanSupplier bulkRead, Intake intake, Stopper stopper, BallCountTracker tracker) {
        this.bulkRead = bulkRead;
        this.sensors = sensors;
        this.front = intake.getModule(IntakeSide.FRONT);
        this.back = intake.getModule(IntakeSide.BACK);
        this.stopper = stopper;
        this.tracker = tracker;
    }

    private static DigitalChannel[] findSensors(HardwareMap hardwareMap) {
        DigitalChannel[] found = new DigitalChannel[BallCountConfig.DEVICE_NAMES.length];
        for (int i = 0; i < found.length; i++) {
            String name = BallCountConfig.DEVICE_NAMES[i];
            found[i] = hardwareMap.tryGet(DigitalChannel.class, name);
            if (found[i] == null) {
                throw new IllegalStateException("\"" + name + "\" is not in the robot configuration");
            }
            found[i].setMode(DigitalChannel.Mode.INPUT);
        }
        return found;
    }

    private static LynxModule findHub(HardwareMap hardwareMap) {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            if (module.isParent() == BallCountConfig.ON_CONTROL_HUB) {
                return module;
            }
        }
        throw new IllegalStateException("no hub with isParent=" + BallCountConfig.ON_CONTROL_HUB);
    }

    /** A failed read does NOT throw: it returns all zeros, which would look like every beam blocked and add phantom balls. */
    private static BooleanSupplier bulkRead(LynxModule hub) {
        return () -> {
            boolean isRead = !hub.getBulkData().isFake();
            if (!isRead) {
                hub.clearBulkCache(); // or the main loop reads the zeros too: encoders and flywheel speed at 0
            }
            return isRead;
        };
    }

    public void update() {
        double startMs = System.nanoTime() / 1e6;
        if (!Double.isNaN(lastUpdateMs)) {
            double periodMs = startMs - lastUpdateMs;
            readPeriodMs += 0.05 * (periodMs - readPeriodMs);
            worstReadPeriodMs = Math.max(worstReadPeriodMs, periodMs);
        }
        lastUpdateMs = startMs;

        // The one bulk read; the getState() calls below come from its cache.
        if (!bulkRead.getAsBoolean()) {
            failedReads++;
            return;
        }
        double nowMs = System.nanoTime() / 1e6;
        boolean frontOuter = blocked(0);
        boolean frontInner = blocked(1);
        boolean backInner = blocked(2);
        boolean backOuter = blocked(3);
        double frontPower = front.getPower();
        double backPower = back.getPower();
        int count = tracker.update(frontOuter, frontInner, frontPower, backOuter, backInner, backPower, isStopperOpen(), nowMs);
        if (BallCountConfig.LOG_BEAMS) {
            int mask = (frontOuter ? 1 : 0) | (frontInner ? 2 : 0) | (backOuter ? 4 : 0) | (backInner ? 8 : 0);
            logBeams(nowMs, mask, (int) Math.signum(frontPower), (int) Math.signum(backPower), count);
        }
        lastReadMs = nowMs;
        SharedData.setBeamBreakData(tracker.snapshot(System.currentTimeMillis()));
    }

    /** By the servo's last command (cached, no hub traffic): KServo's own target misses moves made with setPosition(). */
    private boolean isStopperOpen() {
        if (stopper == null) {
            return false;
        }
        double commanded = stopper.getStopper().getPosition();
        return Math.abs(commanded - ModuleConfig.STOPPER_SERVO_OPEN_POS) < Math.abs(commanded - ModuleConfig.STOPPER_SERVO_CLOSED_POS);
    }

    /** One line per change: time, gap since the previous read, beams (1 front outer, 2 front inner, 4 back outer, 8 back inner), directions, count. */
    private void logBeams(double nowMs, int mask, int frontDirection, int backDirection, int count) {
        if (mask != loggedMask || count != loggedCount) {
            loggedMask = mask;
            loggedCount = count;
            double gapMs = nowMs - lastReadMs;
            KLog.d(RAW_TAG, () -> String.format(Locale.US, "t=%.1f gap=%.1f m=%d f=%d b=%d c=%d",
                    nowMs, gapMs, mask, frontDirection, backDirection, count));
        }
    }

    private boolean blocked(int i) {
        return sensors[i].getState() != BallCountConfig.BLOCKED_IS_LOW;
    }

    /** Smoothed time between updates. The count is good up to ~5 ms and clearly worse from ~8 ms in the simulation. */
    public double getReadPeriodMs() {
        return readPeriodMs;
    }

    /** Longest gap between updates so far. Balls can slip past in a long one, which the smoothed period hides. */
    public double getWorstReadPeriodMs() {
        return worstReadPeriodMs;
    }

    /** Hub reads that failed and were skipped. */
    public int getFailedReads() {
        return failedReads;
    }
}
