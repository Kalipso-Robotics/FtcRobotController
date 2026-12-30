package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.beambreak;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakPairReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BallCountTracker;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** The whole chain on a fake robot: sensors, polling thread, SharedData, and the actions that use the count. */
public class BallCountActionTest {
    private final boolean[] blocked = new boolean[4];
    private volatile boolean readsFail = false;
    private volatile int reads = 0; // hub reads
    private final double savedPauseMs = BallCountConfig.PAUSE_AFTER_MS;

    private final Map<String, DigitalChannel> sensors = new HashMap<>();
    private Intake intake;
    private Stopper stopper;
    private OpModeUtilities opModeUtilities;
    private final FakeOpMode opMode = new FakeOpMode();
    private BallCountAction count;
    private final ExecutorService executorService = Executors.newSingleThreadExecutor();

    @Before
    public void fakeRobot() {
        SharedData.resetBeamBreakData();
        for (int i = 0; i < 4; i++) {
            int index = i;
            sensors.put(BallCountConfig.DEVICE_NAMES[i], fake(DigitalChannel.class, () -> !readsFail && !blocked[index]));
        }
        IntakeModule front = new IntakeModule(IntakeSide.FRONT, FlowerMechInterlockTest.fakeMotor(), fakeKServo(), IntakeConfig.SIDE_FRONT);
        IntakeModule back = new IntakeModule(IntakeSide.BACK, FlowerMechInterlockTest.fakeMotor(), fakeKServo(), IntakeConfig.SIDE_BACK);
        intake = new Intake(front, back, new FlowerMech(fakeKServo(), front));
        stopper = new Stopper(fakeKServo());
        opModeUtilities = new OpModeUtilities(new FakeHardwareMap(), opMode, null);
    }

    private static KServo fakeKServo() {
        Servo servo = FlowerMechInterlockTest.fakeServo();
        return new KServo(servo, 1e6, 255, 0, false);
    }

    private interface State {
        boolean get();
    }

    /** Every boolean method answers state, everything else does nothing. */
    private static <T> T fake(Class<T> type, State state) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type},
                (proxy, method, args) -> method.getReturnType() == boolean.class ? state.get() : null));
    }

    private static final class FakeOpMode extends LinearOpMode {
        @Override
        public void runOpMode() {
        }

        void pressStart() throws ReflectiveOperationException {
            Field isStarted = LinearOpMode.class.getSuperclass().getSuperclass().getDeclaredField("isStarted");
            isStarted.setAccessible(true);
            isStarted.set(this, true);
        }

        /** What STOP does: isStopRequested() is final and reads this SDK field. */
        void pressStop() throws ReflectiveOperationException {
            Field stopRequested = LinearOpMode.class.getSuperclass().getSuperclass().getDeclaredField("stopRequested");
            stopRequested.setAccessible(true);
            stopRequested.set(this, true);
        }
    }

    /** Only knows the sensors. No hub: that needs the real SDK, so tests inject the reader. */
    private final class FakeHardwareMap extends HardwareMap {
        FakeHardwareMap() {
            super(null, null);
        }

        @Override
        public <T> T tryGet(Class<? extends T> type, String name) {
            return type.cast(sensors.get(name));
        }
    }

    private BeamBreakPairReader reader(BallCountTracker tracker) {
        DigitalChannel[] channels = new DigitalChannel[4];
        for (int i = 0; i < 4; i++) {
            channels[i] = sensors.get(BallCountConfig.DEVICE_NAMES[i]);
        }
        return new BeamBreakPairReader(channels, () -> { reads++; return !readsFail; }, intake, stopper, tracker);
    }

    @After
    public void stopThread() {
        executorService.shutdownNow();
        BallCountConfig.PAUSE_AFTER_MS = savedPauseMs;
        SharedData.resetBeamBreakData();
    }

    private void startCount(int startCount) throws InterruptedException {
        count = new BallCountAction(opModeUtilities, this::reader, startCount);
        OpModeUtilities.runBallCountExecutorService(executorService, count);
        Thread.sleep(60);
    }

    private double power() {
        return intake.getModule(IntakeSide.FRONT).getPower();
    }

    /** One balls through the front beams. */
    private void pass(boolean in) throws InterruptedException {
        blocked[in ? 0 : 1] = true;
        Thread.sleep(40);
        blocked[in ? 1 : 0] = true;
        Thread.sleep(40);
        blocked[in ? 0 : 1] = false;
        Thread.sleep(40);
        blocked[in ? 1 : 0] = false;
        Thread.sleep(40);
    }

    private void shoot(long feedMs) throws InterruptedException {
        intake.run(0.9);
        stopper.open();
        Thread.sleep(feedMs);
        stopper.close();
        Thread.sleep(40);
        intake.stop();
    }

    @Test
    public void intakeReverseShoot_reachesSharedData() throws InterruptedException {
        startCount(0);
        intake.run(1);
        pass(true);
        pass(true);
        assertEquals(2, SharedData.getBallCount());
        assertTrue(SharedData.getBeamBreakData().isReliable());
        intake.run(-1);
        pass(false);
        assertEquals(1, SharedData.getBallCount());
        shoot(650);
        assertEquals(0, SharedData.getBallCount());
        assertFalse("never done, so it runs all match", count.getIsDone());
    }

    @Test
    public void manualStopperMovesCountAsShotsToo() throws InterruptedException {
        startCount(4);
        intake.run(0.9);
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_OPEN_POS); // the other way the repo moves it
        Thread.sleep(650);
        stopper.setPosition(ModuleConfig.STOPPER_SERVO_CLOSED_POS);
        Thread.sleep(40);
        assertEquals(0, count.getCount());
    }

    @Test
    public void failedReadsAddNothing_andGoStale() throws InterruptedException {
        startCount(1);
        readsFail = true;
        Thread.sleep(400);
        assertEquals(1, count.getCount());
        assertFalse(SharedData.getBeamBreakData().isFresh(WaitForBallCountAction.MAX_DATA_AGE_MS));
    }

    private int readsIn(long ms) throws InterruptedException {
        int before = reads;
        Thread.sleep(ms);
        return reads - before;
    }

    @Test
    public void pausesWhileNoBallCanMove_keepsTheCount_andWakesForTheNextBall() throws Exception {
        BallCountConfig.PAUSE_AFTER_MS = 200;
        startCount(1);
        count.setPausesWhenIdle(true);
        Thread.sleep(300);
        assertTrue("before START balls are loaded by hand: keep reading", readsIn(100) > 5);

        opMode.pressStart();
        Thread.sleep(350);
        assertEquals("no hub reads while the intake is off", 0, readsIn(400));
        assertEquals(1, SharedData.getBallCount());
        assertTrue("the count still holds", SharedData.getBeamBreakData().isFresh(WaitForBallCountAction.MAX_DATA_AGE_MS));

        intake.run(1);
        pass(true); // right after the intake starts
        assertEquals(2, SharedData.getBallCount());
        intake.stop();
        assertTrue("keeps reading for a moment after the intake stops", readsIn(100) > 5);
        Thread.sleep(250);
        assertEquals(0, readsIn(100));

        shoot(650);
        for (int i = 0; i < 100 && SharedData.getBallCount() != 0; i++) Thread.sleep(10); // a loaded computer reads late
        assertEquals("a shot after a pause still empties it", 0, SharedData.getBallCount());
    }

    @Test
    public void failedReadsKeepTryingInsteadOfPausing() throws Exception {
        BallCountConfig.PAUSE_AFTER_MS = 400;
        startCount(1);
        count.setPausesWhenIdle(true);
        opMode.pressStart();
        readsFail = true;
        Thread.sleep(900);
        assertTrue("an old count must not be held as a fresh one", readsIn(100) > 5);
        assertFalse(SharedData.getBeamBreakData().isFresh(WaitForBallCountAction.MAX_DATA_AGE_MS));
    }

    @Test
    public void neverPausesUnlessAskedTo() throws Exception {
        BallCountConfig.PAUSE_AFTER_MS = 50;
        startCount(0);
        opMode.pressStart();
        Thread.sleep(150);
        assertTrue(readsIn(100) > 5);
    }

    @Test
    public void missingSensorDoesNotCrash() {
        sensors.remove(BallCountConfig.DEVICE_NAMES[2]);
        count = new BallCountAction(opModeUtilities, intake, stopper);
        count.updateCheckDone();
        assertFalse(count.isAvailable());
        assertFalse(count.isCountReliable());
        assertNull(count.getReader());
        assertTrue(count.getTelemetryLine().contains(BallCountConfig.DEVICE_NAMES[2]));
        assertFalse(SharedData.getBeamBreakData().hasData());
    }

    @Test
    public void teleOpGoesOnFromAutosCount_andOldThreadEndsWithItsOpMode() throws Exception {
        startCount(3);
        opMode.pressStop(); // auto ends without calling stop()
        Thread.sleep(60);
        long lastPublished = SharedData.getBeamBreakData().getTimestampMs();
        Thread.sleep(60);
        assertEquals(lastPublished, SharedData.getBeamBreakData().getTimestampMs());
        BallCountAction teleOp = new BallCountAction(opModeUtilities, intake, stopper);
        assertEquals(3, teleOp.getCount());
    }

    @Test
    public void actionSet_intakesUntilTwo_thenEjectsAll() throws InterruptedException {
        startCount(0);
        KActionSet set = new KActionSet();
        IntakeToBallCountAction in = IntakeToBallCountAction.intakeUntil(intake, 2, 5000);
        IntakeToBallCountAction out = IntakeToBallCountAction.ejectDownTo(intake, 0, 5000);
        out.setDependentActions(in);
        set.addAction(in);
        set.addAction(out);

        Thread balls = new Thread(() -> {
            try {
                pass(true);
                pass(true);
                while (power() >= 0) {
                    Thread.sleep(5);
                }
                pass(false);
                pass(false);
            } catch (InterruptedException ignored) {
            }
        });
        balls.start();
        long startMs = System.currentTimeMillis();
        while (!set.getIsDone() && System.currentTimeMillis() - startMs < 8000) {
            set.updateCheckDone();
            Thread.sleep(5);
        }
        assertTrue(set.getIsDone());
        assertFalse(in.isTimedOut());
        assertFalse(out.isTimedOut());
        assertEquals(0, SharedData.getBallCount());
        assertEquals(0, power(), 0);
    }

    @Test
    public void withoutACount_intakeActionRunsUntilItsTimeout() throws InterruptedException {
        IntakeToBallCountAction eject = IntakeToBallCountAction.ejectDownTo(intake, 0, 150);
        eject.updateCheckDone();
        assertFalse("unknown count must not look like empty", eject.getIsDone());
        assertEquals(-1, power(), 0);
        Thread.sleep(170);
        eject.updateCheckDone();
        assertTrue(eject.getIsDone());
        assertTrue(eject.isTimedOut());
        assertEquals(0, power(), 0);
    }

    @Test
    public void cancellingBeforeItStartedLeavesTheIntakeAlone() {
        intake.run(0.5); // someone else's
        IntakeToBallCountAction action = IntakeToBallCountAction.intakeUntilFull(intake, 1000);
        action.setIsDone(true);
        assertEquals(0.5, power(), 0);
    }

    @Test
    public void rawLog_hasEveryBeamStepOnce_withTheRealPinLevels() throws InterruptedException {
        List<String> lines = Collections.synchronizedList(new ArrayList<>());
        BallCountConfig.LOG_BEAMS = true;
        try {
            count = new BallCountAction(opModeUtilities, this::reader, 0);
            count.getReader().setRawLineListener(lines::add);
            OpModeUtilities.runBallCountExecutorService(executorService, count);
            Thread.sleep(60);
            lines.clear(); // the starting state
            pass(true);
        } finally {
            BallCountConfig.LOG_BEAMS = false;
        }
        String[] front = {"[X.]", "[XX]", "[.X]", "[..]"};
        String[] raw = {"LHHH", "LLHH", "HLHH", "HHHH"};
        assertEquals(lines.toString(), 4, lines.size());
        for (int i = 0; i < 4; i++) {
            assertTrue(lines.get(i), lines.get(i).contains("front=" + front[i] + " back=[..]") && lines.get(i).contains("raw=" + raw[i]));
        }
    }
}
