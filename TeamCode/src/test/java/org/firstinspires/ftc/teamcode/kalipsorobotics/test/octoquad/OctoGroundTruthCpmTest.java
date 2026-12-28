package org.firstinspires.ftc.teamcode.kalipsorobotics.test.octoquad;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.junit.Before;
import org.junit.Test;

import java.io.BufferedWriter;
import java.io.File;
import java.io.StringWriter;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.List;
import java.util.Locale;

public class OctoGroundTruthCpmTest {

    @Test
    public void specMatchesGoBildaPublishedTicksPerMm() {
        assertEquals(19.89436789, OctoGroundTruthCpm.SPEC_CPM, 1e-6);
    }

    @Test
    public void detectsAxisFromRealPushes() {
        // 2026-12-10 19:24 X push (16613, -7, 16572) and 2026-12-05 16:52 Y push (1011, 24294, 821).
        assertTrue(OctoGroundTruthCpm.isXPush(16613, 16572, -7));
        assertFalse(OctoGroundTruthCpm.isXPush(1011, 821, 24294));
    }

    @Test
    public void shortPushIsOnlyWrongIfTheDistanceIsWrong() {
        // 16613 counts over the assumed 48 in reads 13.6. The 835.07 mm is 16613 / spec, so the
        // second line is arithmetic, not evidence of what the robot actually moved.
        assertEquals(13.63, OctoGroundTruthCpm.cpm(16613, 48 * 25.4), 0.01);
        assertEquals(OctoGroundTruthCpm.SPEC_CPM, OctoGroundTruthCpm.cpm(16613, 835.07), 0.01);
    }

    // ------------------------------------------------------------------ harness

    private OctoGroundTruthCpm op;
    private StringWriter csvText;
    private int[] boardPositions;
    private boolean boardCrcOk;

    @Before
    public void setUp() throws Exception {
        op = new OctoGroundTruthCpm();
        csvText = new StringWriter();
        KFileWriter w = allocate(KFileWriter.class);
        set(w, "writer", new BufferedWriter(csvText));
        set(w, "file", new File("/tmp/OctoGroundTruthCpm_test.csv"));
        set(w, "name", "test");
        set(op, "csv", w);
        op.telemetry = eagerTelemetry();
        boardPositions = new int[8];
        boardCrcOk = true;
        // The proposed re-dial gate (review F1) adds this field; isolate the other findings from it.
        try { set(op, "distanceDialed", true); } catch (NoSuchFieldException ignored) { }
        boardReads(0, 0, 0); // the read at START, robot at the start mark
        call("zero");
    }

    private static <T> T allocate(Class<T> c) throws Exception {
        Field f = Class.forName("sun.misc.Unsafe").getDeclaredField("theUnsafe");
        f.setAccessible(true);
        Object unsafe = f.get(null);
        return c.cast(unsafe.getClass().getMethod("allocateInstance", Class.class).invoke(unsafe, c));
    }

    private static void set(Object o, String name, Object v) throws Exception {
        Field f = o.getClass().getDeclaredField(name);
        f.setAccessible(true);
        f.set(o, v);
    }

    private Object get(String name) throws Exception {
        Field f = OctoGroundTruthCpm.class.getDeclaredField(name);
        f.setAccessible(true);
        return f.get(op);
    }

    private Object call(String name, Object... args) throws Exception {
        for (Method m : OctoGroundTruthCpm.class.getDeclaredMethods()) {
            if (m.getName().equals(name) && m.getParameterCount() == args.length) {
                m.setAccessible(true);
                try {
                    return m.invoke(op, args);
                } catch (java.lang.reflect.InvocationTargetException e) {
                    if (e.getCause() instanceof RuntimeException) throw (RuntimeException) e.getCause();
                    throw e;
                }
            }
        }
        throw new NoSuchMethodException(name);
    }

    /** Telemetry that formats at addData time, so a %d/%f mismatch throws here, not at update(). */
    private static Telemetry eagerTelemetry() {
        return (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[] {Telemetry.class}, (p, m, a) -> {
                    if (m.getName().equals("addData") && a.length == 3 && a[1] instanceof String
                            && a[2] instanceof Object[]) {
                        String.format(Locale.ROOT, (String) a[1], (Object[]) a[2]);
                    }
                    Class<?> r = m.getReturnType();
                    if (r == boolean.class) return false;
                    if (r == int.class) return 0;
                    if (r == long.class) return 0L;
                    if (r == double.class) return 0.0;
                    return null;
                });
    }

    /** OctoQuad whose readAllEncoderData fills from boardPositions / boardCrcOk. */
    private OctoQuad board() {
        return (OctoQuad) Proxy.newProxyInstance(OctoQuad.class.getClassLoader(),
                new Class<?>[] {OctoQuad.class}, (p, m, a) -> {
                    if (m.getName().equals("readAllEncoderData") && a != null && a.length == 1) {
                        OctoQuad.EncoderDataBlock b = (OctoQuad.EncoderDataBlock) a[0];
                        System.arraycopy(boardPositions, 0, b.positions, 0, 8);
                        b.crcOk = boardCrcOk;
                        return null;
                    }
                    Class<?> r = m.getReturnType();
                    if (r == boolean.class) return false;
                    if (r == int.class) return 0;
                    return null;
                });
    }

    /** Board absolute counts as ch0=X, ch1=Y, ch2=X2 (OctoConfig wiring), then one read. */
    private void boardReads(int x, int x2, int y) throws Exception {
        boardPositions[OctoConfig.CH_X] = x;
        boardPositions[OctoConfig.CH_X2] = x2;
        boardPositions[OctoConfig.CH_Y] = y;
        call("read", board());
    }

    @SuppressWarnings("unchecked")
    private List<Double> trials(String name) throws Exception { return (List<Double>) get(name); }

    // ------------------------------------------------------------------ SDK-level facts

    @Test
    public void constructsOnTheJvm() {
        assertNotNull(op);
    }

    @Test
    public void badCrcReadKeepsLastGoodCounts() throws Exception {
        boardReads(1000, 2000, 3000);
        boardCrcOk = false;
        boardReads(-99999, 77777, 12345);
        assertEquals(1000, get("absX"));
        assertEquals(2000, get("absX2"));
        assertEquals(3000, get("absY"));
        assertEquals(1, get("badReads"));
    }

    @Test
    public void softwareZeroSurvivesInt32Wrap() throws Exception {
        boardReads(Integer.MAX_VALUE - 5, 0, 0);
        call("zero");
        boardReads(Integer.MIN_VALUE + 5, 0, 0);
        assertEquals(11, call("rawX"));
    }

    @Test
    public void countsLeftOnTheBoardByEarlierOpModesAreZeroedAtStart() throws Exception {
        boardReads(500000, -250000, 123456); // accumulated since power-on
        call("zero");
        boardReads(500000 + 16613, -250000 + 16572, 123456 - 7);
        assertEquals(16613, call("rawX"));
        assertEquals(16572, call("rawX2"));
        assertEquals(-7, call("rawY"));
    }

    // ------------------------------------------------------------------ telemetry / CSV

    @Test
    public void everyTelemetryFormatMatchesItsArgs() throws Exception {
        boardReads(16613, 16572, -7);
        call("render", (Object) call("blockReason")); // X branch, no trials
        call("record");
        boardReads(16613 + 1011, 16572 + 821, -7 + 24294);
        set(op, "badReads", 3);
        call("render", (Object) call("blockReason")); // Y branch, X trials present
        call("record");
        set(op, "distanceIn", 10.0);
        call("render", (Object) call("blockReason")); // blocked branch, all summaries
    }

    @Test
    public void undoRemovesOnlyTheLastTrialAndMarksTheCsv() throws Exception {
        boardReads(16613, 16572, -7);
        call("record");
        boardReads(16613 + 1011, 16572 + 821, -7 + 24294);
        call("record");
        assertEquals(1, trials("trialsX").size());
        assertEquals(1, trials("trialsY").size());
        call("undo");
        assertEquals(1, trials("trialsX").size());
        assertEquals(1, trials("trialsX2").size());
        assertEquals(0, trials("trialsY").size());
        call("undo");
        assertEquals(0, trials("trialsX").size());
        assertEquals(0, trials("trialsX2").size());
        call("undo"); // empty history is a no-op
        ((KFileWriter) get("csv")).flush();
        String text = csvText.toString();
        assertTrue(text, text.contains("# UNDO last Y trial"));
        assertTrue(text, text.contains("# UNDO last X trial"));
        assertTrue(text, text.contains("X,48.0000,1219.20,16613,16572,-7,"));
    }

    @Test
    public void recordedCpmIsCountsOverTapedMm() throws Exception {
        boardReads(16613, 16572, -7);
        set(op, "distanceIn", 32.875); // 32 14/16 in
        call("record");
        assertEquals(16613 / (32.875 * 25.4), trials("trialsX").get(0), 1e-12);
        assertEquals(16572 / (32.875 * 25.4), trials("trialsX2").get(0), 1e-12);
    }

    @Test
    public void sixteenthStepsAreExactInDouble() {
        double d = 48.0;
        for (int i = 0; i < 1000; i++) d += 1.0 / 16;
        for (int i = 0; i < 1000; i++) d -= 1.0 / 16;
        assertEquals(48.0, d, 0.0);
    }

    // ------------------------------------------------------------------ gates that already hold

    @Test
    public void blocksBackwardsXOrWrongInvert() throws Exception {
        boardReads(-16613, -16572, 0);
        assertTrue(((String) call("blockReason")).contains("NEGATIVE"));
        boardReads(16613, -16572, 0); // one pod's INVERT wrong
        assertTrue(((String) call("blockReason")).contains("NEGATIVE"));
    }

    @Test
    public void blocksTheRealRotatedYPush() throws Exception {
        // 2026-11-22 21:31 LINEAR_Y: robot turned ~89 deg during the push.
        boardReads(-3549, 1198, -22661);
        assertNotNull(call("blockReason"));
    }

    @Test
    public void blocksShortDistance() throws Exception {
        boardReads(16613, 16572, -7);
        set(op, "distanceIn", 23.9375);
        assertNotNull(call("blockReason"));
    }

    // ------------------------------------------------------------------ clean real pushes still record

    @Test
    public void realXPushRecords() throws Exception {
        boardReads(16613, 16572, -7); // 2026-12-10 19:24
        set(op, "distanceIn", 32.875);
        assertNull(call("blockReason"));
        boardReads(24447, 24430, -216); // 2026-11-22 21:31
        set(op, "distanceIn", 48.0);
        assertNull(call("blockReason"));
    }

    @Test
    public void realYPushRecords() throws Exception {
        boardReads(1011, 821, 24294); // 2026-12-05 16:52
        assertNull(call("blockReason"));
    }

    @Test
    public void a68PercentPodIsNotHiddenByAnyGate() throws Exception {
        // The 12-10 counts over the wrong 48 in: 0.68x spec. Must be recordable so a wrong pod or
        // wrong distance shows up in the summary instead of silently refusing.
        boardReads(16613, 16572, -7);
        assertNull(call("blockReason"));
    }

    @Test
    public void reDialAfterRecordClearsTheGate() throws Exception {
        boardReads(16613, 16572, -7);
        call("record");
        boardReads(16613 + 24447, 16572 + 24430, -7 - 216);
        try { set(op, "distanceDialed", true); } catch (NoSuchFieldException ignored) { }
        assertNull(call("blockReason"));
    }

    // ------------------------------------------------------------------ FINDINGS: these assert the
    // CORRECT behaviour and FAIL against the current OpMode. Each is the regression check for a
    // proposed fix in the review.

    /** F1: the distance from the previous trial carries into the next one, the fixed-constant bug. */
    @Test
    public void FINDING_secondTrialMustBeBlockedUntilDistanceIsReDialed() throws Exception {
        boardReads(16613, 16572, -7);
        set(op, "distanceIn", 32.875);
        call("record");
        boardReads(16613 + 24447, 16572 + 24430, -7 - 216); // a 48 in push, dial left at 32.875
        assertNotNull("stale distance must block", call("blockReason"));
    }

    /** F1b: one count of jitter after record() is recordable: cpm ~0.001. */
    @Test
    public void FINDING_jitterAfterRecordMustNotBeRecordable() throws Exception {
        boardReads(16613, 16572, -7);
        call("record");
        boardReads(16614, 16573, -7);
        assertNotNull("1-count trial must block", call("blockReason"));
    }

    /** F2: dead Y pod on a Y push (cross-axis drift from 2026-12-05 16:52) records as an X trial. */
    @Test
    public void FINDING_deadYPodOnYPushMustNotRecordAsX() throws Exception {
        boardReads(1011, 821, 0);
        assertTrue(OctoGroundTruthCpm.isXPush(1011, 821, 0));
        assertNotNull("0.8 counts/mm X trial must block", call("blockReason"));
    }

    /** F3: X and X2 disagreeing by 0.9% (twisted push) records; the 1% check is telemetry only. */
    @Test
    public void FINDING_xX2DisagreementMustBlock() throws Exception {
        boardReads(16613, 16613 * 1015 / 1000, 0); // 1.5%, past WARN_X_X2_PCT
        assertNotNull("X vs X2 past the warning must block", call("blockReason"));
    }

    /** F4: a bad first read zeroes at 0, so the board's accumulated counts become "raw". */
    @Test
    public void FINDING_firstZeroMustWaitForAValidRead() throws Exception {
        op = new OctoGroundTruthCpm(); // fresh: this test is about the very first read
        boardCrcOk = false;
        boardReads(500000, 500000, 0);
        call("zero"); // what runOpMode does right after the first read
        boardCrcOk = true;
        boardReads(500000, 500000, 0); // next loop: good read, robot still at the start mark
        boardReads(500000 + 16613, 500000 + 16572, 0); // pushed, user skipped B
        assertEquals(16613, call("rawX"));
    }

    /** F5: if the bus goes bad mid-push the counts freeze and A still records them. */
    @Test
    public void FINDING_staleCountsAfterBadReadMustBlock() throws Exception {
        boardReads(8000, 8000, 0); // half way through the push
        boardCrcOk = false;
        boardReads(16613, 16572, 0); // finish the push, every read now bad
        assertNotNull("last read was bad: must block", call("blockReason"));
    }
}
