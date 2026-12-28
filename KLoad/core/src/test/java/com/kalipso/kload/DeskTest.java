package com.kalipso.kload;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.Arrays;
import org.junit.Before;
import org.junit.Test;

public class DeskTest {
    private final Rig rig = new Rig().boot();
    private final SimFs shared = new SimFs();
    private Desk desk;

    @Before
    public void open() throws Exception {
        desk = new Desk(shared, rig.engine);
        desk.open();
    }

    /** One look by the robot, and the app restart it may ask for. */
    private void look() throws Exception {
        desk.poll(false);
        if (!rig.restartDue) return;
        rig.boot();
        desk = new Desk(shared, rig.engine);
        desk.open();
    }

    private void start() throws Exception {
        rig.boot();
        desk = new Desk(shared, rig.engine);
        desk.open();
    }

    private String hand(byte[] raw) throws Exception {
        return hand(raw, Bundle.idOf(raw));
    }

    private String hand(byte[] raw, String id) throws Exception {
        shared.write("upload/" + id, raw);
        shared.rename("upload/" + id, "inbox/" + Desk.inboxName(id, rig.app));
        return id;
    }

    private String answer(String id) throws Exception {
        String s = new String(shared.read("answers/" + id, 9999), Bytes.UTF8);
        assertTrue(s.endsWith("\nend\n"));
        return s;
    }

    @Test
    public void aCutOffUploadIsNeverRead() throws Exception {
        byte[] raw = rig.bundle(1, Rig.GOOD);
        shared.write("upload/" + Bundle.idOf(raw), Arrays.copyOf(raw, 50));
        look();
        assertEquals("base", rig.loaded);
        assertEquals(1, shared.list("upload").size());
        assertTrue(shared.list("answers").isEmpty());
    }

    /**
     * What Sloth 0.2.4 did on the team's robot: an upload died, the cut-off file took the place of the
     * good one, and the app was stuck on it at every start (the team's kload.sh, lines 4 to 6).
     */
    @Test
    public void aCutOffUploadNeverStopsTheNextStarts() throws Exception {
        String good = hand(rig.bundle(1, Rig.GOOD));
        look();
        rig.confirm();
        byte[] next = rig.bundle(2, Rig.GOOD);
        for (int size = 0; size < next.length; size += 7) {
            // Both where uploads go, and handed over by someone who skipped the upload folder.
            shared.write("upload/" + Bundle.idOf(next), Arrays.copyOf(next, size));
            shared.write("inbox/" + Desk.inboxName(Bundle.idOf(next), rig.app), Arrays.copyOf(next, size));
            rig.boot();
            rig.confirm();
            desk = new Desk(shared, rig.engine);
            desk.open();
            look();
            assertEquals(good, rig.engine.running());
            assertEquals(good, rig.loaded);
        }
        hand(next);
        look();
        assertEquals("a complete upload then works", Bundle.idOf(next), rig.loaded);
    }

    /** A hub that still remembers a replaced file's old size would cut off a longer one. */
    @Test
    public void everyAnswerAndStatusHasTheSameSize() throws Exception {
        assertEquals(Desk.SIZE, shared.read("status", 9999).length);
        String id = hand(rig.bundle(1, Rig.GOOD));
        desk.poll(true);
        assertEquals(Desk.SIZE, shared.read("answers/" + id, 9999).length);
        look();
        assertEquals(Desk.SIZE, shared.read("answers/" + id, 9999).length);
        assertEquals(Desk.SIZE, shared.read("status", 9999).length);
        // The longest reason there can be: 300 characters of 3 bytes.
        char[] why = new char[400];
        Arrays.fill(why, '\u20ac');
        String hash = rig.app, longest = "loader 2\nlibs " + hash + "\napp " + hash + "\nhighest " + Long.MAX_VALUE + "\nrunning " + hash + "\nphase confirmed\npending "
                + hash + "\nfailed " + hash + "\nwhy " + Bytes.oneLine(new String(why)) + "\nend\n";
        assertTrue(longest.getBytes(Bytes.UTF8).length + 5 <= Desk.SIZE);
    }

    @Test
    public void aPushStopsTheOpModeAndStarts() throws Exception {
        rig.opModeActive = true;
        String id = hand(rig.bundle(1, Rig.GOOD));
        final String[] seen = {""};
        // What the laptop can read while the OpMode stops and the app restarts.
        shared.onRename = new Runnable() {
            @Override
            public void run() {
                try {
                    if (shared.exists("answers/" + id)) seen[0] += answer(id);
                } catch (Exception e) {
                    throw new AssertionError(e);
                }
            }
        };
        desk.poll(true);
        shared.onRename = null;
        assertTrue(seen[0], seen[0].startsWith("phase stopping\nwhy TeleOp Blue\n"));
        assertEquals(1, rig.stops);
        assertTrue(rig.restartDue);
        start();
        assertEquals(id, rig.loaded);
        assertTrue(answer(id), answer(id).startsWith("phase trial"));
    }

    /** It can't come back when the OpMode ends after all, or at the next start. */
    @Test
    public void anOpModeThatDoesNotStopCostsThePushForGood() throws Exception {
        rig.opModeActive = rig.stubborn = true;
        int tells = rig.tells;
        String id = hand(rig.bundle(1, Rig.GOOD));
        desk.poll(true);
        assertTrue(answer(id), answer(id).startsWith("phase failed\nwhy " + Engine.GAVE_UP + "\"TeleOp Blue\" did not stop in time"));
        assertEquals("the driver hears it", tells + 1, rig.tells);
        rig.opModeActive = false;
        for (int i = 0; i < 3; i++) look();
        start();
        assertEquals("base", rig.loaded);
    }

    /** The SDK restarts the app when an OpMode ignores STOP. That start belongs to the push. */
    @Test
    public void anOpModeThatTheSdkHasToKillStillMakesRoom() throws Exception {
        rig.opModeActive = rig.stuck = true;
        String id = hand(rig.bundle(1, Rig.GOOD));
        try {
            desk.poll(true);
            fail();
        } catch (Rig.Ended expected) {
            start();
        }
        assertEquals(id, rig.loaded);
        assertTrue(answer(id), answer(id).startsWith("phase trial"));
    }

    @Test
    public void anOpModeStartedAfterTheStopKeepsRunning() throws Exception {
        rig.opModeActive = rig.quickDriver = true;
        String id = hand(rig.bundle(1, Rig.GOOD));
        desk.poll(true);
        assertTrue(answer(id), answer(id).startsWith("phase failed\nwhy " + Engine.GAVE_UP + "an OpMode was started"));
        // Or after the robot looked whether one runs.
        String next = hand(rig.bundle(2, Rig.GOOD));
        desk.poll(false);
        assertTrue(answer(next), answer(next).startsWith("phase failed\nwhy " + Engine.GAVE_UP + "an OpMode was started"));
        rig.opModeActive = false;
        look();
        start();
        assertEquals("base", rig.loaded);
    }

    @Test
    public void aPushThatIsRefusedNeverStopsTheOpMode() throws Exception {
        rig.engine.accept(rig.bundle(5, Rig.GOOD));
        rig.tick();
        start();
        rig.opModeActive = true;
        hand(rig.bundle(6, Rig.GOOD, Rig.LIBS, Rig.STRANGER));
        hand(rig.bundle(7, Rig.GOOD, rig.app, Rig.KEY));
        hand(rig.bundle(4, Rig.GOOD));
        hand(rig.bundle(8, Rig.GOOD), Bytes.sha256(new byte[5]));
        byte[] flipped = rig.bundle(9, Rig.GOOD).clone();
        flipped[flipped.length - 1] ^= 1;
        hand(flipped);
        String wrongInstall = Bundle.idOf(rig.bundle(10, Rig.GOOD));
        shared.write("inbox/" + Desk.inboxName(wrongInstall, Rig.LIBS), rig.bundle(10, Rig.GOOD));
        shared.write("inbox/..kload", new byte[1]);
        desk.poll(true);
        assertTrue(shared.list("inbox").isEmpty());
        assertEquals(6, count("phase refused"));
        assertEquals(0, rig.stops);
        assertTrue(rig.opModeActive && !rig.restartDue);
    }

    private int count(String start) throws Exception {
        int n = 0;
        for (String id : shared.list("answers")) if (answer(id).startsWith(start)) n++;
        return n;
    }

    /** The robot waits for its Wi-Fi, or its OpModes can't be listed. It must take the push that repairs that. */
    @Test
    public void aRobotThatIsNotFinishedStartingTakesPushesButConfirmsNothing() throws Exception {
        String id = hand(rig.bundle(1, Rig.GOOD));
        new Watch(rig.engine, desk, 1000).step(false, false, 0);
        start();
        Watch w = new Watch(rig.engine, desk, 1000);
        for (int ms = 0; ms <= 5000; ms += 1000) w.step(false, false, ms);
        assertTrue(answer(id), answer(id).startsWith("phase loading"));
        w.step(false, true, 5001);
        assertTrue(answer(id), answer(id).startsWith("phase trial"));
        w.step(false, true, 5900);
        assertEquals("trial", rig.engine.phase(id)[0]);
        w.step(false, true, 7000);
        assertEquals("confirmed", rig.engine.phase(id)[0]);
    }

    /** The laptop must see that other code comes next. */
    @Test
    public void theStatusNamesTheBundleThatStartsNext() throws Exception {
        String before = new String(shared.read("status", 9999), Bytes.UTF8);
        assertTrue(before, before.contains("\nrunning base\n") && before.contains("\npending none\n"));
        String id = hand(rig.bundle(1, Rig.GOOD));
        desk.poll(false); // Android did not restart the app.
        String now = new String(shared.read("status", 9999), Bytes.UTF8);
        assertTrue(now, now.contains("\nrunning base\n") && now.contains("\npending " + id + "\n"));
    }

    @Test
    public void theStatusSaysThatNoTeamCodeRunsAndWhy() throws Exception {
        hand(rig.bundle(1, Rig.THROWS));
        look();
        String now = new String(shared.read("status", 9999), Bytes.UTF8);
        assertTrue(now, now.contains("\nrunning none\nphase stopped\n") && now.contains("team code is broken"));
        assertTrue("no list of files that do not run", shared.list("sources").isEmpty());
        shared.write("inbox/" + Desk.inboxName(rig.app, rig.app), new byte[9]);
        int tells = rig.tells;
        look();
        assertEquals("the driver hears about a refused push too", tells + 1, rig.tells);
    }

    @Test
    public void onlyTheListOfTheRunningCodeIsThere() throws Exception {
        assertEquals("[" + rig.app + "]", shared.list("sources").toString());
        hand(rig.bundle(1, Rig.GOOD));
        look();
        assertTrue("this bundle has no list", shared.list("sources").isEmpty());
    }

    @Test
    public void aRestartLeavesAnUploadInProgressAloneButNotForever() throws Exception {
        shared.write("upload/other-laptop", new byte[1]);
        desk = new Desk(shared, rig.engine);
        desk.open();
        for (int i = 1; i < Desk.UPLOAD_LOOKS; i++) desk.poll(false);
        assertEquals(1, shared.list("upload").size());
        shared.write("upload/new", new byte[1]);
        desk.poll(false);
        assertEquals("only what was there at the start", "[new]", shared.list("upload").toString());
    }

    /** Another laptop pushes during the trial. The first one still waits for an answer. */
    @Test
    public void aPushThatIsReplacedDuringItsTrialIsStillAnswered() throws Exception {
        String first = hand(rig.bundle(1, Rig.GOOD));
        look();
        hand(rig.bundle(2, Rig.GOOD));
        look();
        assertTrue(answer(first), answer(first).startsWith("phase replaced"));
        rig.boot();
        desk = new Desk(shared, rig.engine);
        desk.open();
        assertTrue("but not for ever", !shared.exists("answers/" + first));
    }

    /** Also during an OpMode, when the laptop wants to know most. */
    @Test
    public void aPingIsTakenAway() throws Exception {
        shared.write("ping/x", new byte[1]);
        desk.poll(true);
        assertTrue(shared.list("ping").isEmpty());
    }

    @Test
    public void theAnswerFollowsTheBundle() throws Exception {
        String id = hand(rig.bundle(1, Rig.GOOD));
        look();
        assertTrue(answer(id).startsWith("phase trial"));
        assertTrue(shared.list("inbox").isEmpty());
        rig.confirm();
        desk.report();
        assertTrue(answer(id).startsWith("phase confirmed"));
        String next = hand(rig.bundle(2, Rig.THROWS));
        look();
        assertTrue(answer(next).startsWith("phase failed\nwhy java.lang.NoClassDefFoundError"));
        assertTrue(answer(next), answer(next).contains("No team code runs now"));
    }

    @Test
    public void aCrashDuringATrialIsStillAnsweredAfterTheRestart() throws Exception {
        String id = hand(rig.bundle(1, Rig.KILLS_APP));
        for (int i = 0; i < 2; i++) {
            try {
                if (i == 0) look();
                else rig.boot();
            } catch (SimFs.PowerCut e) {
                rig.fs.restart(SimFs.Loss.LOSE_ALL, null);
            }
        }
        rig.boot();
        desk = new Desk(shared, rig.engine);
        desk.open();
        assertTrue(answer(id), answer(id).startsWith("phase failed\nwhy it did not stay up after 2 starts"));
    }

    /** Found in review: an upload that waited for an OpMode used to replace a newer full install. */
    @Test
    public void anUploadFromBeforeAFullInstallNeverRuns() throws Exception {
        String old = hand(rig.bundle(5, Rig.GOOD));
        rig.install("new");
        // The power may go at any point of the first start, so try the start twice as well.
        for (int starts = 0; starts < 2; starts++) rig.boot();
        desk = new Desk(shared, rig.engine);
        desk.open();
        look();
        assertEquals("base", rig.loaded);
        assertTrue(answer(old).contains("installed again"));
        String next = hand(rig.bundle(6, Rig.GOOD));
        look();
        assertEquals(next, rig.loaded);
    }

    /** Found in review: a full shared folder used to turn K Load off, so good code was never confirmed. */
    @Test
    public void aBrokenSharedFolderNeverCostsAGoodBuild() throws Exception {
        String good = rig.engine.accept(rig.bundle(1, Rig.GOOD));
        rig.tick();
        assertEquals("trial", rig.engine.phase(good)[0]);
        SimFs full = new SimFs();
        full.failAt = 0;
        full.failFromThereOn = true;
        Watch broken = new Watch(rig.engine, new Desk(full, rig.engine), 1000);
        assertTrue(broken.step(false, 0).contains("deploys are off"));
        broken.step(false, 1);
        broken.step(false, 1001);
        assertEquals("confirmed", rig.engine.phase(good)[0]);
        rig.boot();
        SimFs later = new SimFs();
        later.failAt = 0;
        Watch w = new Watch(rig.engine, new Desk(later, rig.engine), 1000);
        assertTrue(w.step(false, 0) != null);
        assertTrue("it works again once the folder does", w.step(false, 1) == null);
        assertTrue(later.exists("status"));
    }

    @Test
    public void newCodeIsConfirmedOnlyAfterItsWholeWindow() throws Exception {
        Watch w = new Watch(rig.engine, desk, 1000);
        w.step(false, 0);
        String id = hand(rig.bundle(1, Rig.GOOD));
        w.step(false, 1);
        assertTrue(rig.restartDue);
        rig.boot();
        desk = new Desk(shared, rig.engine);
        w = new Watch(rig.engine, desk, 1000);
        w.step(false, 5000);
        // Checking and loading took until 5900. That does not count as staying healthy.
        w.step(false, 5900);
        w.step(false, 6899);
        assertEquals("trial", rig.engine.phase(id)[0]);
        w.step(false, 6900);
        w.step(false, 6901);
        assertTrue(answer(id).startsWith("phase confirmed"));
    }

    /** A laptop must never read "not running yet" about code that has started. */
    @Test
    public void noWaitingAnswerOutlivesASwitch() throws Exception {
        String id = rig.engine.accept(rig.bundle(1, Rig.GOOD));
        desk.open();
        assertTrue(answer(id).startsWith("phase waiting"));
        shared.failAt = shared.ops;
        shared.failFromThereOn = true;
        try {
            look();
        } catch (java.io.IOException full) {
            // Expected.
        }
        assertTrue("it started, and the answer still says it waits", !id.equals(rig.loaded) || !shared.exists("answers/" + id));
    }

    /** The robot stored a push, the shared folder broke before the restart, and the driver started an OpMode. */
    @Test
    public void aPushThatMissedItsRestartDoesNotStartAfterAnOpMode() throws Exception {
        String id = rig.engine.accept(rig.bundle(1, Rig.GOOD));
        Watch w = new Watch(rig.engine, desk, 1000);
        shared.failAt = shared.ops;
        shared.failFromThereOn = true;
        assertTrue(w.step(true, 0) != null);
        shared.failFromThereOn = false;
        shared.failAt = Integer.MAX_VALUE;
        w.step(false, 1);
        assertTrue("it restarted the robot between two OpModes", !rig.restartDue);
        assertEquals("failed", rig.engine.phase(id)[0]);
        start();
        assertEquals("base", rig.loaded);
    }

    @Test
    public void theBeatKeepsChangingOnlyWhileTheRobotAnswers() throws Exception {
        String id = hand(rig.bundle(1, Rig.GOOD));
        desk.poll(false); // Android did not restart the app.
        String first = answer(id);
        assertTrue(first, first.startsWith("phase waiting") && first.contains("\nbeat "));
        for (int i = 0; i < 4; i++) desk.poll(false);
        assertTrue(!first.equals(answer(id)));
    }

    @Test
    public void storageThatFailsAtTheSwitchIsNotCalledWaiting() throws Exception {
        rig.engine.accept(rig.bundle(1, Rig.GOOD));
        desk.open();
        rig.fs.failAt = rig.fs.ops;
        rig.fs.failFromThereOn = true;
        look();
        assertEquals("none", rig.loaded);
        String a = answer(Bundle.idOf(rig.bundle(1, Rig.GOOD)));
        assertTrue(a, a.startsWith("phase failed") && a.contains("After a restart it may run"));
        rig.opModeActive = true;
        String next = hand(rig.bundle(2, Rig.GOOD));
        desk.poll(true);
        assertTrue(answer(next), answer(next).startsWith("phase refused"));
        assertTrue("a refused upload must not run after a restart", shared.list("inbox").isEmpty());
    }

    @Test
    public void hotCodeIsAnnouncedWhenItStarts() throws Exception {
        assertEquals(0, rig.hotTells);
        rig.deploy(1, Rig.GOOD);
        assertEquals(1, rig.hotTells);
        rig.boot();
        assertEquals(2, rig.hotTells);
        rig.install("new");
        rig.boot();
        assertEquals("not for the installed app", 2, rig.hotTells);
    }

    @Test
    public void junkInTheInboxIsRefusedOrRemoved() throws Exception {
        String wrongName = hand(rig.bundle(1, Rig.GOOD), Bytes.sha256(new byte[5]));
        String junk = hand(new byte[100], Bytes.sha256(new byte[6]));
        shared.write("inbox/..kload", new byte[1]);
        look();
        assertTrue(answer(junk).startsWith("phase refused"));
        assertTrue(answer(wrongName).startsWith("phase refused"));
        assertTrue(shared.list("inbox").isEmpty());
        assertEquals("a refused bundle must not run", "base", rig.loaded);
    }
}
