package com.kalipso.kload;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.Test;

public class EngineTest {
    private final Rig rig = new Rig().boot();

    private void restart() {
        rig.fs.restart(SimFs.Loss.KEEP_ALL, null);
        rig.boot();
    }

    @Test
    public void aDeployRunsAndSurvivesARestart() throws Exception {
        String id = rig.deploy(1, Rig.GOOD);
        assertEquals(id, rig.loaded);
        restart();
        assertEquals(id, rig.loaded);
        assertEquals("confirmed", rig.engine.phase(id)[0]);
    }

    @Test
    public void replayAndOlderBuildsAreRefused() throws Exception {
        byte[] first = rig.bundle(5, Rig.GOOD);
        rig.engine.accept(first);
        rig.tick();
        rig.confirm();
        rig.deploy(6, Rig.GOOD);
        rig.refused(first, "not newer");
        rig.refused(rig.bundle(3, Rig.GOOD), "not newer");
        restart();
        rig.refused(first, "not newer");
    }

    @Test
    public void sendingTheSameBundleTwiceIsFine() throws Exception {
        byte[] raw = rig.bundle(5, Rig.GOOD);
        assertEquals(rig.engine.accept(raw), rig.engine.accept(raw));
        rig.tick();
        rig.engine.accept(raw);
        assertEquals(1, (int) rig.loads.get(Bundle.idOf(raw)));
    }

    /** After a save that failed half way the disk can be newer than memory, so memory must not be saved over it. */
    @Test
    public void aHalfFailedSaveIsNeverWrittenOver() throws Exception {
        int caught = 0;
        for (int at = 0; at < 12; at++) {
            Rig r = new Rig().boot();
            String first = r.engine.accept(r.bundle(1, Rig.GOOD));
            r.tick();
            r.fs.ops = 0;
            r.fs.failAt = at;
            try {
                r.engine.accept(r.bundle(9, Rig.GOOD));
            } catch (Refused expected) {
                caught++;
            }
            r.fs.failAt = Integer.MAX_VALUE;
            long onDisk = State.decode(r.fs.read(Engine.STATE, 9999)).highest;
            r.engine.confirm(first);
            r.fs.restart(SimFs.Loss.KEEP_ALL, null);
            r.boot();
            assertTrue("the counter went back, failing at " + at, r.engine.highest() >= onDisk);
        }
        assertTrue("the disk never failed", caught > 5);
    }

    @Test
    public void staleLibrariesAreRefused() {
        rig.refused(rig.bundle(1, Rig.GOOD, Bytes.sha256(new byte[1]), Rig.KEY), "full install");
    }

    /** Starting it when the OpMode stops could restart the robot between autonomous and driving. */
    @Test
    public void aPushThatMeetsAnOpModeIsDroppedAndNeverStartsLater() throws Exception {
        rig.opModeActive = true;
        String id = rig.engine.accept(rig.bundle(1, Rig.GOOD));
        assertFalse(rig.tick());
        assertEquals("failed", rig.engine.phase(id)[0]);
        assertTrue(rig.engine.phase(id)[1], rig.engine.phase(id)[1].contains("Stop it and push again"));
        rig.opModeActive = false;
        assertFalse(rig.tick());
        restart();
        assertEquals("base", rig.loaded);
        assertEquals(rig.deploy(2, Rig.GOOD), rig.loaded);
    }

    /** Asking again four times a second would never let anyone use the robot. */
    @Test
    public void aRestartThatDoesNotHappenIsNotAskedForAgain() throws Exception {
        String id = rig.engine.accept(rig.bundle(1, Rig.GOOD));
        assertTrue(rig.engine.tick());
        rig.restartDue = false;
        assertFalse(rig.engine.tick());
        assertFalse(rig.restartDue);
        assertEquals("the old code is still what runs", "base", rig.engine.running());
        assertEquals("waiting", rig.engine.phase(id)[0]);
        String next = rig.engine.accept(rig.bundle(2, Rig.GOOD));
        assertTrue("another push gets its own try", rig.tick());
        assertEquals(next, rig.loaded);
    }

    /** The Driver Station says "successfully ran" only then. */
    @Test
    public void onlyTheFirstStartOfNewCodeCountsAsOne() throws Exception {
        assertFalse(rig.engine.firstStart());
        rig.deploy(1, Rig.GOOD);
        assertTrue(rig.engine.firstStart());
        restart();
        assertFalse(rig.engine.firstStart());
        rig.deploy(2, Rig.THROWS);
        assertFalse("it did not start", rig.engine.firstStart());
    }

    @Test
    public void codeThatThrowsLeavesNoTeamCodeUntilTheNextPush() throws Exception {
        rig.deploy(1, Rig.GOOD);
        rig.engine.accept(rig.bundle(2, Rig.GOOD));
        rig.tick(); // Build 2 runs but is never confirmed.
        String broken = rig.deploy(3, Rig.THROWS);
        assertEquals("none", rig.loaded);
        assertEquals("failed", rig.engine.phase(broken)[0]);
        assertTrue(rig.engine.phase(broken)[1].contains("team code is broken"));
        assertTrue(rig.engine.phase(broken)[1].contains("No team code runs"));
        for (int i = 1; i <= 5; i++) {
            restart();
            assertEquals("none", rig.loaded);
            assertEquals("said at every start", 1 + i, rig.tells);
        }
        assertEquals(1, (int) rig.loads.get(broken));
        assertEquals(rig.deploy(4, Rig.GOOD), rig.loaded);
    }

    /** Seen on Android 7: the process of a crashed app stayed, and the code was called running after its window. */
    @Test
    public void aCrashDuringTheTrialFailsThePushAtOnce() throws Exception {
        String id = rig.engine.accept(rig.bundle(1, Rig.GOOD));
        rig.tick();
        assertTrue("its threads must end", rig.engine.crashed("oops"));
        rig.engine.confirm(id);
        assertEquals("failed", rig.engine.phase(id)[0]);
        assertTrue(rig.engine.phase(id)[1], rig.engine.phase(id)[1].startsWith("the app crashed: oops"));
        restart();
        assertEquals("none", rig.loaded);
        String good = rig.deploy(2, Rig.GOOD);
        assertFalse(rig.engine.crashed("in a match"));
        restart();
        assertEquals("confirmed code stays, as after a normal install", good, rig.loaded);
    }

    @Test
    public void codeThatKillsTheAppRunsTwiceAtMost() throws Exception {
        rig.deploy(1, Rig.GOOD);
        String killer = rig.engine.accept(rig.bundle(2, Rig.KILLS_APP));
        int starts = 0;
        try {
            rig.tick();
        } catch (SimFs.PowerCut e) {
            starts++;
        }
        while (starts < 10) {
            rig.fs.restart(SimFs.Loss.LOSE_ALL, null);
            try {
                rig.boot();
                break;
            } catch (SimFs.PowerCut e) {
                starts++;
            }
        }
        assertEquals(2, starts);
        assertEquals(2, (int) rig.loads.get(killer));
        assertEquals("none", rig.loaded);
        assertEquals("failed", rig.engine.phase(killer)[0]);
    }



    @Test
    public void aFullInstallDropsHotCodeButKeepsTheCounter() throws Exception {
        rig.deploy(9, Rig.GOOD);
        rig.install("new");
        restart();
        assertEquals("base", rig.loaded);
        rig.refused(rig.bundle(8, Rig.GOOD), "not newer");
        assertEquals(rig.deploy(10, Rig.GOOD), rig.loaded);
    }

    @Test
    public void aDamagedBundleIsAnErrorAndNotOlderCode() throws Exception {
        rig.deploy(1, Rig.GOOD);
        String two = rig.deploy(2, Rig.GOOD);
        rig.fs.damage("bundles/" + two);
        restart();
        assertEquals("none", rig.loaded);
        assertEquals(rig.deploy(3, Rig.GOOD), rig.loaded);
    }

    /** A disk error can be over at the next start. Confirmed code must still be there then. */
    @Test
    public void aReadErrorAtOneStartDoesNotCostConfirmedCode() throws Exception {
        for (String file : new String[]{Engine.STATE, null}) {
            Rig r = new Rig().boot();
            String good = r.deploy(1, Rig.GOOD);
            r.fs.unreadable = file == null ? "bundles/" + good : file;
            r.fs.restart(SimFs.Loss.KEEP_ALL, null);
            r.boot();
            assertEquals("none", r.loaded);
            r.refused(r.bundle(2, Rig.GOOD), "restart the robot first");
            r.fs.unreadable = null;
            r.fs.restart(SimFs.Loss.KEEP_ALL, null);
            r.boot();
            assertEquals(good, r.loaded);
        }
    }

    /** The same for a full disk, which stops the robot from writing the copy that it runs. */
    @Test
    public void aFullDiskAtOneStartDoesNotCostConfirmedCode() throws Exception {
        String good = rig.deploy(1, Rig.GOOD);
        rig.cannotWriteCopy = true;
        restart();
        assertEquals("none", rig.loaded);
        rig.cannotWriteCopy = false;
        restart();
        assertEquals(good, rig.loaded);
    }

    @Test
    public void aDamagedStateFileIsAnErrorAndStillRefusesOldBuilds() throws Exception {
        rig.deploy(4, Rig.GOOD);
        rig.fs.damage("state");
        restart();
        assertEquals("none", rig.loaded);
        restart();
        assertEquals("none", rig.loaded);
        rig.refused(rig.bundle(3, Rig.GOOD), "not newer");
        assertEquals(rig.deploy(5, Rig.GOOD), rig.loaded);
    }

    @Test
    public void aFullDiskAtAnyStepNeverRunsBadCode() throws Exception {
        int cases = 0;
        for (int forever = 0; forever < 2; forever++) {
            for (int at = 0; at < 60; at++) {
                Rig r = new Rig().boot();
                r.deploy(1, Rig.GOOD);
                r.fs.ops = 0;
                r.fs.failAt = at;
                r.fs.failFromThereOn = forever == 1;
                try {
                    r.engine.accept(r.bundle(2, Rig.GOOD));
                } catch (Refused e) {
                    assertTrue(e.getMessage().contains("could not store"));
                }
                r.tick();
                assertEquals(r.engine.running(), r.loaded);
                assertTrue(!r.loaded.equals("base"));
                r.confirm();
                r.fs.restart(SimFs.Loss.KEEP_ALL, null);
                r.fs.failAt = at; // The disk is still full at the next start.
                r.fs.failFromThereOn = forever == 1;
                r.boot();
                r.fs.restart(SimFs.Loss.KEEP_ALL, null);
                r.boot();
                assertTrue("lost the good code, failing at " + at, !r.loaded.equals("base"));
                r.checkConfirmedCodeStays("failing at " + at);
                cases++;
            }
        }
        System.out.println("COUNT full-disk cases: " + cases);
    }

    @Test
    public void manyLaptopsAtOnceLeaveOneClearWinner() throws Exception {
        final Random random = new Random(1);
        for (int round = 0; round < 200; round++) {
            final Rig r = new Rig().boot();
            final int n = 6;
            final byte[][] raw = new byte[n][];
            for (int i = 0; i < n; i++) raw[i] = r.bundle(1 + random.nextInt(1000) * 10 + i, Rig.GOOD);
            final CountDownLatch go = new CountDownLatch(1);
            final AtomicInteger accepted = new AtomicInteger();
            Thread[] t = new Thread[n];
            for (int i = 0; i < n; i++) {
                final byte[] mine = raw[i];
                t[i] = new Thread(new Runnable() {
                    @Override
                    public void run() {
                        try {
                            go.await();
                            r.engine.accept(mine);
                            accepted.incrementAndGet();
                            r.engine.tick();
                        } catch (Refused expected) {
                            // A newer one got there first.
                        } catch (InterruptedException e) {
                            throw new AssertionError(e);
                        }
                    }
                });
                t[i].start();
            }
            go.countDown();
            for (Thread x : t) x.join();
            r.tick();
            long newest = 0;
            String winner = null;
            for (byte[] b : raw) {
                Bundle open = Bundle.open(b, r.keys);
                if (open.build > newest) {
                    newest = open.build;
                    winner = open.id;
                }
            }
            assertEquals(winner, r.loaded);
            assertTrue(accepted.get() >= 1);
        }
        System.out.println("COUNT concurrent deploy rounds: 200 with 6 laptops each");
    }

    /** Found in review: the next start with working storage runs it, so "failed" must not sound final. */
    @Test
    public void storageFailingAtTheStartSaysItMayStillRun() throws Exception {
        Rig r = new Rig().boot();
        r.opModeActive = true;
        String id = r.engine.accept(r.bundle(1, Rig.GOOD));
        r.fs.restart(SimFs.Loss.KEEP_ALL, null);
        r.fs.failAt = 3; // After the two folders and their sync: the first write of the state.
        r.fs.failFromThereOn = true;
        r.boot();
        assertEquals("none", r.loaded);
        String why = r.engine.phase(id)[1];
        assertTrue(why, why.contains("After a restart it may run"));
        r.fs.restart(SimFs.Loss.KEEP_ALL, null);
        r.boot();
        assertEquals("and it does", id, r.loaded);
    }

    /** An OpMode starts just after the push was stored, and then dropping the push fails. */
    @Test
    public void aStoredPushThatCannotBeDroppedIsNotCalledWaiting() throws Exception {
        Rig r = new Rig().boot();
        String id = r.engine.accept(r.bundle(1, Rig.GOOD));
        r.opModeActive = true;
        r.fs.failAt = r.fs.ops;
        r.fs.failFromThereOn = true;
        r.tick();
        String[] phase = r.engine.phase(id);
        assertEquals("failed", phase[0]);
        assertTrue(phase[1], phase[1].contains("After a restart it may run"));
        r.fs.restart(SimFs.Loss.KEEP_ALL, null);
        r.boot();
        assertEquals("and it does", id, r.loaded);
    }
}
