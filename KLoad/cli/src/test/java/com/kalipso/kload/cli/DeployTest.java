package com.kalipso.kload.cli;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.kalipso.kload.Bundle;
import com.kalipso.kload.Bytes;
import com.kalipso.kload.Desk;
import com.kalipso.kload.Keys;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.NoSuchFileException;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.security.PrivateKey;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.stream.Stream;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The real deploy command, a stand-in for adb, and the real engine on a real folder. */
public class DeployTest {
    private static final String LIBS = Bytes.sha256("libs".getBytes(Bytes.UTF8));

    @Rule
    public final TemporaryFolder tmp = new TemporaryFolder();
    private final List<String> said = Collections.synchronizedList(new ArrayList<>());
    private FakeRobot robot;
    private PrivateKey key;
    private String line;

    @Before
    public void start() throws Exception {
        Path file = tmp.getRoot().toPath().resolve("home/signing.key");
        line = KeyFile.create(file, "test-laptop");
        key = KeyFile.read(file);
        robot = new FakeRobot(tmp.getRoot().toPath().resolve("robot"), Keys.parse(line), LIBS).start();
    }

    @After
    public void stop() throws Exception {
        robot.close();
    }

    private Deploy deploy(String mode) throws IOException {
        // The mode goes in a small wrapper, because a test can't change its own environment.
        String sh = Script.write(tmp.newFolder().toPath().resolve("adb"),
                "FAKE_ROOT='" + Script.path(robot.shared) + "' FAKE_MODE=" + mode + " exec " + Script.ADB + " \"$@\"");
        Deploy d = new Deploy(new Adb(sh, null), said::add);
        d.answerSeconds = 3;
        d.pushSeconds = 2;
        d.confirm = true;
        return d;
    }

    private String send(Deploy d) throws Exception {
        return d.run(LIBS, "test", () -> Collections.singletonMap("code.jar", new byte[5000]), key);
    }

    private Deploy.Stop stops(int code, Deploy d) throws Exception {
        try {
            send(d);
            fail("it claimed success");
            return null;
        } catch (Deploy.Stop e) {
            assertEquals(e.getMessage(), code, e.code);
            return e;
        }
    }

    private long inboxFiles() throws IOException {
        try (Stream<Path> s = Files.list(robot.shared.resolve("inbox"))) {
            return s.count();
        }
    }

    @Test
    public void itSaysDoneOnlyWhenTheRobotRunsThatBundle() throws Exception {
        String id = send(deploy("ok"));
        assertEquals(id, robot.loaded);
        // From the robot's own log. On a busy laptop the trial can be over before the laptop asks.
        String log = new String(Files.readAllBytes(robot.shared.resolve("log.txt")), Bytes.UTF8);
        int trial = log.indexOf(": trial"), confirmed = log.indexOf(": confirmed");
        assertTrue(log, trial > 0 && trial < confirmed);
        assertEquals("confirmed", said.get(said.size() - 1));
        robot.close();
        robot.start();
        assertEquals("still there after a restart", id, robot.loaded);
    }

    /** The laptop does it, because Android takes 5 s, and some time may never. */
    @Test
    public void anAppThatStaysDownIsStartedAgain() throws Exception {
        Path bin = tmp.newFolder().toPath(), started = bin.resolve("started");
        robot.downUntil = started;
        Script.write(bin.resolve("pidof"), "exit 1");
        Script.write(bin.resolve("am"), "echo \"$@\" > '" + Script.path(started) + "'");
        String sh = Script.write(bin.resolve("adb"), "PATH='" + Script.path(bin) + "':$PATH FAKE_ROOT='" + Script.path(robot.shared)
                + "' FAKE_MODE=ok exec " + Script.ADB + " \"$@\"");
        Deploy d = new Deploy(new Adb(sh, null), said::add);
        d.answerSeconds = 10;
        assertEquals(send(d), robot.loaded);
        assertTrue(new String(Files.readAllBytes(started), Bytes.UTF8).startsWith("start -n com.qualcomm.ftcrobotcontroller/"));
    }

    @Test
    public void oldAdbLineEndingsWork() throws Exception {
        assertEquals(send(deploy("crlf")), robot.loaded);
    }

    @Test
    public void aBrokenLinkNeverCountsAsDone() throws Exception {
        String good = send(deploy("ok"));
        for (String mode : new String[]{"cut", "hang"}) {
            stops(Deploy.NO_ANSWER, deploy(mode));
            assertEquals(mode, good, robot.loaded);
        }
        for (String mode : new String[]{"cut-quietly", "flip"}) {
            stops(Deploy.FAILED, deploy(mode));
            assertEquals(mode, good, robot.loaded);
        }
        assertEquals(0, inboxFiles());
    }

    /**
     * Found in review: when the link broke at the wrong moment, the laptop said things that were not
     * true. This breaks it at every adb call in every way, and compares what it says with the robot.
     */
    @Test
    public void whateverBreaksItNeverSaysSomethingFalse() throws Exception {
        ExecutorService pool = Executors.newFixedThreadPool(8);
        List<Future<String>> all = new ArrayList<>();
        List<String> scripts = new ArrayList<>();
        List<FakeRobot> robots = new ArrayList<>();
        List<String> names = new ArrayList<>();
        Keys keys = Keys.parse(line);
        for (int call = 1; call <= 9; call++) {
            for (String how : new String[]{"before", "after", "once"}) {
                for (String opMode : new String[]{"none", "ignores", "stops"}) {
                    Path dir = tmp.newFolder().toPath();
                    FakeRobot r = new FakeRobot(dir, keys, LIBS).start();
                    r.opMode = !opMode.equals("none");
                    r.stubborn = opMode.equals("ignores");
                    scripts.add(Script.write(dir.resolve("adb"), "FAKE_ROOT='" + Script.path(r.shared) + "' FAKE_LOSE='" + call + " " + how
                            + "' FAKE_CALLS='" + Script.path(dir) + "/calls' exec " + Script.ADB + " \"$@\""));
                    robots.add(r);
                    names.add(opMode + ", call " + call + " " + how);
                }
            }
        }
        Set<String> seen = new TreeSet<>();
        for (int i = 0; i < robots.size(); i++) {
            final FakeRobot r = robots.get(i);
            final String sh = scripts.get(i);
            final String name = names.get(i);
            all.add(pool.submit(() -> claimIsTrue(r, sh, name)));
        }
        for (Future<String> f : all) seen.add(f.get());
        pool.shutdown();
        for (FakeRobot r : robots) r.close();
        System.out.println("COUNT broken links: " + all.size() + ", different answers: " + seen.size());
        assertTrue(seen.toString(), seen.size() >= 6);
    }

    private String claimIsTrue(FakeRobot r, String sh, String name) throws Exception {
        Deploy d = new Deploy(new Adb(sh, null), x -> { });
        d.answerSeconds = 2;
        d.confirm = !name.endsWith("once");
        String said;
        try {
            assertEquals(name, d.run(LIBS, "", () -> Collections.singletonMap("code.jar", new byte[500]), key), r.loaded);
            return "ok";
        } catch (Deploy.Stop e) {
            said = e.getMessage();
        }
        boolean runsNow = r.loaded.length() == 64;
        if (said.contains("still waiting")) {
            assertFalse(name + ": " + said, runsNow);
            r.opMode = false;
            // The sentence gives no time, and a busy Windows machine needs more than a second to check and load it.
            for (long end = System.nanoTime() + 15_000_000_000L; r.loaded.equals("base") && System.nanoTime() < end; ) Thread.sleep(20);
            if (r.loaded.equals("base")) fail(name + ": it promised to start. The robot says [" + ClaimTest.answers(r.shared) + "]");
            return "waiting";
        }
        if (said.contains("can't tell")) return "can't tell";
        if (said.contains("Your new code started")) {
            assertTrue(name + ": " + said, runsNow);
            return "started";
        }
        r.opMode = false;
        Thread.sleep(800);
        assertEquals(name + ": " + said, "base", r.loaded);
        return said.replaceAll("[0-9]+", "").substring(0, 20);
    }

    /** Found in review: "I took the upload back" could be said while the robot was already reading it. */
    @Test
    public void whatALaptopTakesBackNeverRuns() throws Exception {
        java.util.Random random = new java.util.Random(1);
        int back = 0;
        for (int i = 1; i <= 120; i++) {
            byte[] raw = Bundle.sign(i, LIBS, "", Collections.singletonMap("code.jar", new byte[200_000]), key);
            String id = Bundle.idOf(raw);
            Path inbox = robot.shared.resolve("inbox/" + Desk.inboxName(id, FakeRobot.APP));
            Files.write(robot.shared.resolve("upload/" + id), raw);
            Files.move(robot.shared.resolve("upload/" + id), inbox);
            Thread.sleep(random.nextInt(25));
            // The robot runs Linux, where only one of rm and the robot's rename can win. On a Mac
            // both can, so here the laptop takes the file back with a rename too.
            boolean mine = true;
            try {
                Files.move(inbox, robot.shared.resolve("upload/back"), StandardCopyOption.ATOMIC_MOVE);
            } catch (NoSuchFileException theRobotHasIt) {
                mine = false;
            }
            Thread.sleep(45);
            if (mine) {
                back++;
                assertNotEquals(id, robot.loaded);
            }
        }
        assertTrue("both sides must win sometimes: " + back, back > 5 && back < 115);
    }

    @Test
    public void noRobotOrTwoRobotsIsExplained() throws Exception {
        assertTrue(stops(Deploy.NO_ANSWER, deploy("nobody")).getMessage().contains("192.168.43.1"));
        assertTrue(stops(Deploy.NO_ANSWER, deploy("offline")).getMessage().contains("robot1 is offline"));
        assertTrue(stops(Deploy.NO_ANSWER, deploy("two")).getMessage().contains("-Pkload.serial"));
    }

    @Test
    public void aPushStopsTheOpModeAndSaysWhichOne() throws Exception {
        robot.opMode = true;
        robot.downUntil = robot.root.resolve("up"); // A restart takes seconds on a robot, so the laptop can read the answer before it.
        Deploy d = deploy("ok");
        d.answerSeconds = 10;
        Future<String> id = Executors.newSingleThreadExecutor().submit(() -> send(d));
        for (int i = 0; i < 400 && !said.contains("stopping: TeleOp Blue"); i++) Thread.sleep(20);
        assertFalse(robot.opMode);
        Files.createFile(robot.downUntil);
        assertEquals(id.get(), robot.loaded);
        assertEquals("TeleOp Blue", d.stopped);
        send(d);
        assertEquals("this one stopped nothing", null, d.stopped);
    }

    /** Given up, and it can't start by itself when the OpMode ends. */
    @Test
    public void anOpModeThatDoesNotStopIsAnError() throws Exception {
        robot.opMode = robot.stubborn = true;
        Deploy.Stop e = stops(Deploy.FAILED, deploy("ok"));
        assertTrue(e.getMessage(), e.getMessage().startsWith("PUSH FAILED") && e.getMessage().contains("\"TeleOp Blue\" did not stop"));
        assertEquals("it did not stop, so don't say that", null, e.stopped);
        robot.opMode = false;
        Thread.sleep(500);
        assertEquals("base", robot.loaded);
        assertEquals(send(deploy("ok")), robot.loaded);
    }

    @Test
    public void itOnlyWaitsForTheHealthWindowIfAsked() throws Exception {
        robot.healthyMs = 60_000;
        Deploy d = deploy("ok");
        d.confirm = false;
        assertEquals(send(d), robot.loaded);
        assertFalse(d.confirmed);
        assertTrue(stops(Deploy.NO_ANSWER, deploy("ok")).getMessage().startsWith("Your new code started"));
    }

    @Test
    public void brokenCodeIsReportedWithItsReason() throws Exception {
        robot.codeThrows = true;
        Deploy.Stop e = stops(Deploy.FAILED, deploy("ok"));
        assertTrue(e.getMessage(), e.getMessage().startsWith("PUSH FAILED") && e.getMessage().contains("TeamCode is broken"));
        assertEquals("none", robot.loaded);
    }

    @Test
    public void anAppThatIsNotThereIsNoticedAndTheUploadIsTakenBack() throws Exception {
        robot.close(); // The status file is still there, but nobody is home.
        Deploy.Stop e = stops(Deploy.NO_ANSWER, deploy("ok"));
        assertTrue(e.getMessage(), e.getMessage().contains("took the upload back"));
        assertEquals(0, inboxFiles());
        Files.delete(robot.shared.resolve("status"));
        assertTrue(stops(Deploy.NO_ANSWER, deploy("ok")).getMessage().contains("installed with K Load"));
        robot.start();
    }

    /** The real "rm" fails on a file the robot already took. With "rm -f" the laptop would say it took it back. */
    @Test
    public void anUploadTheRobotAlreadyTookIsNotCalledTakenBack() throws Exception {
        robot.close();
        String said = stops(Deploy.NO_ANSWER, deploy("taken")).getMessage();
        assertFalse(said, said.contains("took the upload back"));
        assertTrue(said, said.contains("can't tell which code will run"));
        robot.start();
    }

    @Test
    public void otherLibrariesNeedAFullInstall() throws Exception {
        try {
            deploy("ok").run(Bytes.sha256(new byte[9]), "", () -> Collections.singletonMap("code.jar", new byte[1]), key);
            fail();
        } catch (Deploy.Stop e) {
            assertTrue(e.getMessage().contains("normal install"));
        }
    }

    @Test
    public void twoLaptopsAtOnceEndWithOneAnswerEach() throws Exception {
        final List<String> done = Collections.synchronizedList(new ArrayList<>());
        final List<Integer> stopped = Collections.synchronizedList(new ArrayList<>());
        // All scripts are written before any thread starts. Linux won't run a file that a process
        // started a moment ago still holds open for writing.
        Deploy[] laptops = {deploy("ok"), deploy("ok"), deploy("ok")};
        Thread[] t = new Thread[laptops.length];
        for (int i = 0; i < t.length; i++) {
            final Deploy d = laptops[i];
            d.answerSeconds = 10;
            t[i] = new Thread(() -> {
                try {
                    done.add(send(d));
                } catch (Deploy.Stop e) {
                    stopped.add(e.code);
                } catch (Exception e) {
                    throw new AssertionError(e);
                }
            });
            t[i].start();
        }
        for (Thread x : t) x.join();
        assertTrue("somebody won", done.contains(robot.loaded));
        assertEquals(t.length, done.size() + stopped.size());
        // The robot passes on "replaced" over one restart. With three pushes in a third of a second the first laptop
        // can miss it, and then it must say that it does not know.
        for (int code : stopped) assertTrue("exit " + code, code == Deploy.FAILED || code == Deploy.NO_ANSWER);
    }

    @Test
    public void aStoppedKeygenIsExplainedAndLeavesNoHalfKey() throws Exception {
        Path empty = tmp.newFolder().toPath().resolve("signing.key");
        Files.createFile(empty);
        try {
            KeyFile.create(empty, "x");
            fail();
        } catch (IOException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("Delete it"));
        }
        Files.delete(empty);
        KeyFile.create(empty, "x");
        KeyFile.read(empty);
        assertFalse(Files.exists(empty.resolveSibling("signing.key.new")));
    }

    @Test
    public void aHomeFolderInGitOnlyTakesAnIgnoredKey() throws Exception {
        Path home = tmp.newFolder().toPath();
        assertEquals(0, new ProcessBuilder("git", "init", "-q", home.toString()).start().waitFor());
        String before = System.getProperty("user.home");
        System.setProperty("user.home", home.toString());
        try {
            Path key = home.resolve(".kload/signing.key");
            try {
                KeyFile.create(key, "x");
                fail("it would be committed");
            } catch (IOException e) {
                assertTrue(e.getMessage(), e.getMessage().contains(".gitignore"));
            }
            Files.write(home.resolve(".gitignore"), ".kload/\n".getBytes(Bytes.UTF8));
            KeyFile.create(key, "x");
        } finally {
            System.setProperty("user.home", before);
        }
    }

    @Test
    public void twoKeysWithOneNameStopTheBuildNotTheRobot() throws Exception {
        Path dir = tmp.newFolder().toPath();
        String two = KeyFile.create(dir.resolve("1"), "laptop") + "\n" + KeyFile.create(dir.resolve("2"), "laptop") + "\n";
        Files.write(dir.resolve("kload.keys"), two.getBytes(Bytes.UTF8));
        String[] args = {"libs", "--hot", "org.team", "--classes", dir.toString(), "--fixed", dir.toString(),
                "--out", dir.resolve("out/kload.libs").toString(), "--keys", dir.resolve("kload.keys").toString()};
        assertEquals(1, Main.run(args));
        Files.write(dir.resolve("kload.keys"), two.replaceFirst("laptop", "other").getBytes(Bytes.UTF8));
        assertEquals(0, Main.run(args));
    }

    @Test
    public void aKeyNeverGoesIntoARepoOrOverAnotherKey() throws Exception {
        Path repo = tmp.newFolder("repo").toPath();
        Files.createDirectory(repo.resolve(".git"));
        for (Path bad : Arrays.asList(repo.resolve("sub/signing.key"), tmp.getRoot().toPath().resolve("home/signing.key"))) {
            try {
                KeyFile.create(bad, "x");
                fail();
            } catch (IOException e) {
                assertTrue(e.getMessage().contains("repo") || e.getMessage().contains("overwrite"));
            }
        }
    }

    @Test
    public void theFingerprintSeesContentNotNames() throws Exception {
        Path a = tmp.newFile("a.jar").toPath(), b = tmp.newFile("b.jar").toPath(), c = tmp.newFile("c.jar").toPath();
        Files.write(a, new byte[]{1});
        Files.write(b, new byte[]{2});
        Files.write(c, new byte[]{1});
        assertEquals(Pack.fingerprint(Arrays.asList(a, b)), Pack.fingerprint(Arrays.asList(b, c)));
        Files.write(b, new byte[]{3});
        assertNotEquals(Pack.fingerprint(Arrays.asList(a, b)), Pack.fingerprint(Arrays.asList(a)));
    }
}
