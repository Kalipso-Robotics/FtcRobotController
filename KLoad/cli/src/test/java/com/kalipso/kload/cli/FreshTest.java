package com.kalipso.kload.cli;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.kalipso.kload.Bytes;
import com.kalipso.kload.Engine;
import com.kalipso.kload.Keys;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.PrivateKey;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** Logs of older code must never be handed over as logs of this code. */
public class FreshTest {
    private static final String LIBS = Bytes.sha256("libs".getBytes(Bytes.UTF8)), ONE = list("one"), TWO = list("two");
    @Rule public final TemporaryFolder tmp = new TemporaryFolder();
    private FakeRobot robot;
    private PrivateKey key;
    private Path logs, into;

    @Before
    public void start() throws Exception {
        Path root = tmp.getRoot().toPath(), file = root.resolve("home/signing.key");
        String line = KeyFile.create(file, "test-laptop");
        key = KeyFile.read(file);
        robot = new FakeRobot(root.resolve("robot"), Keys.parse(line), LIBS);
        robot.installed = ONE.getBytes(Bytes.UTF8);
        robot.start();
        logs = robot.shared.resolveSibling("RobotLogs");
        into = root.resolve("into");
    }

    @After
    public void stop() throws Exception {
        robot.close();
    }

    private static String list(String text) {
        return "sources 1\n" + Bytes.sha256(text.getBytes(Bytes.UTF8)) + " A.java\nend\n";
    }

    private Adb adb() throws Exception {
        return new Adb(Script.write(tmp.newFolder().toPath().resolve("adb"),
                "FAKE_ROOT='" + Script.path(robot.shared) + "' FAKE_MODE=ok exec " + Script.ADB + " \"$@\""), null);
    }

    private String send(String sources) throws Exception {
        Map<String, byte[]> files = new HashMap<>();
        files.put("code.jar", new byte[100]);
        files.put(Engine.SOURCES, sources.getBytes(Bytes.UTF8));
        Deploy d = new Deploy(adb(), x -> { });
        d.answerSeconds = 5;
        return d.run(LIBS, "", () -> files, key);
    }

    private void push(String sources) throws Exception {
        String id = send(sources);
        Adb adb = adb();
        adb.choose();
        assertTrue(Fresh.remember(adb, id));
    }

    private void write(String name, String text) throws Exception {
        Files.createDirectories(logs);
        Files.write(logs.resolve(name), text.getBytes(Bytes.UTF8));
    }

    private String fetch(String mine) throws Exception {
        Adb adb = adb();
        return Fresh.fetch(adb, new Status(adb), LIBS, mine, into);
    }

    /** The one folder it made. */
    private Path folder() {
        assertEquals(1, into.toFile().list().length);
        return into.resolve(into.toFile().list()[0]);
    }

    private String read(String name) throws Exception {
        return new String(Files.readAllBytes(folder().resolve(name)), Bytes.UTF8);
    }

    @Test
    public void onlyLogsWrittenSinceThePushAreFetched() throws Exception {
        write("old.csv", "a\n1\n");
        write("both.csv", "a,b\n1,1\n");
        write("shorter.csv", "a\n1\n");
        push(TWO);
        write("new.csv", "a\n2\n");
        write("both.csv", "a,b\n1,1\n2,2\n");
        write("shorter.csv", "a\n");
        write("Logcat.txt", "the team's own");
        Files.createDirectories(logs.resolve("day1"));
        String said = fetch(TWO);
        assertTrue(said, said.contains("LOGS ARE CURRENT") && said.contains("1 log file "));
        String all = said.replaceAll("\\s+", " ");
        assertTrue(all, all.contains("older code started them: [both.csv, shorter.csv]") && all.contains("Logcat.txt") && all.contains("day1"));
        assertEquals("[VERDICT.txt, logcat.txt, new.csv]", new java.util.TreeSet<>(java.util.Arrays.asList(folder().toFile().list())).toString());
        assertEquals("a\n2\n", read("new.csv"));
        assertTrue(read(Fresh.VERDICT).startsWith("CURRENT"));
    }

    @Test
    public void aRestartWhileFetchingIsNotCurrentAndOneBeforeItIsTold() throws Exception {
        push(TWO);
        Files.write(robot.shared.resolveSibling("pids"), "4321\n999\n".getBytes(Bytes.UTF8));
        try {
            fail(fetch(TWO));
        } catch (Deploy.Stop e) {
            assertTrue(e.getMessage(), e.code == Deploy.NO_ANSWER && e.getMessage().contains("restarted while"));
        }
        assertTrue(read(Fresh.VERDICT).startsWith("UNKNOWN"));
        String said = fetch(TWO).replaceAll("\\s+", " "); // The app is 999 since then.
        assertTrue(said, said.contains("LOGS ARE CURRENT") && said.contains("The app restarted since the push"));
    }

    /** At each adb call, from that one on nothing gets through. */
    @Test
    public void aLinkThatBreaksNeverLeavesCurrentLogs() throws Exception {
        push(TWO);
        write("new.csv", "2\n");
        for (int at = 1; at < 40; at++) {
            into = tmp.newFolder().toPath();
            Adb adb = new Adb(Script.write(tmp.newFolder().toPath().resolve("adb"), "FAKE_ROOT='" + Script.path(robot.shared) + "' FAKE_LOSE='" + at
                    + " before' FAKE_CALLS='" + Script.path(tmp.getRoot().toPath().resolve("calls" + at)) + "' FAKE_MODE=ok exec " + Script.ADB + " \"$@\""), null);
            Status s = new Status(adb);
            s.answerSeconds = 1;
            try {
                Fresh.fetch(adb, s, LIBS, TWO, into);
                assertTrue("it never broke", at > 8);
                return;
            } catch (Deploy.Stop e) {
                assertEquals(Deploy.NO_ANSWER, e.code);
            }
            if (into.toFile().list().length > 0) assertTrue("call " + at, read(Fresh.VERDICT).startsWith("UNKNOWN"));
        }
        fail("it always broke");
    }

    @Test
    public void theFirstLogEverIsFetched() throws Exception {
        push(TWO); // There is no log folder yet.
        write("new.csv", "2\n");
        fetch(TWO);
        assertEquals("2\n", read("new.csv"));
    }

    @Test
    public void codeEditedAfterThePushMakesTheLogsOld() throws Exception {
        push(ONE);
        write("new.csv", "1\n");
        try {
            fail(fetch(TWO));
        } catch (Deploy.Stop e) {
            assertEquals(Deploy.FAILED, e.code);
            assertTrue(e.getMessage(), e.getMessage().startsWith("OLD CODE") && e.getMessage().contains("changed  A.java"));
        }
        assertTrue(read(Fresh.VERDICT).startsWith("OLD CODE"));
    }

    /** The note is from the push before, so files of that push would look new. */
    @Test
    public void aNoteOfAnotherPushIsNotUsed() throws Exception {
        push(ONE);
        write("old.csv", "1\n");
        send(TWO);
        String said = fetch(TWO);
        assertTrue(said, said.contains("push again"));
        assertFalse(Files.exists(folder().resolve("old.csv")));
    }

    @Test
    public void afterANormalInstallNoOtherFileIsCalledNew() throws Exception {
        write("old.csv", "1\n");
        String said = fetch(ONE);
        assertTrue(said, said.contains("Only logcat.txt"));
        assertFalse(Files.exists(folder().resolve("old.csv")));
    }

    @Test
    public void aRobotListIsReadAndBadNamesAreSkipped() {
        String list = "total 8\ndrwxrwx--x 2 10050 1015 4096 2026-12-27 10:00 sub\n"
                + "-rw-rw---- 1 10050 1015 123 2026-12-27 10:00 ShotLog_2026_12_27__10_00_00_000.csv\n"
                + "-rw-rw---- 1 10050 1015 5 2026-12-27 10:00 ..\\x.csv\nend\n";
        List<String> skipped = new ArrayList<>();
        Map<String, Long> files = Fresh.files(new Adb.Result(0, list), skipped);
        assertEquals("{ShotLog_2026_12_27__10_00_00_000.csv=123}", files.toString());
        assertTrue(skipped.toString(), skipped.size() == 2 && skipped.get(0).endsWith(" sub") && skipped.get(1).equals("..\\x.csv"));
        assertEquals(null, Fresh.files(new Adb.Result(0, list.substring(0, list.length() - 4)), skipped));
    }
}
