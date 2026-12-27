package com.kalipso.kload.cli;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.kalipso.kload.Bytes;
import com.kalipso.kload.Engine;
import com.kalipso.kload.Keys;
import java.nio.file.Path;
import java.security.PrivateKey;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The status command against the real engine on a real folder. It must never say "up to date" when it can't know. */
public class StatusTest {
    private static final String LIBS = Bytes.sha256("libs".getBytes(Bytes.UTF8));
    @Rule public final TemporaryFolder tmp = new TemporaryFolder();
    private FakeRobot robot;
    private PrivateKey key;

    @Before
    public void start() throws Exception {
        Path file = tmp.getRoot().toPath().resolve("home/signing.key");
        String line = KeyFile.create(file, "test-laptop");
        key = KeyFile.read(file);
        robot = new FakeRobot(tmp.getRoot().toPath().resolve("robot"), Keys.parse(line), LIBS);
        robot.installed = list("A.java", "one").getBytes(Bytes.UTF8);
        robot.start();
    }

    @After
    public void stop() throws Exception {
        robot.close();
    }

    private static String list(String... namesAndTexts) {
        StringBuilder b = new StringBuilder("sources 1\n");
        for (int i = 0; i < namesAndTexts.length; i += 2) {
            b.append(Bytes.sha256(namesAndTexts[i + 1].getBytes(Bytes.UTF8))).append(' ').append(namesAndTexts[i]).append('\n');
        }
        return b.append("end\n").toString();
    }

    private Adb adb() throws Exception {
        return new Adb(Script.write(tmp.newFolder().toPath().resolve("adb"),
                "FAKE_ROOT='" + Script.path(robot.shared) + "' FAKE_MODE=ok exec " + Script.ADB + " \"$@\""), null);
    }

    private List<String> status(String libs, String mine) throws Exception {
        Status s = new Status(adb());
        s.answerSeconds = 3;
        return s.run(libs, mine);
    }

    private void cantTell(String why) throws Exception {
        try {
            fail("it said " + status(LIBS, list("A.java", "one")));
        } catch (Deploy.Stop e) {
            assertEquals(Deploy.NO_ANSWER, e.code);
            assertTrue(e.getMessage(), e.getMessage().startsWith("CAN'T TELL") && e.getMessage().contains(why));
        }
    }

    private void send(String sources) throws Exception {
        Map<String, byte[]> files = new HashMap<>();
        files.put("code.jar", new byte[100]);
        if (sources != null) files.put(Engine.SOURCES, sources.getBytes(Bytes.UTF8));
        Deploy d = new Deploy(adb(), x -> { });
        d.answerSeconds = 5;
        d.run(LIBS, "", () -> files, key);
    }

    @Test
    public void itNamesEveryDifferentFile() throws Exception {
        assertTrue(status(LIBS, list("A.java", "one")).contains(Status.SAME));
        send(list("A.java", "one", "B.java", "two", "Old.java", "x"));
        assertTrue(status(LIBS, list("A.java", "one", "B.java", "two", "Old.java", "x")).contains(Status.SAME));
        List<String> said = status(LIBS, list("A.java", "one", "B.java", "edited", "New.java", "y"));
        assertEquals(said.toString(), 5, said.size());
        assertEquals("3 FILES NOT ON THE ROBOT YET:", said.get(1));
        assertEquals("  changed  B.java", said.get(2));
        assertEquals("  added    New.java", said.get(3));
        assertEquals("  deleted  Old.java", said.get(4));
    }

    @Test
    public void anAppThatIsGoneIsNotBelieved() throws Exception {
        robot.close(); // Its status file stays.
        cantTell("did not answer");
        robot.start();
        assertTrue(status(LIBS, list("A.java", "one")).contains(Status.SAME));
    }

    /** The files are the same as in the running code, but the next start brings other code. */
    @Test
    public void aPushThatWaitsIsNotCalledUpToDate() throws Exception {
        java.nio.file.Files.createDirectories(robot.shared.resolve("taken/x")); // The robot is busy with it.
        try {
            List<String> said = status(LIBS, list("A.java", "one"));
            assertTrue(said.toString(), said.get(1).startsWith("ANOTHER PUSH IS WAITING") && !said.contains(Status.SAME));
        } finally {
            java.nio.file.Files.delete(robot.shared.resolve("taken/x"));
        }
        assertTrue(status(LIBS, list("A.java", "one")).contains(Status.SAME));
    }

    @Test
    public void afterAFailedPushItSaysThatNothingRunsAndWhy() throws Exception {
        robot.codeThrows = true;
        try {
            send(list("A.java", "two"));
            fail();
        } catch (Deploy.Stop e) {
            assertEquals(Deploy.FAILED, e.code);
        }
        List<String> said = status(LIBS, list("A.java", "two"));
        assertEquals(said.toString(), 1, said.size());
        assertTrue(said.toString(), said.get(0).startsWith("PUSH FAILED. The robot runs no team code.") && said.get(0).contains("TeamCode is broken"));
    }

    @Test
    public void codeWithoutAListIsNotCalledUpToDate() throws Exception {
        send(null);
        cantTell("no list");
    }

    @Test
    public void aChangedLibraryIsNotCalledUpToDate() throws Exception {
        List<String> said = status(Bytes.sha256(new byte[3]), list("A.java", "one"));
        assertTrue(said.toString(), said.get(1).startsWith("NEEDS A NORMAL INSTALL") && !said.contains(Status.SAME));
    }

    @Test
    public void aListThatWasCutOffIsNotUsed() {
        String whole = list("A.java", "one", "B.java", "two");
        assertEquals(2, Status.files(whole).size());
        for (int n = 0; n < whole.length(); n++) assertEquals(null, Status.files(whole.substring(0, n)));
    }
}
