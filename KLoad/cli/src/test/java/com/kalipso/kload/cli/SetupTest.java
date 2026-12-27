package com.kalipso.kload.cli;

import static org.junit.Assert.*;

import com.kalipso.kload.*;
import java.io.*;
import java.nio.channels.*;
import java.nio.file.*;
import java.util.*;
import java.util.concurrent.TimeUnit;
import org.junit.*;
import org.junit.rules.TemporaryFolder;

/** A laptop gets ready by itself, and the private half never leaves its home folder. */
public class SetupTest {
    @Rule
    public final TemporaryFolder tmp = new TemporaryFolder();
    private Path list;

    @Before
    public void start() {
        list = tmp.getRoot().toPath().resolve("repo/assets/kload.keys");
    }

    private Path key(String laptop) {
        return tmp.getRoot().toPath().resolve(laptop + "/.kload/signing.key");
    }

    private String text(Path p) throws IOException {
        return new String(Files.readAllBytes(p), "UTF-8");
    }

    private boolean trusted(String laptop) throws Exception {
        byte[] raw = Bundle.sign(1, Bytes.sha256(new byte[1]), "", Collections.singletonMap("code.jar", new byte[9]), KeyFile.read(key(laptop)));
        try {
            Bundle.open(raw, Keys.parse(text(list)));
            return true;
        } catch (Refused e) {
            assertTrue(e.getMessage(), e.getMessage().contains("does not trust this laptop"));
            return false;
        }
    }

    @Test
    public void twoLaptopsGetReadyByThemselves() throws Exception {
        assertTrue(Setup.run(key("a"), list, null));
        assertTrue(trusted("a"));
        String one = text(list);
        assertFalse("a second build changes nothing", Setup.run(key("a"), list, null));
        assertEquals(one, text(list));
        assertTrue(Setup.run(key("b"), list, null));
        assertTrue(trusted("a") && trusted("b"));
        assertFalse(text(list).contains(text(key("a"))));
        assertFalse("nothing about the owner", text(list).contains(System.getProperty("user.name") + " "));
    }

    @Test
    public void anotherRepoGetsTheSameLaptop() throws Exception {
        Setup.run(key("a"), list, null);
        list = tmp.getRoot().toPath().resolve("other/assets/kload.keys");
        assertTrue(Setup.run(key("a"), list, null));
        assertTrue(trusted("a"));
    }

    @Test
    public void aListWithoutALastNewlineStaysReadable() throws Exception {
        Setup.run(key("a"), list, null);
        Files.write(list, text(list).trim().getBytes("UTF-8"));
        Setup.run(key("b"), list, null);
        assertTrue(trusted("a") && trusted("b"));
    }

    @Test
    public void aRemovedLaptopIsOut() throws Exception {
        Setup.run(key("a"), list, null);
        String line = text(key("a").resolveSibling("signing.pub"));
        Setup.run(key("b"), list, null);
        Files.write(list, text(list).replace(line, "").getBytes("UTF-8"));
        assertTrue(trusted("b"));
        assertFalse(trusted("a"));
    }

    @Test
    public void newLinesNeedNoFullInstallButOtherAssetsDo() throws Exception {
        Setup.run(key("a"), list, null);
        List<Path> assets = Collections.singletonList(list.getParent());
        String before = Pack.fingerprint(assets);
        Setup.run(key("b"), list, null);
        assertEquals(before, Pack.fingerprint(assets));
        Files.write(list.resolveSibling("model.bin"), new byte[3]);
        assertNotEquals(before, Pack.fingerprint(assets));
    }

    @Test
    public void gitKeepsBothWhenTwoPeopleAddALaptop() throws Exception {
        Path repo = tmp.getRoot().toPath().resolve("repo");
        Files.createDirectories(repo);
        git(repo, "init", "-q", "-b", "main");
        Setup.run(key("a"), list, null);
        save(repo);
        git(repo, "checkout", "-q", "-b", "other");
        Setup.run(key("b"), list, null);
        save(repo);
        git(repo, "checkout", "-q", "main");
        Setup.run(key("c"), list, null);
        save(repo);
        git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "merge", "-q", "--no-edit", "other");
        assertTrue(trusted("a") && trusted("b") && trusted("c"));
    }

    @Test
    public void aShutOutLaptopStaysOutAfterAMerge() throws Exception {
        Path repo = tmp.getRoot().toPath().resolve("repo");
        Files.createDirectories(repo);
        git(repo, "init", "-q", "-b", "main");
        Setup.run(key("a"), list, null);
        Setup.run(key("lost"), list, null);
        save(repo);
        git(repo, "checkout", "-q", "-b", "other");
        Setup.run(key("b"), list, null);
        save(repo);
        git(repo, "checkout", "-q", "main");
        String line = text(key("lost").resolveSibling("signing.pub"));
        Files.write(list, text(list).replace(line.trim(), "# " + line.trim() + " (lost in October)").getBytes("UTF-8"));
        save(repo);
        git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "merge", "-q", "--no-edit", "other");
        assertTrue(trusted("a") && trusted("b"));
        assertFalse(trusted("lost"));
        String before = text(list);
        try {
            Setup.run(key("lost"), list, null);
            fail("it must say why this laptop can't send");
        } catch (IOException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("shut out"));
        }
        assertEquals(before, text(list));
    }

    /** The robot and the laptop must both see the key, whatever a person writes right after it. */
    @Test
    public void aCommaAfterAShutOutKeyDoesNotLetItBackIn() throws Exception {
        Setup.run(key("a"), list, null);
        Setup.run(key("lost"), list, null);
        String line = text(key("lost").resolveSibling("signing.pub")).trim();
        // The line itself is back too, as after a merge.
        Files.write(list, (text(list) + "# " + line + ", lost in October\n").getBytes("UTF-8"));
        assertTrue(trusted("a"));
        assertFalse(trusted("lost"));
        try {
            Setup.run(key("lost"), list, null);
            fail("it must say why this laptop can't send");
        } catch (IOException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("shut out"));
        }
    }

    @Test
    public void aMergeThatRepeatsALineStaysReadable() throws Exception {
        Path repo = tmp.getRoot().toPath().resolve("repo");
        Files.createDirectories(repo);
        git(repo, "init", "-q", "-b", "main");
        Files.write(repo.resolve("x"), new byte[1]);
        save(repo);
        git(repo, "checkout", "-q", "-b", "other");
        Setup.run(key("a"), list, null);
        Setup.run(key("b"), list, null);
        save(repo);
        git(repo, "checkout", "-q", "main");
        Setup.run(key("b"), list, null);
        Setup.run(key("a"), list, null);
        save(repo);
        git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "merge", "-q", "--no-edit", "other");
        assertTrue(trusted("a") && trusted("b"));
    }

    /** Without this, one build could keep the key of the other build and its own public half. */
    @Test
    public void aSecondSetupWaitsForTheFirst() throws Exception {
        Path key = key("a");
        Files.createDirectories(key.getParent());
        Process p;
        try (FileChannel c = FileChannel.open(key.resolveSibling("signing.key.lock"), StandardOpenOption.CREATE, StandardOpenOption.WRITE); FileLock l = c.lock()) {
            p = new ProcessBuilder(Path.of(System.getProperty("java.home"), "bin", "java").toString(), "-cp", System.getProperty("java.class.path"),
                    Main.class.getName(), "setup", "--key", key.toString(), "--list", list.toString()).redirectErrorStream(true).start();
            assertFalse("it did not wait", p.waitFor(3, TimeUnit.SECONDS));
            assertFalse(Files.exists(key));
        }
        assertEquals(0, p.waitFor());
        assertTrue(trusted("a"));
    }

    @Test
    public void twoKeysInOneFolderKeepTheirOwnHalves() throws Exception {
        Setup.run(key("a"), list, null);
        Setup.run(key("a").resolveSibling("two.key"), list, null);
        Files.delete(list);
        Setup.run(key("a"), list, null);
        assertTrue(trusted("a"));
    }

    @Test
    public void halvesThatDontMatchAreNotCalledReady() throws Exception {
        Setup.run(key("b"), list, null);
        String[][] broken = {{"signing.key", text(key("b")).substring(0, 50)}, {"signing.key", ""}, {"signing.key", text(key("b"))}, {"signing.pub", ""}};
        for (int i = 0; i < broken.length; i++) {
            Setup.run(key("a" + i), list, null);
            Files.write(key("a" + i).resolveSibling(broken[i][0]), broken[i][1].getBytes("UTF-8"));
            Files.delete(list);
            try {
                Setup.run(key("a" + i), list, null);
                fail("case " + i + " was called ready");
            } catch (IOException e) {
                assertTrue(e.getMessage(), e.getMessage().contains("Delete both"));
            }
            assertFalse(Files.exists(list));
        }
    }

    @Test
    public void aLinkIntoARepoIsRefused() throws Exception {
        Path repo = tmp.getRoot().toPath().resolve("dotfiles"), home = tmp.getRoot().toPath().resolve("a");
        Files.createDirectories(repo.resolve("kload"));
        Files.createDirectories(home);
        git(repo, "init", "-q");
        Files.createSymbolicLink(home.resolve(".kload"), repo.resolve("kload"));
        try {
            Setup.run(key("a"), list, null);
            fail("the private key went into a repo");
        } catch (IOException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("inside the git repo"));
        }
        assertFalse(Files.exists(repo.resolve("kload/signing.key")));
    }

    @Test
    public void aReadOnlyFolderIsNamedAsTheReason() throws Exception {
        File home = tmp.newFolder("locked");
        Assume.assumeTrue(home.setWritable(false) && !Files.isWritable(home.toPath()));
        PrintStream was = System.err;
        ByteArrayOutputStream said = new ByteArrayOutputStream();
        System.setErr(new PrintStream(said, true));
        try {
            assertEquals(1, Main.run(new String[] {"setup", "--key", home + "/.kload/signing.key", "--list", list.toString()}));
        } finally {
            System.setErr(was);
            home.setWritable(true);
        }
        assertTrue(said.toString(), said.toString().contains("no permission"));
    }

    private static void save(Path repo) throws Exception {
        git(repo, "add", "-A");
        git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "x");
    }

    private static void git(Path repo, String... args) throws Exception {
        List<String> cmd = new ArrayList<>(Arrays.asList("git", "-C", repo.toString(), "-c", "commit.gpgsign=false"));
        cmd.addAll(Arrays.asList(args));
        Process p = new ProcessBuilder(cmd).redirectErrorStream(true).start();
        String out = new String(p.getInputStream().readAllBytes(), "UTF-8");
        assertEquals(out, 0, p.waitFor());
    }
}
