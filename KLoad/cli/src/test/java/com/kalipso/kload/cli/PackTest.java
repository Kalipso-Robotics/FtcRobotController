package com.kalipso.kload.cli;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import javax.tools.ToolProvider;
import org.junit.Assume;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The real D8 on small classes. Needs -Dd8.jar and -Dandroid.jar. */
public class PackTest {
    private static final String TEAM = "org.firstinspires.ftc.teamcode";

    @Rule
    public final TemporaryFolder tmp = new TemporaryFolder();
    private int run = 0;

    private Path compile(String... sources) throws Exception {
        Path src = tmp.newFolder().toPath(), out = tmp.newFolder().toPath();
        List<String> args = new ArrayList<>(Arrays.asList("--release", "8", "-Xlint:-options", "-d", out.toString()));
        for (String s : sources) {
            String pkg = s.substring(8, s.indexOf(';'));
            String name = s.replaceAll("(?s).*?public (?:class|@interface) (\\w+).*", "$1");
            Path f = src.resolve(pkg.replace('.', '/')).resolve(name + ".java");
            Files.createDirectories(f.getParent());
            Files.write(f, s.getBytes("UTF-8"));
            args.add(f.toString());
        }
        assertEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, null, args.toArray(new String[0])));
        return out;
    }

    private byte[] pack(Path classes, Path cache) throws Exception {
        return Pack.dex(Path.of(System.getProperty("d8.jar")), Collections.singleton(Path.of(System.getProperty("android.jar"))),
                Collections.emptyList(), Collections.singleton(classes), TEAM, cache);
    }

    /** With Kotlin in a project, the compiled team classes are on the compile classpath too. */
    @Test
    public void teamClassesOnTheClasspathDoNotEmptyTheCache() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path cache = tmp.newFolder().toPath(), classes = compile(drive(1), OLD);
        Path d8 = Path.of(System.getProperty("d8.jar")), android = Path.of(System.getProperty("android.jar"));
        Pack.dex(d8, Collections.singleton(android), Collections.singleton(classes), Collections.singleton(classes), TEAM, cache);
        Path edited = compile(drive(2), OLD);
        Files.copy(edited.resolve(TEAM.replace('.', '/') + "/Drive.class"), classes.resolve(TEAM.replace('.', '/') + "/Drive.class"),
                java.nio.file.StandardCopyOption.REPLACE_EXISTING);
        Pack.dex(d8, Collections.singleton(android), Collections.singleton(classes), Collections.singleton(classes), TEAM, cache);
        assertEquals("only the edited class is done again", 1, Pack.lastDexed);
    }

    /** A class dexed against the old version of a library must not be reused with the new one. */
    @Test
    public void aChangedLibraryEmptiesTheCache() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path cache = tmp.newFolder().toPath(), classes = compile(drive(1), OLD), lib = tmp.newFolder().toPath().resolve("lib.jar");
        Path d8 = Path.of(System.getProperty("d8.jar")), android = Path.of(System.getProperty("android.jar"));
        int all = 0;
        for (String version : new String[] {"one", "one", "two"}) {
            try (ZipOutputStream z = new ZipOutputStream(Files.newOutputStream(lib))) {
                z.putNextEntry(new ZipEntry("version.txt"));
                z.write(version.getBytes("UTF-8"));
            }
            Pack.dex(d8, Collections.singleton(android), Collections.singleton(lib), Collections.singleton(classes), TEAM, cache);
            if (all == 0) all = Pack.lastDexed;
            else if (version.equals("one")) assertEquals("the same library, so nothing is done again", 0, Pack.lastDexed);
        }
        assertEquals("every class is done again", all, Pack.lastDexed);
    }

    @Test
    public void movingAJarFromBootToCompileClasspathInvalidatesDex() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path d8 = Path.of(System.getProperty("d8.jar")), android = Path.of(System.getProperty("android.jar"));
        Path cache = tmp.newFolder().toPath(), classes = compile(OLD), lib = tmp.newFile("lib.jar").toPath();
        try (ZipOutputStream z = new ZipOutputStream(Files.newOutputStream(lib))) {
            z.putNextEntry(new ZipEntry("version.txt"));
            z.write(1);
        }
        Pack.dex(d8, Arrays.asList(android, lib), Collections.emptyList(), Collections.singleton(classes), TEAM, cache);
        Pack.dex(d8, Collections.singleton(android), Collections.singleton(lib), Collections.singleton(classes), TEAM, cache);
        assertEquals("D8 treats --lib and --classpath differently", 1, Pack.lastDexed);
    }

    private static String drive(int speed) {
        return "package " + TEAM + "; public class Drive { public static int speed = " + speed
                + "; Runnable r = () -> System.out.println(speed); static class In { int x; } }";
    }

    private static final String ARM = "package " + TEAM + "; public class Arm { interface Up { default int go() { return 1; } } "
            + "Up u = new Up() {}; java.util.function.IntSupplier s = () -> u.go() + Drive.speed; }";
    private static final String OLD = "package " + TEAM + "; public class Old { }";

    /** A reused dex must never differ from a clean one, or the robot would run old code. */
    @Test
    public void aCachedPackIsTheSameAsACleanOne() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path cache = tmp.newFolder().toPath();
        byte[] before = pack(compile(drive(1), ARM, OLD), cache);
        pack(compile(drive(2), ARM, OLD), cache);
        assertEquals("only the edited class is done again", 1, Pack.lastDexed);
        before = pack(compile(drive(1), ARM, OLD), cache);
        String[][] steps = {{drive(2), ARM, OLD}, {drive(2), ARM}, {drive(1), ARM, OLD}, {drive(1)}};
        for (String[] s : steps) {
            Path classes = compile(s);
            byte[] cached = pack(classes, cache);
            assertArrayEquals(pack(classes, tmp.newFolder().toPath()), cached);
            if (run++ == 0) assertFalse("the edit is in it", Arrays.equals(before, cached));
        }
    }

    @Test
    public void aDamagedOrHalfWrittenCacheIsNotUsed() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path cache = tmp.newFolder().toPath();
        Path one = compile(drive(1), ARM), two = compile(drive(2), ARM);
        byte[] clean = pack(two, tmp.newFolder().toPath());
        pack(one, cache);
        Files.delete(cache.resolve("index"));
        assertArrayEquals(clean, pack(two, cache));
        Files.delete(cache.resolve(TEAM.replace('.', '/') + "/Drive.dex"));
        assertArrayEquals(clean, pack(two, cache));
    }

    /** A power cut can leave half a line. That must cost a slower pack, not every pack from then on. */
    @Test
    public void aCutOffListOfTheCacheIsNotFatal() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path cache = tmp.newFolder().toPath(), classes = compile(drive(1), OLD);
        byte[] clean = pack(classes, cache);
        byte[] index = Files.readAllBytes(cache.resolve("index"));
        int secondLine = new String(index, "UTF-8").indexOf('\n') + 1;
        Files.write(cache.resolve("index"), Arrays.copyOf(index, secondLine + 30));
        assertArrayEquals(clean, pack(classes, cache));
    }

    /**
     * Stands in for D8's jar, then runs the real D8. If "hold" is next to the jar, the first run waits
     * until "go" is there. If "new.class" is there, it is put where the text in "target" says before D8 reads anything.
     */
    private Path slowD8() throws Exception {
        Path at = tmp.newFolder().toPath(), jar = at.resolve("slow.jar");
        Path classes = compile("package com.android.tools.r8; import java.nio.file.*; public class D8 { public static void main(String[] a) throws Exception {"
                + "Path at = Paths.get(D8.class.getProtectionDomain().getCodeSource().getLocation().toURI()).getParent();"
                + "if (a[0].startsWith(\"@\")) a = Files.readAllLines(Paths.get(a[0].substring(1))).toArray(new String[0]);"
                + "if (Files.deleteIfExists(at.resolve(\"hold\"))) {"
                + "  Runtime.getRuntime().addShutdownHook(new Thread(() -> { try { Files.createFile(at.resolve(\"ended\")); } catch (java.io.IOException e) { } }));"
                + "  Files.createFile(at.resolve(\"held\"));"
                + "  for (int i = 0; i < 1800 && !Files.exists(at.resolve(\"go\")); i++) Thread.sleep(50);"
                + "}"
                + "if (Files.exists(at.resolve(\"new.class\"))) Files.move(at.resolve(\"new.class\"), Paths.get(new String(Files.readAllBytes(at.resolve(\"target\")), \"UTF-8\")), StandardCopyOption.REPLACE_EXISTING);"
                + "ClassLoader real = new java.net.URLClassLoader(new java.net.URL[]{Paths.get(new String(Files.readAllBytes(at.resolve(\"real\")), \"UTF-8\")).toUri().toURL()}, ClassLoader.getSystemClassLoader().getParent());"
                + "real.loadClass(\"com.android.tools.r8.D8\").getMethod(\"main\", String[].class).invoke(null, (Object) a); } }");
        Files.write(at.resolve("real"), Path.of(System.getProperty("d8.jar")).toAbsolutePath().toString().getBytes("UTF-8"));
        try (ZipOutputStream z = new ZipOutputStream(Files.newOutputStream(jar))) {
            try (java.util.stream.Stream<Path> all = Files.walk(classes)) {
                for (Path f : (Iterable<Path>) all.filter(Files::isRegularFile)::iterator) {
                    z.putNextEntry(new ZipEntry(classes.relativize(f).toString().replace('\\', '/')));
                    z.write(Files.readAllBytes(f));
                }
            }
        }
        return jar;
    }

    private static byte[] packWith(Path d8, Path classes, Path cache) throws Exception {
        return Pack.dex(d8, Collections.singleton(Path.of(System.getProperty("android.jar"))), Collections.emptyList(),
                Collections.singleton(classes), TEAM, cache);
    }

    /** K Load in its own process, so that the test can stop it. args: D8, classes, cache. */
    public static final class Alone {
        public static void main(String[] a) throws Exception {
            packWith(Path.of(a[0]), Path.of(a[1]), Path.of(a[2]));
        }
    }

    private static void await(Path f) throws Exception {
        for (int i = 0; i < 1200 && !Files.exists(f); i++) Thread.sleep(50);
        assertTrue("no " + f.getFileName(), Files.exists(f));
    }

    /** Stopping K Load does not stop the D8 it started. */
    @Test
    public void theD8OfAStoppedRunCantChangeALaterOne() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path d8 = slowD8(), at = d8.getParent(), cache = tmp.newFolder().toPath();
        Path one = compile(drive(1), OLD), two = compile(drive(2), OLD);
        Files.createFile(at.resolve("hold"));
        Process first = new ProcessBuilder(Path.of(System.getProperty("java.home"), "bin", "java").toString(), "-Dandroid.jar=" + System.getProperty("android.jar"),
                "-cp", System.getProperty("java.class.path"), Alone.class.getName(), d8.toString(), one.toString(), cache.toString()).inheritIO().start();
        await(at.resolve("held"));
        first.destroyForcibly().waitFor();
        byte[] clean = packWith(d8, two, cache);
        Files.createFile(at.resolve("go"));
        await(at.resolve("ended"));
        assertArrayEquals("the old D8 changed what is sent next", clean, packWith(d8, two, cache));
    }

    /** Android Studio can compile again while a send is packing. */
    @Test
    public void aClassThatChangesWhileD8StartsIsNotKeptUnderItsOldHash() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        Path d8 = slowD8(), at = d8.getParent(), cache = tmp.newFolder().toPath();
        String drive = TEAM.replace('.', '/') + "/Drive.class";
        Path classes = compile(drive(1), OLD), two = compile(drive(2), OLD), one = compile(drive(1), OLD);
        byte[] clean = packWith(d8, one, tmp.newFolder().toPath());
        Files.write(at.resolve("target"), classes.resolve(drive).toString().getBytes("UTF-8"));
        Files.copy(two.resolve(drive), at.resolve("new.class"));
        packWith(d8, classes, cache);
        assertFalse("the class was swapped", Files.exists(at.resolve("new.class")));
        // The person takes the edit back.
        Files.copy(one.resolve(drive), classes.resolve(drive), java.nio.file.StandardCopyOption.REPLACE_EXISTING);
        assertArrayEquals("the old hash now stands for the other version", clean, packWith(d8, classes, cache));
    }

    private static final String DRIVER_MARK = "package com.qualcomm.robotcore.hardware.configuration.annotations; "
            + "@java.lang.annotation.Retention(java.lang.annotation.RetentionPolicy.RUNTIME) public @interface DeviceProperties { }";

    private String print(String extra, String... team) throws Exception {
        String[] all = Arrays.copyOf(team, team.length + 2);
        all[team.length] = DRIVER_MARK;
        all[team.length + 1] = "package com.lib; public class Lib { int v = " + extra + "; }";
        return Pack.fingerprint(Collections.emptyList(), Collections.singleton(compile(all)), TEAM);
    }

    private static String driver(int v) {
        return "package " + TEAM + "; @com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties public class Pinpoint { "
                + "static class Reg { int at = " + v + "; } }";
    }

    @Test
    public void theFingerprintChangesOnlyForWhatAHotLoadCantReplace() throws Exception {
        String base = print("1", drive(1), driver(1));
        assertEquals("team code is free to change", base, print("1", drive(2), driver(1), ARM));
        assertNotEquals("a driver", base, print("1", drive(1), driver(2)));
        assertNotEquals("code outside the hot package", base, print("2", drive(1), driver(1)));
        Path asset = tmp.newFolder().toPath();
        Files.write(asset.resolve("lut.json"), new byte[]{1});
        String a = Pack.fingerprint(Collections.singleton(asset));
        Files.write(asset.resolve("lut.json"), new byte[]{2});
        assertNotEquals("an asset", a, Pack.fingerprint(Collections.singleton(asset)));
    }

    /**
     * The installed driver uses the installed copies of the classes it names. If one of those could be
     * hot loaded, the robot would run its old and its new code side by side.
     */
    @Test
    public void whatAnInstalledClassUsesStaysInstalledToo() throws Exception {
        String hook = "package org.firstinspires.ftc.ftccommon.external; public @interface OnCreate { }";
        String chain = "package " + TEAM + "; @com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties public class Lamp { Color c; }";
        String color = "package " + TEAM + "; public class Color { Shade s; }", shade = "package " + TEAM + "; class Shade { int v = 1; }";
        String start = "package " + TEAM + "; public class Start { @org.firstinspires.ftc.ftccommon.external.OnCreate public static void go() { new Helper(); } }";
        String helper = "package " + TEAM + "; class Helper { int v = 1; }";
        String[] all = {hook, chain, color, shade, start, helper, "package " + TEAM + "; class Colors { Lamp l; int v = 1; }", drive(1), DRIVER_MARK};
        assertEquals("[Color, Helper, Lamp, Shade, Start]", Pack.installedClasses(Collections.singleton(compile(all)), TEAM).toString().replace(TEAM + ".", ""));

        String before = Pack.fingerprint(Collections.emptyList(), Collections.singleton(compile(all)), TEAM);
        all[6] = all[6].replace("v = 1", "v = 2");
        assertEquals("a class that only uses a driver is free to change", before, Pack.fingerprint(Collections.emptyList(), Collections.singleton(compile(all)), TEAM));
        for (int i : new int[]{3, 5}) {
            String[] edited = all.clone();
            edited[i] = edited[i].replace("v = 1", "v = 2");
            assertNotEquals(edited[i], before, Pack.fingerprint(Collections.emptyList(), Collections.singleton(compile(edited)), TEAM));
        }
    }

    /** On the robot, installed and sent classes are not in one package, even if their names say so. */
    @Test
    public void whatNeedsThePackageOfAnInstalledClassStaysInstalledToo() throws Exception {
        String p = "package " + TEAM + "; ";
        Path classes = compile(DRIVER_MARK, p + "@com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties public class Lamp { Color c; Base b; Hidden h; }",
                p + "public class Color { static int dim = 1; public static int bright = 2; protected static int warm = 3; protected int hue; }",
                p + "public class Base { void step() { } public void go() { } protected void end() { } }", "package " + TEAM + "; class Hidden { public static int x; }",
                p + "public class ReadsField { int v = Color.dim; }", p + "public class ReadsProtected { int v = Color.warm; }",
                p + "public class Replaces extends Base { void step() { } }", p + "public class UsesHidden { int v = Hidden.x; }",
                p + "public class UsesThat { ReadsField r; int v = r.v; }",
                p + "public class Free extends Base { public void go() { end(); } int v = Color.bright; }", p + "public class UsesOnlyIt { ReadsField r; }",
                p + "public class ReadsOther extends Color { int v = new Color().hue; }", p + "public class ReadsItself extends Color { int v = hue + this.hue; }");
        assertEquals("[Base, Color, Hidden, Lamp, ReadsField, ReadsOther, ReadsProtected, Replaces, UsesHidden, UsesThat]",
                Pack.installedClasses(Collections.singleton(classes), TEAM).toString().replace(TEAM + ".", ""));
    }

    @Test
    public void aClassOutsideThatUsesAHotOneIsNamed() throws Exception {
        String outside = "package com.kalipso.auto; public class Path { int v = " + TEAM + ".Drive.speed; }";
        Path bad = compile(drive(1), outside), fine = compile(DRIVER_MARK, driver(1), "package com.kalipso.auto; public class Path { " + TEAM + ".Pinpoint p; }", drive(1));
        Pack.checkOutside(Collections.singleton(fine), TEAM);
        try {
            Pack.checkOutside(Collections.singleton(bad), TEAM);
            fail();
        } catch (java.io.IOException e) {
            assertTrue(e.getMessage(), e.getMessage().startsWith("com.kalipso.auto.Path is outside " + TEAM + " but uses " + TEAM + ".Drive."));
        }
    }

    @Test
    public void aRefusedPushCanNameWhatChanged() throws Exception {
        Path lib = tmp.newFolder("transforms", "jetified-core-0.5.1", "jars").toPath().resolve("classes.jar"), assets = tmp.newFolder("assets").toPath();
        List<Path> fixed = Arrays.asList(lib, assets);
        Files.write(lib, new byte[]{1});
        Files.write(assets.resolve("lut.json"), new byte[]{1});
        List<String> then = Pack.items(fixed, Collections.singleton(compile(DRIVER_MARK, drive(1), driver(1))), TEAM);
        assertEquals("the way K Load compares it", Pack.difference(then, Pack.items(fixed, Collections.singleton(compile(DRIVER_MARK, drive(2), driver(1))), TEAM)));
        Files.write(lib, new byte[]{2});
        Files.write(assets.resolve("lut.json"), new byte[]{2});
        assertEquals("assets/lut.json, core-0.5.1, " + TEAM + ".Pinpoint",
                Pack.difference(then, Pack.items(fixed, Collections.singleton(compile(DRIVER_MARK, drive(1), driver(2))), TEAM)));
    }

    /** D8 puts shared helpers in one of the classes it gets. The robot would look for them in the installed app. */
    @Test
    public void installedClassesAreNotSent() throws Exception {
        Assume.assumeTrue("no D8 given", System.getProperty("d8.jar") != null);
        String list = " { public Object v = java.util.Objects.requireNonNullElse(null, 1); }", p = "package " + TEAM + "; ";
        Path src = tmp.newFolder().toPath(), out = tmp.newFolder().toPath();
        List<String> args = new ArrayList<>(Arrays.asList("--release", "11", "-d", out.toString()));
        String[][] files = {{"DeviceProperties", DRIVER_MARK}, {"ADriver", p + "@com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties public class ADriver" + list},
                {"ZOp", p + "public class ZOp" + list}};
        for (String[] f : files) {
            Files.write(src.resolve(f[0] + ".java"), f[1].getBytes("UTF-8"));
            args.add(src.resolve(f[0] + ".java").toString());
        }
        assertEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, null, args.toArray(new String[0])));
        Path jar = tmp.newFile("code.jar").toPath();
        Files.write(jar, pack(out, tmp.newFolder().toPath()));
        try (java.util.zip.ZipFile z = new java.util.zip.ZipFile(jar.toFile())) {
            String dex = new String(z.getInputStream(z.getEntry("classes.dex")).readAllBytes(), "ISO-8859-1");
            assertTrue(dex.contains("/ZOp$$ExternalSynthetic"));
            assertFalse("a helper from the installed class", dex.contains("/ADriver"));
        }
    }

    /** Kotlin lists the files with top-level code here. Adding one must not ask for a full install. */
    @Test
    public void aNewKotlinFileDoesNotForceAFullInstall() throws Exception {
        Path classes = compile(drive(1));
        String before = Pack.fingerprint(Collections.emptyList(), Collections.singleton(classes), TEAM);
        Files.createDirectories(classes.resolve("META-INF"));
        Files.write(classes.resolve("META-INF/TeamCode_debug.kotlin_module"), "HelpersKt".getBytes("UTF-8"));
        assertEquals(before, Pack.fingerprint(Collections.emptyList(), Collections.singleton(classes), TEAM));
    }

    /** The FTC SDK's FtcRobotController module puts the time of the build in its classes. */
    @Test
    public void theBuildTimeInTheSdkDoesNotForceAFullInstall() throws Exception {
        String at = "package com.lib; public class BuildConfig { public static final String AT = \"";
        String a = lib(at + "2026-12-24T20:40:52.575+0000\"; int v = 1; }");
        assertEquals(a, lib(at + "2026-12-25T09:01:02.003+0000\"; int v = 1; }"));
        assertNotEquals(a, lib(at + "2026-12-24T20:40:52.575+0000\"; int v = 2; }"));
    }

    private String lib(String source) throws Exception {
        Path classes = compile(source);
        Path jar = tmp.newFile("lib" + run++ + ".jar").toPath();
        try (ZipOutputStream z = new ZipOutputStream(Files.newOutputStream(jar))) {
            z.putNextEntry(new ZipEntry("com/lib/BuildConfig.class"));
            z.write(Files.readAllBytes(classes.resolve("com/lib/BuildConfig.class")));
        }
        return Pack.fingerprint(Collections.singleton(jar));
    }

    @Test
    public void aHotPackageThatReachesKDashIsRefused() throws Exception {
        try {
            Pack.fingerprint(Collections.emptyList(), Collections.emptyList(), "org.ksuite.dash");
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("K Dash") || e.getMessage().contains("org.ksuite"));
        }
    }
}
