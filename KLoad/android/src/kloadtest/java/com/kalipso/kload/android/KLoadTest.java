package com.kalipso.kload.android;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import android.content.Context;
import android.content.ContextWrapper;
import android.content.pm.PackageManager;
import android.content.res.AssetManager;
import com.kalipso.kload.Bundle;
import com.kalipso.kload.Bytes;
import com.kalipso.kload.Desk;
import com.kalipso.kload.Keys;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.WeakReferenceSet;
import java.io.BufferedReader;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.file.Files;
import java.security.KeyFactory;
import java.security.KeyPair;
import java.security.KeyPairGenerator;
import java.security.PrivateKey;
import java.security.spec.PKCS8EncodedKeySpec;
import java.util.Collections;
import java.util.concurrent.atomic.AtomicReference;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.HotDrive;
import org.firstinspires.ftc.teamcode.TeamOpModes;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/**
 * Starts the real KLoad class, with stand-ins only for Android and the robot. Each life of the app is
 * its own Java process, as on a robot.
 */
public class KLoadTest {
    static final String LIBS = Bytes.sha256("libs".getBytes(Bytes.UTF8));
    @Rule public final TemporaryFolder tmp = new TemporaryFolder();

    private File apk(String content) throws Exception {
        File f = tmp.newFile();
        ZipOutputStream z = new ZipOutputStream(new FileOutputStream(f));
        z.putNextEntry(new ZipEntry("assets/something"));
        z.write(content.getBytes("UTF-8"));
        z.close();
        return f;
    }

    /** One life of the app. Returns what it printed. */
    private String life(File apk, long installed, String keys, String send) throws Exception {
        Process p = new ProcessBuilder(System.getProperty("java.home") + "/bin/java", "-Djava.io.tmpdir=" + tmp.getRoot(),
                "-Djava.library.path=" + System.getProperty("java.library.path"), "-cp", System.getProperty("java.class.path"),
                KLoadTest.class.getName(), apk.getPath(), "" + installed, keys, send).redirectErrorStream(true).start();
        BufferedReader in = new BufferedReader(new InputStreamReader(p.getInputStream(), "UTF-8"));
        StringBuilder all = new StringBuilder();
        for (String line; (line = in.readLine()) != null; ) all.append(line).append('\n');
        assertEquals(all.toString(), 0, p.waitFor());
        return all.toString();
    }

    @Test public void aNormalInstallBeatsHotCodeEvenOfTheSameFile() throws Exception {
        KeyPairGenerator g = KeyPairGenerator.getInstance("EC");
        g.initialize(256);
        KeyPair pair = g.generateKeyPair();
        String keys = Keys.line("laptop", pair.getPublic());
        String key = Bytes.hex(pair.getPrivate().getEncoded());
        File first = apk("one");

        String hot = "\nrunning hot, OpMode pushed, warned 1 time\n", base = "\nrunning base, OpMode installed, warned 0 time\n";
        String none = "\nrunning none, OpMode missing, warned 0 time\n";
        String said = "\nsaid it ran 1 time\n", silent = "\nsaid it ran 0 time\n";

        // A push never changes the code of an app that is running. The next start does.
        String out = life(first, 1000, keys, key);
        assertTrue(out, out.contains(base) && out.contains(silent));
        assertTrue("the push stopped the OpMode first\n" + out, out.contains("OpMode after the push: $Stop$Robot$\n"));
        out = life(first, 2000, keys, "");
        assertTrue("the same APK installed again\n" + out, out.contains(base));

        life(first, 2000, keys, key);
        out = life(first, 2000, keys, "wait");
        assertTrue(out, out.contains(hot) && out.contains(said));
        out = life(first, 2000, keys, "");
        assertTrue("an app restart keeps hot code, and says so\n" + out, out.contains(hot));
        assertTrue("nothing new was sent, so nothing new ran\n" + out, out.contains(silent));

        // A push that can't load. Before it, pushed code ran well. Neither that nor the installed code may come back.
        life(first, 2000, keys, "broken " + key);
        for (int start = 0; start < 2; start++) {
            out = life(first, 2000, keys, "");
            assertTrue(out, out.contains(none) && out.contains(silent) && out.contains("PUSH FAILED. No team code runs.") && out.contains("has no code.jar"));
            assertTrue("it can be seen after INIT cleared the warnings\n" + out, ("\n" + out).contains("\nlisted KLOAD PUSH FAILED\n"));
        }

        life(first, 2000, keys, key);
        out = life(first, 2000, keys, "wait");
        assertTrue("the next push repairs it\n" + out, out.contains(hot) && out.contains(said) && !out.contains("listed KLOAD"));
        life(first, 2000, keys, key);
        out = life(apk("two"), 2000, keys, "");
        assertTrue("another APK, at the same time on the clock\n" + out, out.contains(base));
    }

    @Test public void anOpModeThatNeverStopsCostsThePush() throws Exception {
        KeyPairGenerator g = KeyPairGenerator.getInstance("EC");
        g.initialize(256);
        KeyPair pair = g.generateKeyPair();
        File apk = apk("one");
        String keys = Keys.line("laptop", pair.getPublic());
        String out = life(apk, 1000, keys, "stuck " + Bytes.hex(pair.getPrivate().getEncoded()));
        assertTrue(out, out.contains("OpMode after the push: HotDrive\n") && out.contains("\"HotDrive\" did not stop in time"));
        out = life(apk, 1000, keys, "");
        assertTrue("nor does it start later\n" + out, out.contains("\nrunning base, "));
    }

    // ---- The app's own process ----

    private static final class App extends ContextWrapper {
        final String apk;
        final PackageManager packages = new PackageManager();
        final AssetManager assets = new AssetManager();

        App(String apk) {
            super(null);
            this.apk = apk;
        }

        @Override public Context getApplicationContext() { return this; }
        @Override public String getPackageName() { return "com.qualcomm.ftcrobotcontroller"; }
        @Override public String getPackageCodePath() { return apk; }
        @Override public PackageManager getPackageManager() { return packages; }
        @Override public AssetManager getAssets() { return assets; }
        @Override public ClassLoader getClassLoader() { return KLoadTest.class.getClassLoader(); }
        @Override public File getFilesDir() { return folder("files"); }
        @Override public File getCodeCacheDir() { return folder("cache"); }

        private static File folder(String name) {
            File f = new File(System.getProperty("java.io.tmpdir"), name);
            f.mkdirs();
            return f;
        }
    }

    /** args: apk, install time, kload.keys line, and the private key in hex to send a bundle ("broken" before it: one without code, "stuck": while an OpMode ignores STOP), "wait" for the message that new code ran, or "". */
    public static void main(String[] a) throws Exception {
        // The SDK's threads would keep this process alive after an error here.
        Thread.currentThread().setUncaughtExceptionHandler(new Thread.UncaughtExceptionHandler() {
            @Override
            public void uncaughtException(Thread t, Throwable e) {
                e.printStackTrace();
                System.exit(1);
            }
        });
        OpModeListTest.giveTheSdkAnApp();
        App app = new App(a[0]);
        app.packages.lastUpdateTime = Long.parseLong(a[1]);
        app.assets.files.put("kload.libs", LIBS + "\norg.firstinspires.ftc.teamcode\norg.firstinspires.ftc.teamcode.TeamOpModes\n");
        app.assets.files.put("kload.keys", a[2] + "\n");
        File shared = new File(AppUtil.FIRST_FOLDER, "kload");
        File diary = new File(shared, "log.txt");
        int toasts = toasts(diary);
        FtcEventLoop loop = new FtcEventLoop();
        final OpModeManagerImpl manager = loop.manager = OpModeListTest.make(OpModeManagerImpl.class);
        final AtomicReference<Object> request = new AtomicReference<Object>();
        IdleTest.change(manager, "nextOpModeState", request);
        IdleTest.change(manager, "listeners", new WeakReferenceSet<OpModeManagerNotifier.Notifications>());
        IdleTest.change(manager, "activeOpModeName", OpModeManager.DEFAULT_OP_MODE_NAME);
        long end = System.currentTimeMillis() + 20000;
        File status = new File(shared, "status");
        status.delete(); // The last life's.
        KLoad.attach(app, loop);
        String now = await(status, end); // Before the list below, because the SDK may wait for Wi-Fi before it builds that.
        // The SDK builds its list in one go: first what registrars add, then the installed OpModes.
        RegisteredOpModes.getInstance().lockOpModesWhile(new Runnable() {
            @Override
            public void run() {
                clearTheSdksList();
                RegisteredOpModes.getInstance().registerInstanceOpModes();
                RegisteredOpModes.getInstance().register("HotDrive", HotDrive.class);
            }
        });
        if (a.length > 3 && a[3].equals("wait")) {
            while (toasts(diary) == toasts && System.currentTimeMillis() < end) Thread.sleep(50);
        } else if (a.length > 3 && !a[3].isEmpty()) {
            final boolean stuck = a[3].startsWith("stuck ");
            IdleTest.change(manager, "activeOpModeName", "HotDrive");
            Thread eventLoop = new Thread() {
                @Override
                public void run() {
                    try {
                        while (stuck || request.get() == null) Thread.sleep(10);
                        IdleTest.change(manager, "activeOpModeName", OpModeManager.DEFAULT_OP_MODE_NAME);
                    } catch (Exception e) {
                        throw new AssertionError(e);
                    }
                }
            };
            eventLoop.setDaemon(true);
            eventLoop.start();
            PrivateKey key = KeyFactory.getInstance("EC").generatePrivate(new PKCS8EncodedKeySpec(Bytes.unhex(a[3].substring(a[3].indexOf(' ') + 1))));
            byte[] raw = Bundle.sign(System.currentTimeMillis(), LIBS, "", Collections.singletonMap(a[3].startsWith("broken ") ? "nothing" : "code.jar", codeJar()), key);
            String id = Bundle.idOf(raw);
            new File(shared, "upload").mkdirs();
            File upload = new File(shared, "upload/" + id);
            Files.write(upload.toPath(), raw);
            String install = field(now, "app");
            if (!upload.renameTo(new File(shared, "inbox/" + Desk.inboxName(id, install)))) throw new AssertionError("no hand over");
            // There is no Android here to restart the app, so K Load must say so and go on with the old code.
            while (!RobotLog.getGlobalWarningMessage().message.contains(stuck ? "did not stop in time" : "could not restart the app")) {
                if (System.currentTimeMillis() > end) throw new AssertionError("it never tried to restart");
                Thread.sleep(50);
            }
            System.out.println("OpMode after the push: " + manager.getActiveOpModeName());
        }
        // A robot restart inside the same app life. The warning must not double.
        KLoad.attach(app, loop);
        boolean installedOnly = false;
        for (OpModeMeta m : RegisteredOpModes.getInstance().getOpModes()) {
            System.out.println("listed " + m.name);
            installedOnly |= m.name.equals("Red");
        }
        // The bundle has it, but kload.libs says that this class stays as installed.
        if (installedOnly) throw new AssertionError("it ran the bundle's copy of a class that stays as installed");
        com.qualcomm.robotcore.eventloop.opmode.OpMode drive = RegisteredOpModes.getInstance().getOpMode("HotDrive");
        String whose = drive == null ? "missing" : drive.getClass() == HotDrive.class ? "installed" : "pushed";
        String warnings = RobotLog.getGlobalWarningMessage().message;
        System.out.println("warnings: " + warnings);
        System.out.println("running " + (field(now, "running").length() > 4 ? "hot" : field(now, "running")) + ", OpMode " + whose
                + ", warned " + (warnings.split("hot loaded code", -1).length - 1) + " time");
        System.out.println("said it ran " + (toasts(diary) - toasts) + " time");
        System.exit(0);
    }

    private static void clearTheSdksList() {
        try {
            java.lang.reflect.Field f = RegisteredOpModes.class.getDeclaredField("opModeClasses");
            f.setAccessible(true);
            ((java.util.Map<?, ?>) f.get(RegisteredOpModes.getInstance())).clear();
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    /** How often the Driver Station was told that new code ran. */
    private static int toasts(File diary) throws Exception {
        if (!diary.isFile()) return 0;
        return new String(Files.readAllBytes(diary.toPath()), "UTF-8").split("Driver Station: KLoad successfully ran", -1).length - 1;
    }

    private static String await(File status, long end) throws Exception {
        while (System.currentTimeMillis() < end) {
            if (status.isFile()) {
                String s = new String(Files.readAllBytes(status.toPath()), "UTF-8");
                if (s.endsWith("\nend\n")) return s;
            }
            Thread.sleep(50);
        }
        throw new AssertionError("K Load did not get there in 20 s");
    }

    private static String field(String status, String name) {
        for (String line : status.split("\n")) if (line.startsWith(name + " ")) return line.substring(name.length() + 1);
        throw new AssertionError(status);
    }

    private static byte[] codeJar() throws Exception {
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        ZipOutputStream z = new ZipOutputStream(bytes);
        for (Class<?> c : new Class<?>[]{HotDrive.class, TeamOpModes.Red.class}) {
            String name = c.getName().replace('.', '/') + ".class";
            z.putNextEntry(new ZipEntry(name));
            InputStream in = c.getClassLoader().getResourceAsStream(name);
            byte[] b = new byte[4096];
            for (int n; (n = in.read(b)) > 0; ) z.write(b, 0, n);
            in.close();
        }
        z.close();
        return bytes.toByteArray();
    }
}
