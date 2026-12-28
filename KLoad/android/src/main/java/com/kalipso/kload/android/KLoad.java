package com.kalipso.kload.android;

import android.content.Context;
import android.os.Build;
import android.os.Process;
import android.os.SystemClock;
import com.kalipso.kload.Bundle;
import com.kalipso.kload.Bytes;
import com.kalipso.kload.Desk;
import com.kalipso.kload.Engine;
import com.kalipso.kload.Host;
import com.kalipso.kload.HotNames;
import com.kalipso.kload.Journal;
import com.kalipso.kload.Keys;
import com.kalipso.kload.Watch;
import com.qualcomm.ftccommon.CommandList;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.robocol.Command;
import com.qualcomm.robotcore.hardware.RobotCoreLynxUsbDevice;
import com.qualcomm.robotcore.util.RobotLog;
import dalvik.system.DexFile;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.RandomAccessFile;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.internal.collections.SimpleGson;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.robotcore.internal.opmode.InstanceOpModeManager;
import org.firstinspires.ftc.robotcore.internal.opmode.InstanceOpModeRegistrar;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.robotcore.internal.ui.UILocation;

/**
 * The robot side. The SDK finds {@link #attach} by its annotation, so adding the library is the
 * whole install. All decisions are in {@link Engine}. This class only connects it to the SDK.
 */
public final class KLoad implements Host {
    private static final String TAG = "KLoad";
    private static final String VERSION = "0.1.0";
    /** How long new code must keep the app alive before it counts as good. */
    private static final long HEALTHY_MS = 10_000;
    private static final long POLL_MS = 250;
    /** How long an OpMode may take to stop. The SDK itself restarts the app after about 2.5 s if it is stuck. */
    private static final long STOP_MS = 5_000;
    /** Pops up on the Driver Station when newly sent code has passed its health window. */
    static final String LOADED = "KLoad successfully ran";

    /** Told after each switch, for tools that read team classes, such as a dashboard. */
    public interface Listener {
        /** The team's classes now in use. Empty means the installed app's own. */
        void switched(List<Class<?>> classes) throws Exception;
    }

    private static final List<Listener> LISTENERS = new CopyOnWriteArrayList<Listener>();
    private static volatile KLoad instance;
    private static boolean saidOff = false;
    private static final Journal JOURNAL = new Journal(new File(AppUtil.FIRST_FOLDER, "kload"));

    private final Context context;
    private final HotNames names;
    private final OpModeList opModes;
    private final Idle idle = new Idle();
    private final File runFolder;
    private final Engine engine;
    private final Watch watch;
    /** The USB devices from before the restart for a push. */
    private final File usbNote;
    /** Only the app restarted, for a push, and the USB devices are the same. */
    private final boolean sameUsb;
    private final QuickStart.Log quickLog = new QuickStart.Log() {
        @Override
        public void note(String message) {
            KLoad.this.note(message);
        }
    };
    private volatile OpModeManagerImpl manager;
    /** True once the SDK has built its OpMode list and ours is in it. */
    private volatile boolean listed = false;
    /** Why no team code runs, or null. */
    private volatile String failure;
    /** Loads the pushed classes. Null while the installed app's own run. */
    private volatile ClassLoader team;
    /** Kept here, because the SDK only holds listeners weakly. */
    private final OpModeManagerNotifier.Notifications opModeStarts = new OpModeManagerNotifier.Notifications() {
        /**
         * The SDK makes the OpMode's thread right after this, and a new thread takes over this one's class loader.
         * So a library that looks up team classes through its thread finds the pushed ones.
         */
        @Override
        public void onOpModePreInit(OpMode opMode) {
            if (team != null) Thread.currentThread().setContextClassLoader(team);
        }

        @Override
        public void onOpModePreStart(OpMode opMode) {
        }

        @Override
        public void onOpModePostStop(OpMode opMode) {
        }
    };
    private String lastProblem = "";
    private boolean announced = false;

    public static void addListener(Listener l) {
        LISTENERS.add(l);
    }

    @OnCreateEventLoop
    public static synchronized void attach(Context context, FtcEventLoop eventLoop) {
        try {
            final long began = SystemClock.elapsedRealtime();
            boolean first = instance == null;
            if (instance == null) {
                JOURNAL.note("K Load " + VERSION + " starts on " + Build.MODEL + ", Android " + Build.VERSION.RELEASE + " (API " + Build.VERSION.SDK_INT
                        + "), free space: app " + context.getFilesDir().getUsableSpace() / 1000000 + " MB, shared "
                        + AppUtil.FIRST_FOLDER.getUsableSpace() / 1000000 + " MB");
                instance = new KLoad(context);
            } else {
                instance.engine.sayIfHot(); // A robot restart clears the warnings.
            }
            instance.manager = eventLoop.getOpModeManager();
            if (instance.manager != null) instance.manager.registerListener(instance.opModeStarts);
            if (first && instance.sameUsb && instance.engine.firstStart() && instance.engine.onTrial()) {
                QuickStart.begin(context, eventLoop, began, instance.quickLog);
            }
        } catch (final Throwable t) {
            // The warning goes away at INIT. This stays in the list.
            if (instance == null && !saidOff) {
                saidOff = true; // The SDK calls us again at every robot restart.
                RegisteredOpModes.getInstance().addInstanceOpModeRegistrar(new InstanceOpModeRegistrar() {
                    @Override
                    public void register(InstanceOpModeManager list) {
                        if (instance == null) list.register(PushFailed.OFF, PushFailed.off(String.valueOf(t.getMessage())));
                    }
                });
            }
            // Without K Load the robot runs the installed app, which can be older than the last push.
            JOURNAL.note("K Load is off: " + t);
            RobotLog.ee(TAG, t, "K Load is off");
            RobotLog.addGlobalWarningMessage("K Load is off, so the installed app runs and not your last push. " + t.getMessage());
        }
    }

    private KLoad(Context context) throws Exception {
        this.context = context.getApplicationContext();
        String apk = this.context.getPackageCodePath();
        // Written by kload.gradle: the fingerprint, the hot package, and the team classes that stay as installed.
        String[] built = asset("kload.libs").trim().split("\\s+");
        if (built.length < 2) throw new IOException("kload.libs is damaged");
        names = new HotNames(built[1]);
        for (int i = 2; i < built.length; i++) names.keep(built[i]);
        RegisteredOpModes sdk = RegisteredOpModes.getInstance();
        opModes = new OpModeList(sdk, names, this);
        usbNote = new File(this.context.getFilesDir(), "kload-usb");
        sameUsb = QuickStart.unchanged(this.context, usbNote, quickLog);
        runFolder = new File(this.context.getCodeCacheDir(), "kload");
        engine = new Engine(new AndroidFs(new File(this.context.getFilesDir(), "kload")),
                Keys.parse(asset("kload.keys")), appIdentity(this.context, apk), built[0], this);
        addListener(new DashboardLink(this.context.getClassLoader(), names));
        watch = new Watch(engine, new Desk(new AndroidFs(new File(AppUtil.FIRST_FOLDER, "kload")), engine), HEALTHY_MS);

        final ScheduledExecutorService worker = Executors.newSingleThreadScheduledExecutor(new ThreadFactory() {
            @Override
            public Thread newThread(Runnable r) {
                Thread t = new Thread(r, "K Load");
                t.setDaemon(true);
                t.setPriority(Thread.MIN_PRIORITY);
                return t;
            }
        });
        // The SDK rebuilds its list at every robot restart and calls this while it still holds the list's
        // lock. Ours go in when anyone first reads the list, and the worker makes sure of it.
        sdk.addInstanceOpModeRegistrar(new InstanceOpModeRegistrar() {
            @Override
            public void register(InstanceOpModeManager list) {
                // Warnings go away when someone presses INIT. This stays until there is code to run.
                opModes.rebuilding();
                if (failure != null) list.register(PushFailed.META, PushFailed.because(failure));
                worker.execute(new Runnable() {
                    @Override
                    public void run() {
                        restoreList();
                    }
                });
            }
        });
        final Thread.UncaughtExceptionHandler before = Thread.getDefaultUncaughtExceptionHandler();
        Thread.setDefaultUncaughtExceptionHandler(new Thread.UncaughtExceptionHandler() {
            @Override
            public void uncaughtException(Thread t, Throwable e) {
                try {
                    if (engine.onTrial()) stopMotors(); // First, because writing down the crash can take a while.
                    String where = "";
                    for (StackTraceElement f : e.getStackTrace()) if (where.isEmpty() && names.isHot(f.getClassName())) where = " at " + f;
                    RobotLog.ee(TAG, e, "the app crashed in thread " + t.getName());
                    if (engine.crashed(e + where + ", thread " + t.getName())) {
                        restart();
                        return;
                    }
                } catch (Throwable ignored) {
                    // Android must still hear about the crash.
                }
                if (before != null) before.uncaughtException(t, e);
            }
        });
        // Nothing after this may throw, because a start was counted and must be able to be confirmed.
        engine.boot();
        worker.scheduleWithFixedDelay(new Runnable() {
            @Override
            public void run() {
                look();
            }
        }, POLL_MS, POLL_MS, TimeUnit.MILLISECONDS);
    }

    private void restoreList() {
        try {
            opModes.apply();
            listed = true;
            sendList();
        } catch (Throwable t) {
            problem(t);
            tell("K Load could not list the OpModes, so this code is not confirmed. " + t);
        }
    }

    /** Runs four times a second on the K Load thread. An exception here must not stop the next one. */
    private void look() {
        try {
            String trouble = watch.step(!idle(), listed, System.nanoTime() / 1_000_000);
            // Older code and later starts are never a first start, so going back never looks like success.
            if (!announced && engine.firstStart() && engine.phase(engine.running())[0].equals("confirmed")
                    && NetworkConnectionHandler.getInstance().isPeerConnected()) {
                announced = true;
                note("Driver Station: " + LOADED);
                AppUtil.getInstance().showToast(UILocation.BOTH, LOADED);
            }
            if (trouble != null) problem(new IOException(trouble));
        } catch (Throwable t) {
            problem(t);
        }
    }

    private void problem(Throwable t) {
        // Four times a second would flood the log.
        String s = String.valueOf(t);
        if (s.equals(lastProblem)) return;
        lastProblem = s;
        JOURNAL.note("problem: " + t);
        RobotLog.ee(TAG, t, "K Load had a problem");
    }

    private boolean idle() {
        return opMode() == null;
    }

    // ---- Host ----

    @Override
    public void load(Bundle bundle) throws Exception {
        byte[] code = bundle.files().get("code.jar");
        if (code == null) throw new IOException("the bundle has no code.jar");
        if (!runFolder.isDirectory() && !runFolder.mkdirs()) throw new StorageFailed(new IOException("cannot make " + runFolder));
        AndroidFs run = new AndroidFs(runFolder);
        String file = bundle.id + ".jar";
        try {
            for (String old : run.list("")) run.delete(old);
            run.write(file, code);
        } catch (IOException e) {
            throw new StorageFailed(e);
        }
        File jar = new File(runFolder, file);
        if (!jar.setReadOnly()) throw new IOException("cannot protect " + jar);

        HotLoader loader = new HotLoader(jar.getPath(), context.getClassLoader(), names);
        List<Class<?>> classes = new ArrayList<Class<?>>();
        for (String name : classNames(jar.getPath())) {
            // Finds missing classes now, not in the middle of a match. Runs no team code.
            if (names.isHot(name)) classes.add(Class.forName(name, false, loader));
        }
        List<OpModeMetaAndClass> found = OpModeList.find(classes);
        opModes.use(found);
        team = loader;
        switched(classes);
        note("build " + bundle.build + " has " + classes.size() + " classes and " + found.size() + " OpModes");
    }

    @Override
    public void loadNothing(String why) {
        failure = why;
        opModes.stop();
        switched(Collections.<Class<?>>emptyList());
    }

    @Override
    public void loadBase() {
        opModes.use(null);
        switched(Collections.<Class<?>>emptyList());
    }

    private void switched(List<Class<?>> classes) {
        if (listed) sendList();
        for (Listener l : LISTENERS) {
            try {
                l.switched(classes);
            } catch (Throwable t) {
                JOURNAL.note("a listener failed: " + t);
                RobotLog.ee(TAG, t, "a listener failed");
                tell("The dashboard may change settings of older code. " + t);
            }
        }
    }

    @Override
    public byte[] installedSources() {
        try {
            return asset("kload.sources").getBytes(Bytes.UTF8);
        } catch (IOException e) {
            JOURNAL.note("no list of the installed source files: " + e.getMessage());
            return null;
        }
    }

    /**
     * The way the SDK itself restarts the app when an OpMode is stuck. For a push the motors are off
     * already, because the SDK does that at the end of every OpMode. A crash calls stopMotors first.
     */
    @Override
    public void restart() {
        QuickStart.remember(context, usbNote, quickLog);
        // The laptop starts the app as soon as it is gone. If it can't, Android does: the SDK asks for that in 1.5 s,
        // and Android makes it 5. If something keeps this process from ending, it must be gone by then, or that
        // start goes to an app that is about to end.
        Thread hardStop = new Thread("K Load restart") {
            @Override
            public void run() {
                try {
                    Thread.sleep(1000);
                } catch (InterruptedException e) {
                    return;
                }
                Process.killProcess(Process.myPid());
            }
        };
        hardStop.setDaemon(true);
        hardStop.setPriority(Thread.MAX_PRIORITY); // This thread has the lowest, and passes it on.
        hardStop.start();
        try {
            AppUtil.getInstance().restartApp(0);
        } catch (RuntimeException e) {
            hardStop.interrupt(); // Nothing would start the app again.
            throw e;
        }
    }

    /**
     * The app crashed, maybe in the middle of an OpMode. Without this the motors would keep their power
     * until the hub notices that nobody talks to it. The SDK does the same before it restarts the app
     * for a stuck OpMode, with the same limit: a hub that does not answer must not stop the restart.
     */
    private void stopMotors() {
        final OpModeManagerImpl m = manager;
        if (m == null || m.getHardwareMap() == null) return;
        Thread stop = new Thread("K Load stops the motors") {
            @Override
            public void run() {
                for (RobotCoreLynxUsbDevice hub : m.getHardwareMap().getAll(RobotCoreLynxUsbDevice.class)) {
                    try {
                        hub.lockNetworkLockAcquisitions();
                        hub.failSafe();
                    } catch (Throwable t) {
                        RobotLog.ee(TAG, t, "could not stop the motors of a hub"); // The next hub still can.
                    }
                }
            }
        };
        stop.setDaemon(true);
        stop.setUncaughtExceptionHandler(new Thread.UncaughtExceptionHandler() {
            @Override
            public void uncaughtException(Thread t, Throwable e) {
                RobotLog.ee(TAG, e, "could not stop the motors"); // Not our own handler again.
            }
        });
        stop.start();
        try {
            stop.join(250);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        note(stop.isAlive() ? "the hubs did not confirm in time that the motors stopped" : "told the hubs to stop the motors");
    }

    @Override
    public String opMode() {
        return idle.opMode(manager);
    }

    @Override
    public boolean stopOpMode() {
        OpModeManagerImpl m = manager;
        String name = opMode();
        if (name == null) return true;
        try {
            AppUtil.getInstance().showToast(UILocation.BOTH, "KLoad stops " + name + " to load new code");
        } catch (RuntimeException e) {
            problem(e); // Only the message. The robot must still stop.
        }
        m.initOpMode(OpModeManager.DEFAULT_OP_MODE_NAME); // What STOP on the Driver Station comes down to.
        long end = System.nanoTime() + STOP_MS * 1_000_000;
        while (opMode() != null) {
            if (System.nanoTime() > end) return false;
            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                return false;
            }
        }
        return true;
    }

    @Override
    public boolean whenIdle(final Runnable action) {
        final boolean[] ran = {false};
        // The SDK needs this same lock to look up an OpMode, so none can start until we are done. If INIT
        // was pressed, idle() sees it, and then the OpMode starts as soon as we let go.
        RegisteredOpModes.getInstance().lockOpModesWhile(new Runnable() {
            @Override
            public void run() {
                if (!idle()) return;
                // The SDK may be between two steps of starting an OpMode, where idle() can't see it yet.
                try {
                    Thread.sleep(100);
                } catch (InterruptedException e) {
                    return;
                }
                if (!idle()) return;
                action.run();
                ran[0] = true;
            }
        });
        return ran[0];
    }

    @Override
    public void tell(String message) {
        RobotLog.ww(TAG, message);
        // The SDK would show the same words again after every swap and robot restart.
        if (!RobotLog.getGlobalWarningMessage().message.contains(message)) RobotLog.addGlobalWarningMessage(message);
    }

    @Override
    public void note(String message) {
        JOURNAL.note(message);
        RobotLog.ii(TAG, "%s", message);
    }

    // ---- Small helpers ----

    /** Sends the Driver Station the new list. Without a network the SDK sends it when one connects. */
    private void sendList() {
        try {
            String json = SimpleGson.getInstance().toJson(RegisteredOpModes.getInstance().getOpModes());
            NetworkConnectionHandler.getInstance().sendCommand(new Command(CommandList.CMD_NOTIFY_OP_MODE_LIST, json));
        } catch (RuntimeException e) {
            problem(e);
        }
    }

    @SuppressWarnings("deprecation") // Still the only way to list classes, and what the SDK does too.
    private static List<String> classNames(String path) throws IOException {
        DexFile dex = new DexFile(path);
        try {
            return Collections.list(dex.entries());
        } finally {
            dex.close();
        }
    }

    /**
     * Which install this is. Hashes the end of the APK, which holds a checksum of every file in it
     * (hashing all of it would slow every start), and the time Android installed it, so that
     * installing the same file again counts too.
     */
    private static String appIdentity(Context context, String apk) throws Exception {
        long installed = context.getPackageManager().getPackageInfo(context.getPackageName(), 0).lastUpdateTime;
        RandomAccessFile f = new RandomAccessFile(apk, "r");
        try {
            byte[] tail = new byte[(int) Math.min(f.length(), 4 * 1024 * 1024)];
            f.seek(f.length() - tail.length);
            f.readFully(tail);
            return Bytes.sha256((installed + " " + Bytes.sha256(tail)).getBytes(Bytes.UTF8));
        } finally {
            f.close();
        }
    }

    private String asset(String name) throws IOException {
        InputStream in;
        try {
            in = context.getAssets().open(name);
        } catch (IOException e) {
            throw new IOException("the app has no " + name + ". See the K Load README");
        }
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] b = new byte[4096];
            for (int n; (n = in.read(b)) > 0; ) out.write(b, 0, n);
            return new String(out.toByteArray(), Bytes.UTF8);
        } finally {
            in.close();
        }
    }
}
