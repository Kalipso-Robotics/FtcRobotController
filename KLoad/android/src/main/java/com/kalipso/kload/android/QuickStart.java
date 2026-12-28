package com.kalipso.kload.android;

import android.content.Context;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbManager;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import com.kalipso.kload.Bytes;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.ftccommon.FtcRobotControllerService;
import com.qualcomm.robotcore.eventloop.EventLoopManager;
import com.qualcomm.robotcore.robot.RobotStatus;
import com.qualcomm.robotcore.util.ThreadPool;
import com.qualcomm.robotcore.wifi.NetworkType;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.RandomAccessFile;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.util.TreeSet;
import java.util.concurrent.Future;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;

/**
 * The first start after a push, without the SDK's two fixed waits. The SDK sleeps 5 s so that Android can find
 * the USB devices, which it has done long ago when only the app restarted. This checks that instead: the devices
 * must be exactly those from before the restart. Then the SDK waits up to 3 s for a Wi-Fi client address, which a
 * Control Hub never gets, because it is the access point. This checks that the hub has its own address instead.
 *
 * <p>Every other start is the SDK's own, and so is this one if anything here is not as expected. The SDK has no
 * setting for it, so this runs the SDK's own steps in the SDK's order through reflection. All of them are looked
 * up before anything is touched. If a step fails, the SDK starts the robot again from the top, waits included.
 */
final class QuickStart {
    /** Android has found its USB devices by then, no matter when the app started. */
    private static final long BOOTED_MS = 120_000;
    /** A list from before a push is for the start right after it. */
    private static final long FRESH_MS = 60_000;
    /** The SDK must still be in its 5 s sleep when it is woken, with time to spare. */
    private static final long ASLEEP_MS = 3000;

    interface Log {
        void note(String message);
    }

    private final Context activity;
    private final Object loop;
    private final Log log;
    private final long since;
    private final Handler main = new Handler(Looper.getMainLooper());
    private final FtcRobotControllerService service;
    private final Object steps;
    private final Method create, network, start;
    private final Field future, eventLoop, idleLoop, loopManager;
    private volatile Future<?> mine;

    private QuickStart(Context activity, FtcEventLoop loop, long since, Log log) throws ReflectiveOperationException {
        this.activity = activity;
        this.loop = loop;
        this.since = since;
        this.log = log;
        service = (FtcRobotControllerService) field(activity.getClass(), "controllerService").get(activity);
        if (service == null) throw new NoSuchFieldException("the SDK's service is not there yet");
        Class<?> own = FtcRobotControllerService.class;
        future = field(own, "robotSetupFuture");
        eventLoop = field(own, "eventLoop");
        idleLoop = field(own, "idleEventLoop");
        loopManager = field(own, "eventLoopManager");
        Class<?> setup = Class.forName(own.getName() + "$RobotSetupRunnable", false, own.getClassLoader());
        Constructor<?> make = setup.getDeclaredConstructor(own, Runnable.class);
        make.setAccessible(true);
        steps = make.newInstance(service, null);
        create = method(setup, "initializeEventLoopAndRobot");
        network = method(setup, "waitForNetwork");
        start = method(setup, "startRobot");
    }

    /** Call from the SDK's OnCreateEventLoop hook. {@code since} is when that hook began. */
    static void begin(Context activity, FtcEventLoop loop, long since, Log log) {
        try {
            final QuickStart q = new QuickStart(activity, loop, since, log);
            // After the SDK has called everyone's hooks, as it would have during its sleep.
            q.main.post(new Runnable() {
                @Override
                public void run() {
                    q.takeOver();
                }
            });
        } catch (Throwable t) {
            log.note("normal start, because this SDK is not as expected: " + t);
        }
    }

    /** On the main thread, like the SDK's own robot restart, so the two can't mix. */
    private void takeOver() {
        try {
            synchronized (service) {
                Future<?> sdk = (Future<?>) future.get(service);
                if (sdk == null || sdk.isDone() || eventLoop.get(service) != loop || service.getRobotStatus() != RobotStatus.SCANNING_USB
                        || SystemClock.elapsedRealtime() - since > ASLEEP_MS) {
                    log.note("normal start, because the SDK is not in its wait for USB devices");
                    return;
                }
                sdk.cancel(true);
                mine = ThreadPool.getDefault().submit(new Runnable() {
                    @Override
                    public void run() {
                        startRobot();
                    }
                });
                future.set(service, mine); // So the SDK stops this one when someone restarts the robot.
            }
        } catch (Throwable t) {
            startOver(t);
        }
    }

    private void startRobot() {
        try {
            long end = SystemClock.elapsedRealtime() + 2000;
            while (service.getRobotStatus() != RobotStatus.ABORT_DUE_TO_INTERRUPT) {
                if (SystemClock.elapsedRealtime() > end) throw new IOException("the SDK did not leave its wait");
                Thread.sleep(5);
            }
            create.invoke(steps);
            network.invoke(steps);
            connect();
            start.invoke(steps);
            log.note("quick start: the robot was ready " + (SystemClock.elapsedRealtime() - since) + " ms after K Load began");
        } catch (InterruptedException e) {
            // The SDK is restarting or closing the robot.
        } catch (InvocationTargetException e) {
            if (!(e.getCause() instanceof InterruptedException)) startOver(e.getCause());
        } catch (Throwable t) {
            startOver(t);
        }
    }

    /** What the SDK does next itself, but with a check that the hub's own address is there in place of the 3 s. */
    private void connect() throws Exception {
        final NetworkConnectionHandler handler = NetworkConnectionHandler.getInstance();
        NetworkType type = NetworkConnectionHandler.getNetworkType(activity);
        if (type != NetworkType.RCWIRELESSAP) return;
        if (NetworkInterface.getByInetAddress(InetAddress.getByName("192.168.43.1")) == null) {
            log.note("the hub's Wi-Fi address is not there yet, so the SDK waits for it");
            return;
        }
        EventLoopManager manager = (EventLoopManager) loopManager.get(service);
        handler.pushNetworkConnectionCallback(manager); // First, so that no early packet is lost. The SDK's own push replaces it.
        handler.pushReceiveLoopCallback(manager);
        handler.init(type, activity);
        if (!handler.isNetworkConnected()) return;
        // The SDK's wait ends at once in a thread that is interrupted. The thread is only for this.
        Thread t = new Thread("K Load network") {
            @Override
            public void run() {
                interrupt();
                handler.handleConnectionInfoAvailable();
            }
        };
        t.start();
        t.join();
    }

    /** The SDK's normal start, from the top. */
    private void startOver(final Throwable why) {
        log.note("quick start failed, so the SDK starts the robot: " + why);
        main.post(new Runnable() {
            @Override
            public void run() {
                try {
                    synchronized (service) {
                        // Someone has restarted the robot since.
                        if (eventLoop.get(service) != loop || (mine != null && future.get(service) != mine)) return;
                        service.setupRobot((FtcEventLoop) loop, (com.qualcomm.robotcore.eventloop.EventLoop) idleLoop.get(service), null);
                    }
                } catch (Throwable t) {
                    log.note("press Restart Robot on the Driver Station, the robot did not start: " + t);
                }
            }
        });
    }

    // ---- The USB devices ----

    /** Notes the USB devices for the next start. Never throws: without the note that start is a normal one. */
    static void remember(Context context, File note, Log log) {
        try {
            note.delete(); // One that can't be written over must not stay.
            FileOutputStream out = new FileOutputStream(note);
            try {
                out.write((SystemClock.elapsedRealtime() + "\n" + usb(context) + "\nend").getBytes(Bytes.UTF8));
            } finally {
                out.close();
            }
        } catch (Throwable t) {
            log.note("the next start is a normal one, because the USB devices could not be noted: " + t);
        }
    }

    /** Whether only the app restarted and the USB devices are the same. Takes the note away, so it counts once. */
    static boolean unchanged(Context context, File note, Log log) {
        try {
            if (!note.isFile()) return false;
            byte[] b;
            RandomAccessFile in = new RandomAccessFile(note, "r");
            try {
                b = new byte[(int) Math.min(in.length(), 64 * 1024)];
                in.readFully(b);
            } finally {
                in.close();
            }
            if (note.delete() && same(new String(b, Bytes.UTF8), SystemClock.elapsedRealtime(), usb(context))) return true;
            log.note("normal start, because the hub was just switched on or its USB devices changed");
            return false;
        } catch (Throwable t) {
            log.note("normal start, because the USB devices could not be compared: " + t);
            return false;
        }
    }

    /** {@code now} counts from when the hub was switched on, so after a power cut it is too small. */
    static boolean same(String note, long now, String usb) {
        int line = note.indexOf('\n');
        if (line < 0 || !note.endsWith("\nend")) return false;
        long then;
        try {
            then = Long.parseLong(note.substring(0, line));
        } catch (NumberFormatException e) {
            return false;
        }
        return then >= BOOTED_MS && now >= then && now - then <= FRESH_MS && note.equals(then + "\n" + usb + "\nend");
    }

    /** The name has a number that Android raises each time a device is plugged in or resets. */
    private static String usb(Context context) {
        TreeSet<String> all = new TreeSet<String>();
        for (UsbDevice d : ((UsbManager) context.getSystemService(Context.USB_SERVICE)).getDeviceList().values()) {
            all.add(d.getDeviceName() + " " + d.getVendorId() + ":" + d.getProductId());
        }
        return all.toString();
    }

    private static Field field(Class<?> c, String name) throws NoSuchFieldException {
        for (; c != null; c = c.getSuperclass()) {
            try {
                Field f = c.getDeclaredField(name);
                f.setAccessible(true);
                return f;
            } catch (NoSuchFieldException e) {
                // Maybe its parent has it.
            }
        }
        throw new NoSuchFieldException(name);
    }

    private static Method method(Class<?> c, String name) throws NoSuchMethodException {
        Method m = c.getDeclaredMethod(name);
        m.setAccessible(true);
        return m;
    }
}
