package com.kalipso.kload.android;

import com.kalipso.kload.Host;
import com.kalipso.kload.HotNames;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.exception.DuplicateNameException;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Collection;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndInstance;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;

/**
 * Swaps the team's OpModes in the SDK's list. The SDK has no public way to remove one, so this uses
 * three protected members of RegisteredOpModes, and puts its own maps in two of them. If a future SDK renames them, the constructor throws
 * and K Load turns itself off.
 */
final class OpModeList {
    private final RegisteredOpModes sdk;
    private final HotNames names;
    private final Host host;
    private final Field classes;
    private final Method unregister;
    /** The installed app's own OpModes, while hot ones stand in for them. */
    private final Map<String, OpModeMetaAndClass> installed = new LinkedHashMap<String, OpModeMetaAndClass>();
    /** Null means the installed app's OpModes. Empty means none, after a failure. */
    private List<OpModeMetaAndClass> hot;
    /** Nothing that can move the robot may be listed, after a failure. */
    private boolean stopped = false;
    /** The hot classes that are in the SDK's list now. */
    private final Set<Class<?>> placed = new HashSet<Class<?>>();
    /** The SDK built its list again and ours are not in it yet. Only used while the list is locked. */
    private boolean stale = false;

    @SuppressWarnings("unchecked")
    OpModeList(RegisteredOpModes sdk, HotNames names, Host host) throws ReflectiveOperationException {
        this.sdk = sdk;
        this.names = names;
        this.host = host;
        classes = RegisteredOpModes.class.getDeclaredField("opModeClasses");
        classes.setAccessible(true);
        // Every OpMode the SDK lists goes through this map. So while hot code runs, or nothing may, the
        // installed copy of a team OpMode is stopped here and can't be started even for a moment.
        Map<String, OpModeMetaAndClass> gate = new LinkedHashMap<String, OpModeMetaAndClass>() {
            private static final long serialVersionUID = 1L;

            @Override
            public OpModeMetaAndClass put(String name, OpModeMetaAndClass o) {
                // After a failure also the team classes that stay as installed. They could still move the robot.
                if (stopped && OpModeList.this.names.isTeam(o.clazz.getName())) return null;
                if (hot != null && OpModeList.this.names.isHot(o.clazz.getName()) && !isHot(o.clazz)) {
                    installed.put(name, o);
                    return null;
                }
                return super.put(name, o);
            }

            /**
             * Only a reader of the whole list asks for this, never the SDK while it builds one. So whoever reads
             * it first, such as FTC Dashboard on its own thread, already gets the hot ones.
             */
            @Override
            public Collection<OpModeMetaAndClass> values() {
                if (stale) {
                    try {
                        place();
                    } catch (RuntimeException e) {
                        // The reader still gets the rest. K Load's own apply() fails the same way, and reports it.
                    }
                }
                return super.values();
            }
        };
        gate.putAll(all());
        classes.set(sdk, gate); // K Load starts before the SDK builds its list, so nobody else uses it yet.
        // OpModes that were made as objects: Blocks, and those of a registrar such as Road Runner's tuning.
        Field objects = RegisteredOpModes.class.getDeclaredField("opModeInstances");
        objects.setAccessible(true);
        Map<String, OpModeMetaAndInstance> second = new LinkedHashMap<String, OpModeMetaAndInstance>() {
            private static final long serialVersionUID = 1L;

            @Override
            public OpModeMetaAndInstance put(String name, OpModeMetaAndInstance o) {
                // The SDK's own OpMode that stops the robot must always be there.
                boolean fine = !stopped || o.instance instanceof PushFailed || name.equals(OpModeManager.DEFAULT_OP_MODE_NAME);
                return fine ? super.put(name, o) : null;
            }
        };
        second.putAll((Map<String, OpModeMetaAndInstance>) objects.get(sdk));
        objects.set(sdk, second);
        unregister = RegisteredOpModes.class.getDeclaredMethod("unregister", OpModeMeta.class);
        unregister.setAccessible(true);
    }

    /** Finds the OpModes among these classes. */
    @SuppressWarnings("unchecked")
    static List<OpModeMetaAndClass> find(List<Class<?>> all) {
        List<OpModeMetaAndClass> out = new ArrayList<OpModeMetaAndClass>();
        Set<String> taken = new HashSet<String>();
        for (Class<?> c : all) {
            TeleOp t = c.getAnnotation(TeleOp.class);
            Autonomous a = c.getAnnotation(Autonomous.class);
            if (t == null && a == null || c.isAnnotationPresent(Disabled.class)) continue;
            // The SDK can't make an object of an inner class that is not static.
            if (!OpMode.class.isAssignableFrom(c) || Modifier.isAbstract(c.getModifiers()) || !Modifier.isPublic(c.getModifiers())
                    || c.getEnclosingClass() != null && !Modifier.isStatic(c.getModifiers())) {
                throw new IllegalStateException(c.getSimpleName() + " has an OpMode annotation but is not a public OpMode class of its own or a public static one");
            }
            String name = t != null ? t.name() : a.name();
            if (name.isEmpty()) name = c.getSimpleName();
            if (!taken.add(name)) throw new IllegalStateException("two OpModes are called " + name + ". Give one another name");
            String group = t != null ? t.group() : a.group();
            OpModeMeta.Builder m = new OpModeMeta.Builder()
                    .setName(name)
                    .setGroup(group.isEmpty() ? OpModeMeta.DefaultGroup : group)
                    .setFlavor(t != null ? OpModeMeta.Flavor.TELEOP : OpModeMeta.Flavor.AUTONOMOUS)
                    .setSource(OpModeMeta.Source.ANDROID_STUDIO);
            if (t == null && !a.preselectTeleOp().isEmpty()) m.setTransitionTarget(a.preselectTeleOp());
            out.add(new OpModeMetaAndClass(m.build(), (Class<OpMode>) c));
        }
        return out;
    }

    /** Uses these OpModes from now on. Null for the installed app's own. */
    void use(List<OpModeMetaAndClass> next) {
        hot = next;
        apply();
    }

    /** No team code from now on, until the app starts again. Call it before the SDK builds its list. */
    void stop() {
        stopped = true;
        use(new ArrayList<OpModeMetaAndClass>());
    }

    /** The SDK builds its list again, and holds its lock. */
    void rebuilding() {
        stale = true;
    }

    /** Puts the chosen OpModes in the SDK's list. Also needed after the SDK rebuilds its list. */
    void apply() {
        sdk.lockOpModesWhile(new Runnable() {
            @Override
            public void run() {
                place();
            }
        });
    }

    private void place() {
        stale = false;
        for (OpModeMetaAndClass o : new ArrayList<OpModeMetaAndClass>(all().values())) {
            if (!(stopped ? names.isTeam(o.clazz.getName()) : names.isHot(o.clazz.getName()))) continue;
            if (!placed.contains(o.clazz)) installed.put(o.meta.name, o);
            remove(o.meta);
        }
        placed.clear();
        if (hot == null) {
            for (OpModeMetaAndClass o : installed.values()) sdk.register(o.meta, o.clazz);
            installed.clear();
        } else {
            for (OpModeMetaAndClass o : hot) {
                try {
                    sdk.register(o.meta, o.clazz);
                } catch (DuplicateNameException e) {
                    // One made with Blocks, OnBotJava or a registrar. The SDK adds the class name then too.
                    String name = o.meta.name + "-" + o.clazz.getSimpleName();
                    sdk.register(OpModeMeta.Builder.wrap(o.meta).setName(name).build(), o.clazz);
                    host.tell("Your OpMode " + o.meta.name + " is listed as " + name + ", because one that is not in TeamCode has the same name");
                }
                placed.add(o.clazz);
            }
        }
    }

    private boolean isHot(Class<?> c) {
        for (OpModeMetaAndClass o : hot) if (o.clazz == c) return true;
        return false;
    }

    @SuppressWarnings("unchecked")
    private Map<String, OpModeMetaAndClass> all() {
        try {
            return (Map<String, OpModeMetaAndClass>) classes.get(sdk);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    private void remove(OpModeMeta meta) {
        try {
            unregister.invoke(sdk, meta);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        } catch (InvocationTargetException e) {
            throw new IllegalStateException(e.getCause());
        }
    }
}
