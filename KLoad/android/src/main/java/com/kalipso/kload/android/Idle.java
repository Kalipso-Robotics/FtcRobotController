package com.kalipso.kload.android;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import java.lang.reflect.Field;
import java.util.concurrent.atomic.AtomicReference;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;

/**
 * Which OpMode runs or is about to. Between INIT on the Driver Station and the start of the
 * OpMode, the SDK's public name still says that none runs, so this reads where the SDK keeps the
 * request. If a future SDK renames those fields, the constructor throws and K Load turns itself off.
 */
final class Idle {
    private final Field request, requested, taken, takenName;

    Idle() throws ReflectiveOperationException {
        request = field(OpModeManagerImpl.class, "nextOpModeState");
        requested = field(Class.forName(OpModeManagerImpl.class.getName() + "$OpModeStateTransition", false, OpModeManagerImpl.class.getClassLoader()),
                "queuedOpModeMetadata");
        taken = field(OpModeManagerImpl.class, "opModeSwapNeeded");
        takenName = field(OpModeManagerImpl.class, "queuedOpModeMetadata");
    }

    private static Field field(Class<?> c, String name) throws ReflectiveOperationException {
        Field f = c.getDeclaredField(name);
        f.setAccessible(true);
        return f;
    }

    /** Null if there is none. A request to stop is no OpMode. It can stay there for good if the robot itself did not start. */
    String opMode(OpModeManagerImpl m) {
        if (m == null) return null;
        String active = m.getActiveOpModeName();
        if (!OpModeManager.DEFAULT_OP_MODE_NAME.equals(active)) return active;
        try {
            Object next = ((AtomicReference<?>) request.get(m)).get();
            OpModeMeta o = next == null ? null : (OpModeMeta) requested.get(next);
            if (starts(o)) return o.name;
            o = taken.getBoolean(m) ? (OpModeMeta) takenName.get(m) : null;
            return starts(o) ? o.name : null;
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    private static boolean starts(OpModeMeta o) {
        return o != null && !OpModeManager.DEFAULT_OP_MODE_NAME.equals(o.name);
    }
}
