package com.kalipso.kload.android;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.concurrent.atomic.AtomicReference;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.teamcode.TeamOpModes.NewDrive;
import org.junit.Test;

/** The SDK's own OpModeManagerImpl, from INIT on the Driver Station up to the OpMode's start. */
public class IdleTest {
    static Object change(OpModeManagerImpl m, String field, Object value) throws Exception {
        Field f = OpModeManagerImpl.class.getDeclaredField(field);
        f.setAccessible(true);
        Object old = f.get(m);
        f.set(m, value);
        return old;
    }

    @Test
    public void anInitThatHasNotStartedYetCountsAsAnOpMode() throws Exception {
        OpModeListTest.giveTheSdkAnApp();
        RegisteredOpModes.getInstance().register("Drive", NewDrive.class);
        OpModeManagerImpl m = OpModeListTest.make(OpModeManagerImpl.class);
        AtomicReference<Object> request = new AtomicReference<Object>();
        change(m, "nextOpModeState", request);
        change(m, "activeOpModeName", OpModeManager.DEFAULT_OP_MODE_NAME);
        Idle idle = new Idle();
        assertNull(idle.opMode(m));
        m.initOpMode(OpModeManager.DEFAULT_OP_MODE_NAME);
        assertNull("stopping is not an OpMode", idle.opMode(m));

        m.initOpMode("Drive");
        assertEquals("INIT was pressed", "Drive", idle.opMode(m));
        // The event loop takes the request, then waits for the list's lock before it changes the name.
        Object next = request.getAndSet(null);
        Method apply = next.getClass().getDeclaredMethod("apply");
        apply.setAccessible(true);
        apply.invoke(next);
        assertEquals(OpModeManager.DEFAULT_OP_MODE_NAME, m.getActiveOpModeName());
        assertEquals("the event loop is about to start it", "Drive", idle.opMode(m));

        change(m, "opModeSwapNeeded", false);
        assertNull(idle.opMode(m));
        change(m, "activeOpModeName", "Drive");
        assertEquals("it runs", "Drive", idle.opMode(m));
    }
}
