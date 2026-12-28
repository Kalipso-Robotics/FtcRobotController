package com.kalipso.kload.android;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.config.ValueProvider;
import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.dashboard.config.variable.BasicVariable;
import com.acmerobotics.dashboard.config.variable.ConfigVariable;
import com.acmerobotics.dashboard.config.variable.CustomVariable;
import com.kalipso.kload.HotNames;
import java.util.Arrays;
import java.util.Collections;
import org.firstinspires.ftc.teamcode.TeamOpModes;
import org.junit.Test;

/** Against the dashboard's real settings code, with only its Android part replaced. */
public class DashboardLinkTest {
    @Config("Arm")
    public static class OldArm {
        public static double kP = 1;
    }

    @Config("Arm")
    public static class NewArm {
        public static double kP = 2;
    }

    @Config
    public static class Lift {
        public static int height = 3;
    }

    private static ConfigVariable<?> get(final String name) {
        final ConfigVariable<?>[] out = new ConfigVariable<?>[1];
        FtcDashboard.CORE.withConfigRoot(root -> out[0] = root.getVariable(name));
        return out[0];
    }

    /** What the dashboard does when someone types a number. */
    @SuppressWarnings({"unchecked", "rawtypes"})
    private static void type(final double value) {
        ((CustomVariable) get("Arm")).getVariable("kP").update((ConfigVariable) new BasicVariable<Double>(new ValueProvider<Double>() {
            @Override
            public Double get() {
                return value;
            }

            @Override
            public void set(Double v) {
            }
        }));
    }

    @Test
    public void editsReachTheCodeThatRuns() throws Exception {
        final CustomVariable installed = ReflectionConfig.createVariableFromClass(OldArm.class);
        FtcDashboard.CORE.withConfigRoot(root -> {
            root.putVariable("Arm", installed);
            root.putVariable("Tuning", ReflectionConfig.createVariableFromClass(TeamOpModes.Tuning.class));
        });
        DashboardLink link = new DashboardLink(getClass().getClassLoader(), new HotNames("org.firstinspires.ftc.teamcode"));

        link.switched(Arrays.<Class<?>>asList(NewArm.class, Lift.class, String.class));
        assertNull("settings that the pushed code no longer has", get("Tuning"));
        type(7);
        assertEquals("the running class changed", 7, NewArm.kP, 0);
        assertEquals("the old one did not", 1, OldArm.kP, 0);

        link.switched(Arrays.<Class<?>>asList(NewArm.class));
        assertNull("settings of deleted code are gone", get("Lift"));

        link.switched(Collections.<Class<?>>emptyList());
        assertSame(installed, get("Arm"));
        assertNotNull(get("Tuning"));
    }
}
