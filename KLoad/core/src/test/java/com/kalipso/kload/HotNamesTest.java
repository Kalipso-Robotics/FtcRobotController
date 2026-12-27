package com.kalipso.kload;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class HotNamesTest {
    @Test
    public void onlyTeamCodeIsHotAndDriversStay() {
        HotNames n = new HotNames("org.firstinspires.ftc.teamcode");
        n.keep("org.firstinspires.ftc.teamcode.Pinpoint");
        assertTrue(n.isHot("org.firstinspires.ftc.teamcode.auto.Red"));
        assertTrue(n.isHot("org.firstinspires.ftc.teamcode.PinpointUser"));
        assertFalse(n.isHot("org.firstinspires.ftc.teamcode.Pinpoint"));
        assertFalse(n.isHot("org.firstinspires.ftc.teamcode.Pinpoint$State"));
        assertFalse(n.isHot("org.firstinspires.ftc.teamcodeextra.Red"));
        assertFalse(n.isHot("org.ksuite.dash.Dash"));
        assertFalse(n.isHot("com.kalipso.kload.Engine"));
        assertFalse(n.isHot("com.qualcomm.robotcore.hardware.DcMotor"));
    }

    @Test
    public void aHotPackageThatReachesTheSdkOrKDashIsRefused() {
        for (String p : new String[]{"", "org", "org.ksuite", "org.ksuite.dash", "org.firstinspires.ftc", "com.qualcomm.robotcore", "com"}) {
            try {
                new HotNames(p);
            } catch (IllegalArgumentException expected) {
                continue;
            }
            throw new AssertionError("it allowed '" + p + "'");
        }
        new HotNames("org.firstinspires.ftc.teamcode.kalipsorobotics", "org.team23346");
    }
}
