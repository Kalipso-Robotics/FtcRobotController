package com.kalipso.kload.android;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** When the SDK's wait for USB devices may be left out. */
public class QuickStartTest {
    private static final String USB = "[/dev/bus/usb/001/004 1133:2085]";

    private static String note(long at, String usb) {
        return at + "\n" + usb + "\nend";
    }

    @Test public void onlyRightAfterAPushWithTheSameDevices() {
        assertTrue(QuickStart.same(note(500_000, USB), 510_000, USB));
        assertTrue("no devices, before and after", QuickStart.same(note(500_000, "[]"), 510_000, "[]"));
        assertFalse("one is missing", QuickStart.same(note(500_000, USB), 510_000, "[]"));
        assertFalse("one is new", QuickStart.same(note(500_000, "[]"), 510_000, USB));
        assertFalse("it was reset, so it has a new number", QuickStart.same(note(500_000, USB), 510_000, USB.replace("004", "005")));
        assertFalse("a power cut, so the clock began again", QuickStart.same(note(500_000, USB), 40_000, USB));
        assertFalse("the hub was just switched on", QuickStart.same(note(100_000, USB), 110_000, USB));
        assertFalse("an old note", QuickStart.same(note(500_000, USB), 600_000, USB));
        assertFalse("cut off", QuickStart.same(note(500_000, USB).substring(0, 20), 510_000, USB));
        assertFalse("empty", QuickStart.same("", 510_000, USB));
        assertFalse("damaged", QuickStart.same("x\n" + USB + "\nend", 510_000, USB));
    }
}
