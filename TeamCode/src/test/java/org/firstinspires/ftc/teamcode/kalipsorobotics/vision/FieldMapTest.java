package org.firstinspires.ftc.teamcode.kalipsorobotics.vision;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.junit.Test;

public class FieldMapTest {
    private static final double FIELD = FieldConfig.FIELD_MM;

    private static FieldMap map() {
        FieldMap m = FieldMap.tryLoad();
        assertNotNull(FieldMap.loadError, m);
        return m;
    }

    /** A tag pose in an alliance frame, mm: the planar conversion of research R3 (tagFieldXY) plus z. */
    static double[] ours(FieldMap.TagPose p, AllianceColor alliance) {
        double[] xy = FieldMap.toAllianceXY(p, alliance);
        return new double[]{xy[0], xy[1], p.pos[2] * 1000};
    }

    @Test
    public void everyHiveTagHasTwoPoses_upIsHigher() {
        FieldMap m = map();
        for (int id = 30; id <= 45; id++) {
            FieldMap.TagPose[] c = m.candidates(id);
            assertEquals(2, c.length);
            assertTrue(c[0].cellUp);
            assertTrue(!c[1].cellUp);
            assertTrue(c[0].pos[2] > c[1].pos[2]);
        }
        assertNull(m.candidates(24));
        assertNull(m.candidates(46));
        assertEquals(82.55, m.tagSizeMm, 0.01);
    }

    /** Tag centres from the official BIOBUZZ field CAD (2026-11-26), Red frame, shifted by (FIELD - 3585.7) / 2 for our field size. */
    @Test
    public void tagCentresMatchFieldCad() {
        FieldMap m = map();
        double d = (FIELD - 3585.7) / 2;
        double[] xs = {1304.1 + d, 1399.4 + d, 1539.1 + d, 1634.3 + d};
        for (int i = 0; i < 4; i++) {
            FieldMap.TagPose[] c = m.candidates(34 + i);
            assertArrayEquals(new double[]{xs[i], 2125.8 + d, 1264.6}, ours(c[0], AllianceColor.RED), 0.5);
            assertArrayEquals(new double[]{xs[i], 2087.7 + d, 902.2}, ours(c[1], AllianceColor.RED), 0.5);
        }
        assertArrayEquals(new double[]{1634.3 + d, 1460.0 + d, 1264.6}, ours(m.candidates(30)[0], AllianceColor.RED), 0.5);
        assertArrayEquals(new double[]{2281.6 + d, 1498.0 + d, 902.2}, ours(m.candidates(42)[1], AllianceColor.RED), 0.5);
    }

    /** Temporary cross-check against today's CAD formula, red AND blue (deleted in T027 with tagFieldXYZ). */
    @Test
    public void fmapAgreesWithTagFieldXYZ_redAndBlue() {
        FieldMap m = map();
        for (AllianceColor a : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            for (int id = 30; id <= 45; id++) {
                for (FieldMap.TagPose p : m.candidates(id)) {
                    double[] want = AprilTagConfig.tagFieldXYZ(id, p.cellUp, a);
                    assertArrayEquals("id " + id + " up=" + p.cellUp + " " + a, want, ours(p, a), 0.5);
                }
            }
        }
    }

    @Test
    public void heightsMatchCellTagHeight() {
        FieldMap m = map();
        for (int id = 30; id <= 45; id++) {
            for (FieldMap.TagPose p : m.candidates(id)) {
                assertEquals(AprilTagConfig.cellTagHeightMm(p.cellUp), p.pos[2] * 1000, 1.0);
            }
        }
    }

    @Test
    public void missingResourceReturnsNullAndNamesTheFile() {
        assertNull(FieldMap.tryLoad("nosuchdir"));
        assertTrue(FieldMap.loadError, FieldMap.loadError.contains("biobuzz_start.fmap"));
        assertNotNull(FieldMap.tryLoad()); // the real one still loads, and clears the message
        assertNull(FieldMap.loadError);
    }
}
