package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import com.google.gson.Gson;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;

import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.Reader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/**
 * The four bundled Limelight field maps (resources/fieldmaps/biobuzz_*.fmap), reduced to the two spots each Hive tag
 * can be in: its Cell UP (high) or DOWN (low). Parsed once; immutable afterwards.
 *
 * Everything here is in the field map's own frame: metres, right-handed, origin at the field centre, z up. Only the final
 * planar camera pose is turned into our frame (solveCamera): x = C + 1000*y_ll, y = C + 1000*x_ll, theta = pi/2 - yaw_ll,
 * and for BLUE the field is then turned 180 deg. (Doing 3D rotations in our frame would flip rotation signs: our frame
 * swaps x and y, which is a reflection.)
 */
public final class FieldMap {
    private static final String[] FILES = {"biobuzz_start.fmap", "biobuzz_red_tipped.fmap", "biobuzz_blue_tipped.fmap", "biobuzz_both_tipped.fmap"};
    private static final double TAG_SIZE_MM = 82.55;
    private static final double SAME_SPOT_M = 0.001; // transforms further apart than this are different spots
    private static final double C = FieldConfig.FIELD_MM / 2;

    /** Why the last tryLoad() failed (file + reason); null when it worked. */
    public static String loadError;
    private static FieldMap cached;
    private static String cachedError;
    private static boolean tried;

    /** One spot of one tag. pos in metres; rot columns = tag X (out of the face), Y, Z axes in the field. */
    public static final class TagPose {
        public final int id;
        public final boolean cellUp;
        public final double[] pos;
        public final double[][] rot;

        TagPose(int id, boolean cellUp, double[] pos, double[][] rot) {
            this.id = id;
            this.cellUp = cellUp;
            this.pos = pos;
            this.rot = rot;
        }
    }

    /** Camera pose from one tag (step A). */
    public static final class CameraFix {
        public final Position camInField; // our frame (alliance), mm / rad
        public final double camZMm;       // camera height implied by p: sanity readout only
        public final double camPitchDeg;  // approximate camera pitch implied: sanity readout only

        CameraFix(Position camInField, double camZMm, double camPitchDeg) {
            this.camInField = camInField;
            this.camZMm = camZMm;
            this.camPitchDeg = camPitchDeg;
        }
    }

    private final TagPose[][] poses = new TagPose[46][];
    public final double tagSizeMm;

    private FieldMap(double tagSizeMm) {
        this.tagSizeMm = tagSizeMm;
    }

    /** UP at index 0, DOWN at index 1; null for an id that is not a Hive tag. */
    public TagPose[] candidates(int id) {
        return id >= 0 && id < poses.length ? poses[id] : null;
    }

    /** The bundled maps, parsed once per app run. Null (see loadError) when anything is missing or wrong. */
    public static synchronized FieldMap tryLoad() {
        if (!tried) {
            tried = true;
            cached = tryLoad("fieldmaps");
            cachedError = loadError;
        }
        loadError = cachedError;
        return cached;
    }

    /** Same, from another resource directory, never cached (tests). */
    public static synchronized FieldMap tryLoad(String resourceDir) {
        try {
            loadError = null;
            return load(resourceDir);
        } catch (Exception e) {
            if (loadError == null) loadError = resourceDir + ": " + e;
            return null;
        }
    }

    private static final class Fmap { List<Fid> fiducials; }
    private static final class Fid { int id; double size; double[] transform; }

    private static FieldMap load(String dir) throws Exception {
        List<TagPose>[] spots = newSpotLists();
        double size = Double.NaN;
        for (String file : FILES) {
            String path = dir + "/" + file;
            InputStream in = FieldMap.class.getClassLoader().getResourceAsStream(path);
            if (in == null) {
                loadError = path + " missing: full install from Android Studio needed";
                return null;
            }
            Fmap fmap;
            try (Reader reader = new InputStreamReader(in, StandardCharsets.UTF_8)) {
                fmap = new Gson().fromJson(reader, Fmap.class);
            } catch (Exception e) {
                loadError = path + " unreadable: " + e;
                return null;
            }
            if (fmap == null || fmap.fiducials == null) {
                loadError = path + " has no fiducials";
                return null;
            }
            for (Fid f : fmap.fiducials) {
                if (f.id < 30 || f.id > 45 || f.transform == null || f.transform.length != 16) {
                    loadError = path + ": bad fiducial " + f.id;
                    return null;
                }
                if (Math.abs(f.size - TAG_SIZE_MM) > 0.01) {
                    loadError = path + ": tag " + f.id + " size " + f.size + " is not " + TAG_SIZE_MM;
                    return null;
                }
                size = f.size;
                addIfNew(spots[f.id], f.id, f.transform);
            }
        }
        FieldMap map = new FieldMap(size);
        for (int id = 30; id <= 45; id++) {
            List<TagPose> list = spots[id];
            if (list.size() != 2) {
                loadError = dir + ": tag " + id + " has " + list.size() + " distinct spots, expected 2";
                return null;
            }
            TagPose a = list.get(0), b = list.get(1);
            TagPose up = a.pos[2] >= b.pos[2] ? a : b;
            TagPose down = up == a ? b : a;
            map.poses[id] = new TagPose[]{new TagPose(id, true, up.pos, up.rot), new TagPose(id, false, down.pos, down.rot)};
        }
        return map;
    }

    @SuppressWarnings("unchecked")
    private static List<TagPose>[] newSpotLists() {
        List<TagPose>[] spots = new List[46];
        for (int i = 0; i < spots.length; i++) spots[i] = new ArrayList<>();
        return spots;
    }

    /** Row-major 4x4: translation = [3], [7], [11]; rotation = the upper-left 3x3. */
    private static void addIfNew(List<TagPose> list, int id, double[] t) {
        double[] pos = {t[3], t[7], t[11]};
        for (TagPose existing : list) {
            double d = Math.sqrt(sq(existing.pos[0] - pos[0]) + sq(existing.pos[1] - pos[1]) + sq(existing.pos[2] - pos[2]));
            if (d <= SAME_SPOT_M) return;
        }
        double[][] rot = {{t[0], t[1], t[2]}, {t[4], t[5], t[6]}, {t[8], t[9], t[10]}};
        list.add(new TagPose(id, false, pos, rot));
    }

    private static double sq(double v) {
        return v * v;
    }

    /** The tag's x/y in an alliance's frame, mm (research R3). */
    public static double[] toAllianceXY(TagPose tag, AllianceColor alliance) {
        double x = C + 1000 * tag.pos[1];
        double y = C + 1000 * tag.pos[0];
        return alliance == AllianceColor.BLUE ? new double[]{2 * C - x, 2 * C - y} : new double[]{x, y};
    }

    /** Step A with the configured axes. */
    public static CameraFix solveCamera(TagPose tag, double[] pM, double[] tMm, AllianceColor alliance) {
        return solveCamera(tag, pM, tMm, alliance, AprilTagConfig.AXES_TARGET_TO_TAG);
    }

    /**
     * Step A: where the camera is on the field, from ONE tag, using positions only.
     *   pM  = camera in the tag's target space, metres (Limelight x right, y down, z into the tag)
     *   tMm = tag in the camera frame, mm (x right, y down, z out of the lens)
     * The camera POSITION comes from p (turned into the tag's axes, then the tag's pose in the field). The camera
     * HEADING is the bearing to the tag on the field plus the bearing at which the camera sees it.
     */
    public static CameraFix solveCamera(TagPose tag, double[] pM, double[] tMm, AllianceColor alliance, double[][] axes) {
        // p in the tag's axes, then the camera on the field (metres).
        double[] pTag = new double[3];
        for (int i = 0; i < 3; i++) pTag[i] = axes[i][0] * pM[0] + axes[i][1] * pM[1] + axes[i][2] * pM[2];
        double[] cam = new double[3];
        for (int j = 0; j < 3; j++) cam[j] = tag.pos[j] + tag.rot[j][0] * pTag[0] + tag.rot[j][1] * pTag[1] + tag.rot[j][2] * pTag[2];

        // Camera heading (fmap yaw, CCW from +x): bearing camera -> tag, plus how far right of the camera's aim the tag is.
        double[] level = TagLocalizer.level(tMm);
        double bearingToTag = Math.atan2(tag.pos[1] - cam[1], tag.pos[0] - cam[0]);
        double yaw = bearingToTag + Math.atan2(level[1], level[0]);

        // Approximate pitch: the tag's elevation from the camera on the field, minus its elevation in the image.
        double horizontal = Math.hypot(tag.pos[0] - cam[0], tag.pos[1] - cam[1]);
        double fieldElevation = Math.atan2(tag.pos[2] - cam[2], horizontal);
        double imageElevation = Math.atan2(-tMm[1], tMm[2]);

        // Into our frame, last.
        double x = C + 1000 * cam[1];
        double y = C + 1000 * cam[0];
        double theta = Math.PI / 2 - yaw;
        if (alliance == AllianceColor.BLUE) {
            x = 2 * C - x;
            y = 2 * C - y;
            theta += Math.PI;
        }
        return new CameraFix(new Position(x, y, MathFunctions.angleWrapRad(theta)), cam[2] * 1000,
                Math.toDegrees(fieldElevation - imageElevation));
    }
}
