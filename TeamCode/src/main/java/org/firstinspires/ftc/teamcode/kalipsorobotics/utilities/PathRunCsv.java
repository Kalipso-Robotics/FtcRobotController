package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * One CSV per runner that each of its runs adds a row to: RobotLogs/PathRunResults_<runner>.csv.
 * Unlike KFileWriter it has no timestamp in its name and is appended to. FollowPathTuningRunner (master) and
 * PurePursuitOldVersionRunner (old-pure-pursuit-test) write the same columns, to compare the two files.
 * Keep this class the same on both branches, or the columns won't line up.
 */
public class PathRunCsv {
    private static final String HEADER = "runner,path,result,time_ms,final_x,final_y,final_theta_deg,"
            + "target_x,target_y,target_theta_deg";

    /** Positions in mm, angles in degrees. The target is where the path ends, since runs start from anywhere. */
    public static void append(OpModeUtilities opModeUtilities, String runner, String path, String result, double timeMs,
                              double finalX, double finalY, double finalThetaDeg,
                              double targetX, double targetY, double targetThetaDeg) {
        File dir = new File(opModeUtilities.getHardwareMap().appContext.getExternalFilesDir(null), "RobotLogs");
        append(new File(dir, "PathRunResults_" + runner + ".csv"), String.format(Locale.US, "%s,%s,%s,%.0f,%.1f,%.1f,%.2f,%.1f,%.1f,%.2f",
                runner, path, result, timeMs, finalX, finalY, finalThetaDeg, targetX, targetY, targetThetaDeg));
    }

    /** Opened and closed per row, so a finished run is saved even if the OpMode crashes later. */
    private static void append(File file, String row) {
        file.getParentFile().mkdirs();
        boolean isNew = file.length() == 0;
        try (FileWriter writer = new FileWriter(file, true)) {
            writer.write((isNew ? HEADER + "\n" : "") + row + "\n");
        } catch (IOException e) {
            KLog.e("PathRunCsv", "Failed to write " + file, e);
        }
    }
}
