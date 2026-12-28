package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.OdometrySensorCombinations;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;

public class OdometryLogger extends KFileWriter {

    private final List<String> bufferedLines = new ArrayList<>();
    private final boolean LOGGING_ENABLED = true;

    /**
     * Creates a new OdometryLogger <p>
     * Logs only WHEEL and WHEEL_IMU odometry calculations <p>
     * Data is buffered in memory and written to file when close() is called <p>
     * Use setLoggingEnabled(false) to disable logging for competition-ready code <p>
     */
    public OdometryLogger(String name, OpModeUtilities opModeUtilities) {
        super(name, opModeUtilities);
        writeHeader();
    }

    private void writeHeader() {
        String stringBuilder = "Time," +
                "Encoder_Back_Ticks," +
                "Encoder_Left_Ticks," +
                "Encoder_Right_Ticks," +
                "Encoder_Back_DistanceMM," +
                "Encoder_Left_DistanceMM," +
                "Encoder_Right_DistanceMM," +
                "RawIMUReadingRad," +
                "Wheel_X," +
                "Wheel_Y," +
                "Wheel_Theta," +
                "Wheel_DeltaTheta," +
                "Wheel_IMU_X," +
                "Wheel_IMU_Y," +
                "Wheel_IMU_Theta," +
                "Wheel_IMU_DeltaTheta," +
                "IMUUnhealthyCounter";

        super.writeLine(stringBuilder);
        try {
            super.flush();
        } catch (Exception e) {
            KLog.e("OdometryLogger", "Failed to flush header", e);
        }
    }

    /**
     * Logs the current odometry data to the buffer
     * @param snapshotMap HashMap containing WHEEL and WHEEL_IMU position histories
     */
    public void log(HashMap<OdometrySensorCombinations, OdometrySnapshot> snapshotMap) {
        if (!LOGGING_ENABLED) {
            return;
        }

        OdometrySnapshot wheelSnapshot = snapshotMap.get(OdometrySensorCombinations.WHEEL);
        OdometrySnapshot wheelIMUSnapshot = snapshotMap.get(OdometrySensorCombinations.WHEEL_IMU);

        if (wheelSnapshot == null || wheelIMUSnapshot == null) {
            KLog.d("OdometryLogger", "Null position history detected, skipping log entry");
            return;
        }

        StringBuilder stringBuilder = new StringBuilder();

        // Time
        stringBuilder.append(System.currentTimeMillis());
        stringBuilder.append(",");

        // Encoder ticks (using wheel history as both should have same encoder values)
        stringBuilder.append(wheelSnapshot.getBackTicks());
        stringBuilder.append(",");
        stringBuilder.append(wheelSnapshot.getLeftTicks());
        stringBuilder.append(",");
        stringBuilder.append(wheelSnapshot.getRightTicks());
        stringBuilder.append(",");

        // Encoder distances in MM
        stringBuilder.append(wheelSnapshot.getBackDistanceMM());
        stringBuilder.append(",");
        stringBuilder.append(wheelSnapshot.getLeftDistanceMM());
        stringBuilder.append(",");
        stringBuilder.append(wheelSnapshot.getRightDistanceMM());
        stringBuilder.append(",");

        // Raw IMU reading in radians
        stringBuilder.append(wheelIMUSnapshot.getRawIMU());
        stringBuilder.append(",");

        // Wheel position data
        stringBuilder.append(wheelSnapshot.getCurrentPosition().getX());
        stringBuilder.append(",");
        stringBuilder.append(wheelSnapshot.getCurrentPosition().getY());
        stringBuilder.append(",");
        stringBuilder.append(wheelSnapshot.getCurrentPosition().getTheta());
        stringBuilder.append(",");
        stringBuilder.append(wheelSnapshot.getRelativeDelta().getTheta());
        stringBuilder.append(",");

        // Wheel IMU position data
        stringBuilder.append(wheelIMUSnapshot.getCurrentPosition().getX());
        stringBuilder.append(",");
        stringBuilder.append(wheelIMUSnapshot.getCurrentPosition().getY());
        stringBuilder.append(",");
        stringBuilder.append(wheelIMUSnapshot.getCurrentPosition().getTheta());
        stringBuilder.append(",");
        stringBuilder.append(wheelIMUSnapshot.getRelativeDelta().getTheta());
        stringBuilder.append(",");

        // IMU health status
        stringBuilder.append(SharedData.getUnhealthyCounter());

        bufferedLines.add(stringBuilder.toString());
        KLog.d("OdometryLogger_Line", () -> stringBuilder.toString());
        KLog.d("OdometryLogger", () -> "Buffered line " + bufferedLines.size());
    }

    /**
     * Gets whether logging is enabled
     * @return true if logging is enabled
     */
    public boolean isLOGGING_ENABLED() {
        return LOGGING_ENABLED;
    }

    /**
     * Writes all buffered lines to the file and closes the writer
     * Call this before odometry shutdown
     */
    @Override
    public void close() {
        KLog.d("OdometryLogger", () -> "Writing " + bufferedLines.size() + " buffered lines to file");
        for (String line : bufferedLines) {
            super.writeLine(line);
        }
        bufferedLines.clear();
        super.close();
    }
}
