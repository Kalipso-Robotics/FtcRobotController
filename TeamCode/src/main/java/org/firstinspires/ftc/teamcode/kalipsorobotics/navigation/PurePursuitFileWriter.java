package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.OdometrySensorCombinations;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometrySnapshot;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.util.HashMap;

public class PurePursuitFileWriter extends KFileWriter {

    /**
     * Creates a new OdometryFileWriter <p>
     * name is at beginning of file <p>
     * .csv is always appended to name <p>
     * Write using writeOdometryPositionHistory() <p>
     * get OdometryPositionMap from SharedData <p>
     * Close using close() <p>
     */
    public PurePursuitFileWriter(String name, OpModeUtilities opModeUtilities) {
        super(name, opModeUtilities);
        writeOdometryHeader();
    }


    private void writeOdometryHeader() {

        OdometrySensorCombinations key = OdometrySensorCombinations.WHEEL_IMU;

        String stringBuilder = "Time" +
                "," +
                key +
                "," +
                key + "_X," +
                key + "_Y," +
                key + "_Theta," +
                key + "_DeltaTheta," +
                "Motor_fLeft," +
                "Motor_fRight," +
                "Motor_bLeft," +
                "Motor_bRight";

        super.writeLine(stringBuilder);
    }

    public void writePurePursuitData(HashMap<OdometrySensorCombinations, OdometrySnapshot> snapshotMap, DriveTrain driveTrain) {

        String stringBuilder = System.currentTimeMillis() +
                "," +
                OdometrySensorCombinations.WHEEL_IMU +
                "," +
                snapshotMap.get(OdometrySensorCombinations.WHEEL_IMU).toStringCSV() +
                "," +
                driveTrain.getfLeftPower() +
                "," +
                driveTrain.getfRightPower() +
                "," +
                driveTrain.getbLeftPower() +
                "," +
                driveTrain.getbRightPower();
        KLog.d("purepursaction_power", () -> "power " + driveTrain.getfLeftPower() + " " + driveTrain.getfRightPower() + " " + driveTrain.getbLeftPower() + " " + driveTrain.getbRightPower());
        super.writeLine(stringBuilder);
    }

    public void close() {
        super.close();
    }

}
