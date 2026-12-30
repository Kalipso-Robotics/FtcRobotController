package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.auto.blueAuto;

import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.auto.redAuto.RedAutoNearCube;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
public class BlueAutoNearCube extends RedAutoNearCube {
    @Override
    protected void initializeRobotConfig() {
        this.allianceColor = AllianceColor.BLUE;
        SharedData.setAllianceColor(this.allianceColor);
    }
}
