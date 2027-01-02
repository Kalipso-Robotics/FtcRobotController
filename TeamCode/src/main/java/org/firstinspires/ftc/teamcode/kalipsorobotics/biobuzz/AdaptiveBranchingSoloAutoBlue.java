package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

/**
 * The same auto for the BLUE alliance. Tune AdaptiveBranchingSoloAuto: every change there counts here too.
 * Same numbers, because blue's field frame is red's turned 180 degrees (FieldConfig). Only the Hive tags differ.
 */
@Autonomous(name = "AdaptiveBranchingSoloAuto BLUE", group = "Auto")
public class AdaptiveBranchingSoloAutoBlue extends AdaptiveBranchingSoloAuto {
    @Override
    protected void initializeRobotConfig() {
        super.initializeRobotConfig();
        this.allianceColor = AllianceColor.BLUE;
        SharedData.setAllianceColor(allianceColor);
    }
}
