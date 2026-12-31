package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * AdaptiveBranchingSoloAuto without the 30 s limit, for testing only. The limit is the Driver Station's: it stops everything
 * in its Autonomous list after 30 s, so this one is in the TeleOp list. In a match, run AdaptiveBranchingSoloAuto itself.
 */
@TeleOp(name = "AdaptiveBranchingSoloAuto NO TIMER", group = "Auto")
public class AdaptiveBranchingSoloAutoNoTimer extends AdaptiveBranchingSoloAuto {
    @Override
    boolean forcePark() {
        return false;
    }
}
