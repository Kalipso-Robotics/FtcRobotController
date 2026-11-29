package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;

/**
 * The decision at a check spot (CheckHiveThenShootAction): shoot the near Cell, cross to the far one, or keep looking.
 * Pure Java, no hardware or clocks, so HiveCheckTest covers every case on the laptop.
 *
 * Why "no tags = near Cell down": from a check spot outside our end of the Hive, an UP Cell's tags face the camera
 * (about 10 deg off square), but a DOWN Cell's tags turn to face the Hive middle (almost edge-on, about 85 deg off),
 * so the camera cannot read them. A camera that sends frames but sees no tag is therefore looking at a down Cell.
 * A camera that sends NO frames tells us nothing, and then the last known state is used.
 *
 * Why tipping = "the opposite of the last Cell seen up": the Hive only moves on a tip, and a tip ends with the other
 * Cell up. The camera cannot tell the swing direction, only that the Hive is between its two end states.
 */
public final class HiveCheck {

    private HiveCheck() {
    }

    public enum Decision { WAIT, SHOOT_NEAR, CROSS }

    /** A camera with no tags in view for this long (and no tipping) means the near Cell is down. TODO-measure */
    public static double NO_TAGS_MS = 1000;
    /** Wait this long for a swinging Hive to finish before going by "the opposite of the last Cell seen up". TODO-measure */
    public static double TIP_SETTLE_MS = 1500;
    /** The camera counts as alive if it sent a new frame within this. */
    public static double CAMERA_ALIVE_MS = 500;
    /** Hard cap on one look, whatever the camera says (a stuck reading must never hold the auto). */
    public static double LOOK_MAX_MS = 3000;

    public static Cell other(Cell cell) {
        return cell == Cell.A ? Cell.B : Cell.A;
    }

    /**
     * @param nearCell         the Cell on our end of the Hive (the one we are looking at)
     * @param freshUpCell      the up Cell the camera reported since the look started (or since the last tipping), else null
     * @param tippingNow       the camera says the Hive is swinging right now
     * @param msSinceLookStart ms since the robot arrived, or since tipping was last seen (whichever is later)
     * @param msTipping        ms since this swing was first seen (only used while tippingNow)
     * @param cameraAlive      the camera sent a new frame recently
     * @param lastUpCell       the last Cell known up (camera or our own reasoning); while tipping, the one from before the swing
     * @param msLooking        ms since the robot arrived, never reset (for LOOK_MAX_MS)
     */
    public static Decision decide(Cell nearCell, Cell freshUpCell, boolean tippingNow, double msSinceLookStart,
                                  double msTipping, boolean cameraAlive, Cell lastUpCell, double msLooking) {
        if (msLooking >= LOOK_MAX_MS) {
            // Out of time: best guess. Mid-swing that is the opposite of the Cell from before the swing.
            return shootOrCross(tippingNow ? other(lastUpCell) : lastUpCell, nearCell);
        }
        if (tippingNow) {
            if (msTipping < TIP_SETTLE_MS) return Decision.WAIT;
            return shootOrCross(other(lastUpCell), nearCell); // still swinging: it is swinging away from the last up Cell
        }
        if (freshUpCell != null) return shootOrCross(freshUpCell, nearCell);
        if (msSinceLookStart < NO_TAGS_MS) return Decision.WAIT;
        if (cameraAlive) return Decision.CROSS;              // frames but no tags: our near Cell is down
        return shootOrCross(lastUpCell, nearCell);           // camera dead: no news, go by what we last knew
    }

    /** At the far check spot we shoot the far Cell whatever it says (no back and forth). Only a swing is waited out. */
    public static boolean farLookDone(boolean tippingNow, double msTipping, double msLooking) {
        return !tippingNow || msTipping >= TIP_SETTLE_MS || msLooking >= LOOK_MAX_MS;
    }

    private static Decision shootOrCross(Cell upCell, Cell nearCell) {
        return upCell == nearCell ? Decision.SHOOT_NEAR : Decision.CROSS;
    }
}
