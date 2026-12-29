package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;

import com.acmerobotics.dashboard.config.Config;


@Config
public class TurretConfig {
    //==========TURRET=========
    // GLOSSARY
    //   tuner            the ServoPositionTuner OpMode (class ServoPosTuner), where these positions are found by hand.
    //   tuner position   a servo position, 0 to 1, as typed and shown in that OpMode.
    //   Turret position  the same number in Turret (TeleOp, autos, collector). Since 2026-12-26 every turret OpMode uses
    //                    500 to 2500 us, so both are the same. Numbers noted before that were 600 to 2400: new = 0.05 + 0.9 * old.
    //   ZERO             the tuner position where the turret is at 0 deg: pointing straight ahead, at the odometry side.
    //                    It does not mean servo position 0.
    //   TUNER_MIN / MAX  the lowest and highest tuner positions allowed. Only limits.
    //   turretDeg        the turret's angle from 0 deg, + = clockwise from above (right).
    // Two Axon MAX servos, no encoder. Each servo 60T -> one shared 24T, same shaft 50T -> 84T turret ring (2026-12-24; the one-servo turret was 60T/20T, 37T/92T).
    // Two external meshes, so the turret turns the same direction as the servo.
    public static final double SERVO_GEAR_T = 60;
    public static final double PINION_T = 24;
    public static final double TOP_GEAR_T = 50;
    public static final double RING_T = 84;
    public static final double TURRET_DEG_PER_SERVO_DEG = (SERVO_GEAR_T / PINION_T) * (TOP_GEAR_T / RING_T); // ~1.4881

    // Axon MAX servo mode: 500-2500 us maps onto its programmed range (355 default). Turret.setPwmRange sets that PWM range.
    // If the Axon was reprogrammed to a different range, change this to match.
    public static final double SERVO_RANGE_DEG = 355;

    // Two Axon MAX servos, "turret1" and "turret2", turn the same gear, so they must always move together.
    // Everything here is in ServoPosTuner's numbers (servos FORWARD, 500-2500 us), read on each servo by itself.
    // THESE ARE THE ONLY TURRET NUMBERS TO EDIT: everything below, and Turret, is worked out from them. ServoPosTuner
    // follows Dashboard edits of the zeros right away; Turret only uses the numbers in this file.
    public static final boolean SERVO_1_TUNER_REVERSED = false;
    public static final boolean SERVO_2_TUNER_REVERSED = false;
    // MIN / MAX: the two ends, the same for both servos. Neither servo goes past them. Found by hand on turret1
    // 2026-12-26.
    public static final double TUNER_MIN = 0.26;
    public static final double TUNER_MAX = 0.93;
    // ZERO: both servos with the turret pointing straight ahead (0 deg = the robot's heading = the odometry side): halfway
    // between MIN and MAX. Lower numbers turn it clockwise: 0.42 = 90 (right), 0.77 = -90 (left), both ends = near the back.
    // Both must be the same place on the turret, or the servos fight. SERVO_2_ZERO = NaN turns turret2 off.
    public static double SERVO_1_ZERO = 0.58;
    public static double SERVO_2_ZERO = 0.57;
    // Tuner position per turret degree.
    private static final double TUNER_POS_PER_DEG = 1 / (SERVO_RANGE_DEG * TURRET_DEG_PER_SERVO_DEG);

    // The same numbers as Turret's servo positions (always forward).
    public static final double SERVO_ZERO_POS = tunerToTurretPos(SERVO_1_ZERO, SERVO_1_TUNER_REVERSED);
    public static final double SERVO_2_ZERO_POS = tunerToTurretPos(SERVO_2_ZERO, SERVO_2_TUNER_REVERSED);
    public static final boolean USE_SERVO_2 = !Double.isNaN(SERVO_2_ZERO);

    // Positive turret angle = clockwise seen from above (to the robot's right, same as heading).
    // -1 = a higher servo position turns the turret left. Check: turretDeg 90 in ServoPosTuner must turn it right.
    public static final int SERVO_DIRECTION = SERVO_1_TUNER_REVERSED ? 1 : -1;
    public static final int SERVO_2_DIRECTION = SERVO_2_TUNER_REVERSED ? 1 : -1;
    private static final int TUNER_DIRECTION = -1; // the same, in ServoPosTuner's numbers

    // Reachable turret angles, worked out from TUNER_MIN / MAX: about -177 to 177. A target crossing straight behind
    // the robot swings the turret all the way round.
    public static final double MIN_TURRET_DEG = USE_SERVO_2
            ? Math.max(servo1Deg(TUNER_MAX), servo2Deg(TUNER_MAX)) : servo1Deg(TUNER_MAX); // furthest left
    public static final double MAX_TURRET_DEG = USE_SERVO_2
            ? Math.min(servo1Deg(TUNER_MIN), servo2Deg(TUNER_MIN)) : servo1Deg(TUNER_MIN); // furthest right

    /** Turret angle when turret1 is at this ServoPosTuner number. */
    public static double servo1Deg(double tunerPos) {
        return (tunerPos - SERVO_1_ZERO) * TUNER_DIRECTION / TUNER_POS_PER_DEG;
    }

    /** Turret angle when turret2 is at this ServoPosTuner number. Different from servo1Deg = the servos are fighting. */
    public static double servo2Deg(double tunerPos) {
        return (tunerPos - SERVO_2_ZERO) * TUNER_DIRECTION / TUNER_POS_PER_DEG;
    }

    /** turret1's ServoPosTuner number for a turret angle. */
    public static double servo1TunerPos(double turretDeg) {
        return SERVO_1_ZERO + turretDeg * TUNER_POS_PER_DEG * TUNER_DIRECTION;
    }

    /** turret2's ServoPosTuner number for a turret angle. */
    public static double servo2TunerPos(double turretDeg) {
        return SERVO_2_ZERO + turretDeg * TUNER_POS_PER_DEG * TUNER_DIRECTION;
    }

    /** A ServoPosTuner number as the Turret position (always forward). */
    private static double tunerToTurretPos(double tunerPos, boolean reversed) {
        return reversed ? 1 - tunerPos : tunerPos;
    }

    /** The other way round: a Turret position as the ServoPosTuner number. */
    public static double turretToTunerPos(double turretPos, boolean reversed) {
        return reversed ? 1 - turretPos : turretPos;
    }

    /** The two zeros to type in if the turret really points straight ahead when the code says it is at turretDeg. */
    public static String zerosAt(double turretDeg) {
        return String.format("SERVO_1_ZERO = %.4f, SERVO_2_ZERO = %.4f", servo1TunerPos(turretDeg), servo2TunerPos(turretDeg));
    }

    /** Turret pivot in the robot frame. Edit in AprilTagConfig (ROBOT GEOMETRY) (this is an alias). */
    public static final Point ROBOT_REL_TURRET_POINT = AprilTagConfig.ROBOT_REL_TURRET_POINT;

    /** TeleOp: the turret counts as aligned within this, degrees. Raise = fires sooner, lower = aims tighter. */
    public static double TELEOP_TOLERANCE_DEG = 2;
    /** TeleOp shots fire after waiting this long for the turret, aligned or not. Autos wait 3 s (TurretReady). */
    public static double TELEOP_READY_TIMEOUT_MS = 1000;

    // Driver turret offset added to every aim angle, degrees. TeleOp gamepad 2 dpad left/right changes it.
    public static double TURRET_OFFSET_DEG = 0;

}
