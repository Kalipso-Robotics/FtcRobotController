package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;

import com.acmerobotics.dashboard.config.Config;


@Config
public class TurretConfig {
    //==========TURRET=========
    // GLOSSARY
    //   tuner            the ServoPositionTuner OpMode (class ServoPosTuner), where these positions are found by hand.
    //   tuner position   a servo position, 0 to 1, as typed and shown in that OpMode. There 0 to 1 = 600 to 2400 us.
    //   Turret position  the same thing in Turret (TeleOp, autos, collector). There 0 to 1 = 500 to 2500 us, so the same
    //                    physical spot has a different number: tuner 0.9105 = Turret 0.8695. Names ending in _POS use this.
    //   ZERO             the tuner position where the turret is at 0 deg: pointing straight ahead, at the odometry side.
    //                    It does not mean servo position 0. The code converts it to a Turret position (SERVO_ZERO_POS).
    //   TUNER_MIN / MAX  the lowest and highest tuner positions allowed. Only limits.
    //   turretDeg        the turret's angle from 0 deg, + = clockwise from above (right).
    // Two Axon MAX servos, no encoder. Each servo 60T -> one shared 24T, same shaft 50T -> 84T turret ring (2026-12-24; the one-servo turret was 60T/20T, 37T/92T).
    // Two external meshes, so the turret turns the same direction as the servo.
    public static final double SERVO_GEAR_T = 60;
    public static final double PINION_T = 24;
    public static final double TOP_GEAR_T = 50;
    public static final double RING_T = 84;
    public static final double TURRET_DEG_PER_SERVO_DEG = (SERVO_GEAR_T / PINION_T) * (TOP_GEAR_T / RING_T); // ~1.4881

    // Axon MAX servo mode: 500-2500 us maps onto its programmed range (355 default). Turret sets that PWM range.
    // If the Axon was reprogrammed to a different range, change this to match.
    public static final double SERVO_RANGE_DEG = 355;

    // Two Axon MAX servos, "turret1" and "turret2", turn the same gear, so they must always move together.
    // Everything here is in ServoPosTuner's numbers (servos FORWARD, 600-2400 us), read on each servo by itself.
    // THESE ARE THE ONLY TURRET NUMBERS TO EDIT: everything below, and Turret, is worked out from them. ServoPosTuner
    // follows Dashboard edits of the zeros right away; Turret only uses the numbers in this file.
    public static final boolean SERVO_1_TUNER_REVERSED = false;
    public static final boolean SERVO_2_TUNER_REVERSED = false;
    // ZERO: both servos with the turret pointing straight ahead (0 deg = the robot's heading = the odometry side). Lower
    // numbers turn it clockwise: 0.72 = 90 (right), 0.53 = 180 (back), 0.34 = 270 (left).
    // [2026-12-24] Checked on the robot: 0.53525 faces AWAY from the odometry side. To use 0.53525 as the zero (short turns
    // both ways, wrapping at the back), re-mesh the turret half a turn first.
    // Both must be the same place on the turret, or the servos fight. SERVO_2_ZERO = NaN turns turret2 off.
    public static double SERVO_1_ZERO = 0.9105;
    public static double SERVO_2_ZERO = 0.9105;
    // MIN / MAX: neither servo goes past these. Only limits: they do not move the zero or change the aiming math.
    public static final double TUNER_MIN = 0.16;
    public static final double TUNER_MAX = 0.9105;
    // Tuner position per turret degree. 1800/2000: the 600-2400 us range covers only that part of SERVO_RANGE_DEG.
    private static final double TUNER_POS_PER_DEG = 1 / ((1800.0 / 2000.0) * SERVO_RANGE_DEG * TURRET_DEG_PER_SERVO_DEG);

    // The same numbers as Turret's servo positions (always forward, 500-2500 us).
    public static final double SERVO_ZERO_POS = tunerToTurretPos(SERVO_1_ZERO, SERVO_1_TUNER_REVERSED);
    public static final double SERVO_2_ZERO_POS = tunerToTurretPos(SERVO_2_ZERO, SERVO_2_TUNER_REVERSED);
    public static final boolean USE_SERVO_2 = !Double.isNaN(SERVO_2_ZERO);

    // Positive turret angle = clockwise seen from above (to the robot's right, same as heading).
    // -1 = a higher servo position turns the turret left. Check: turretDeg 90 in ServoPosTuner must turn it right.
    public static final int SERVO_DIRECTION = SERVO_1_TUNER_REVERSED ? 1 : -1;
    public static final int SERVO_2_DIRECTION = SERVO_2_TUNER_REVERSED ? 1 : -1;
    private static final int TUNER_DIRECTION = -1; // the same, in ServoPosTuner's numbers

    // Reachable turret angles, worked out from TUNER_MIN / MAX. With the zero at TUNER_MAX that is 0 to ~357: left (-90) is
    // reached as 270, and a target crossing straight ahead swings the turret all the way round.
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

    /** A ServoPosTuner number (600-2400 us) as the Turret position (forward, 500-2500 us) with the same pulse. */
    private static double tunerToTurretPos(double tunerPos, boolean reversed) {
        double forwardPos = reversed ? 1 - tunerPos : tunerPos;
        return (600 + forwardPos * 1800 - 500) / 2000;
    }

    /** The other way round: a Turret position as the ServoPosTuner number with the same pulse. */
    public static double turretToTunerPos(double turretPos, boolean reversed) {
        double forwardPos = (500 + turretPos * 2000 - 600) / 1800;
        return reversed ? 1 - forwardPos : forwardPos;
    }

    /** The two zeros to type in if the turret really points straight ahead when the code says it is at turretDeg. */
    public static String zerosAt(double turretDeg) {
        return String.format("SERVO_1_ZERO = %.4f, SERVO_2_ZERO = %.4f", servo1TunerPos(turretDeg), servo2TunerPos(turretDeg));
    }

    /** Turret pivot in the robot frame. Edit in AprilTagConfig (ROBOT GEOMETRY) (this is an alias). */
    public static final Point ROBOT_REL_TURRET_POINT = AprilTagConfig.ROBOT_REL_TURRET_POINT;

    /** TeleOp: the turret counts as aligned within this, degrees. Raise = fires sooner, lower = aims tighter. */
    public static double TELEOP_TOLERANCE_DEG = 2;

    // Driver turret offset added to every aim angle, degrees. TeleOp gamepad 2 dpad left/right changes it.
    public static double TURRET_OFFSET_DEG = 0;

}
