package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;

import com.acmerobotics.dashboard.config.Config;


@Config
public class TurretConfig {
    //==========TURRET=========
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
    // [2026-12-23] The two ends of the turret's travel, read on each servo by itself, in ServoPosTuner's numbers (servos
    // FORWARD, 600-2400 us). Each MIN is the same place on the turret, and so is each MAX, so going the same fraction of
    // the way from MIN to MAX on both servos keeps them from fighting through the gear.
    // THESE ARE THE ONLY TURRET NUMBERS TO EDIT: everything below, and Turret, is worked out from them. ServoPosTuner
    // follows Dashboard edits right away; Turret only uses the numbers in this file.
    public static final boolean SERVO_1_TUNER_REVERSED = false;
    public static final boolean SERVO_2_TUNER_REVERSED = false;
    public static double SERVO_1_TUNER_MIN = 0.82;
    public static double SERVO_1_TUNER_MAX = 0.07;
    public static double SERVO_2_TUNER_MIN = 0.77;
    public static double SERVO_2_TUNER_MAX = 0.03;
    // Where 0 deg (straight ahead) is between the two ends: 0 = MIN, 1 = MAX. ServoPosTuner shows the number.
    // 0.5 = the middle, so the turret reaches ~178 each way and the cable never winds past straight back. The gears must be
    // meshed to match: servos held at 0.5, turret pointing straight ahead. Then fine-tune this number.
    public static double TUNER_ZERO = 0.5; // TODO: check on the robot after re-meshing
    // Turret degrees from MIN to MAX, ~357. 1800/2000: the 600-2400 us range covers only that part of SERVO_RANGE_DEG.
    public static final double TUNER_TRAVEL_DEG = Math.abs(SERVO_1_TUNER_MAX - SERVO_1_TUNER_MIN)
            * (1800.0 / 2000.0) * SERVO_RANGE_DEG * TURRET_DEG_PER_SERVO_DEG;

    // The same ends as Turret's servo positions (always forward, 500-2500 us).
    public static final double SERVO_MIN_POS = tunerToTurretPos(SERVO_1_TUNER_MIN, SERVO_1_TUNER_REVERSED);
    public static final double SERVO_MAX_POS = tunerToTurretPos(SERVO_1_TUNER_MAX, SERVO_1_TUNER_REVERSED);
    public static final double SERVO_2_MIN_POS = tunerToTurretPos(SERVO_2_TUNER_MIN, SERVO_2_TUNER_REVERSED);
    public static final double SERVO_2_MAX_POS = tunerToTurretPos(SERVO_2_TUNER_MAX, SERVO_2_TUNER_REVERSED);
    // Straight ahead on each servo.
    public static final double SERVO_ZERO_POS = SERVO_MIN_POS + TUNER_ZERO * (SERVO_MAX_POS - SERVO_MIN_POS);
    public static final double SERVO_2_ZERO_POS = SERVO_2_MIN_POS + TUNER_ZERO * (SERVO_2_MAX_POS - SERVO_2_MIN_POS);
    // turret 1 zero pos 0.29 , turret 2 zero pos 0.252
    public static final boolean USE_SERVO_2 = !Double.isNaN(SERVO_2_ZERO_POS); // SERVO_2_TUNER_MIN = NaN turns turret2 off

    // Positive turret angle = clockwise seen from above (to the robot's right, same as heading) = from MIN toward MAX.
    // -1 = a higher servo position turns the turret left. Check: 90 in ServoPosTuner must turn it right.
    public static final int SERVO_DIRECTION = SERVO_MAX_POS > SERVO_MIN_POS ? 1 : -1;
    public static final int SERVO_2_DIRECTION = SERVO_2_MAX_POS > SERVO_2_MIN_POS ? 1 : -1;

    // Reachable turret angles: the measured ends, and never more than 180 either way (the wiring). A target crossing
    // straight back swings the turret round the front to the other side.
    public static final double MIN_TURRET_DEG = Math.max(-180, -TUNER_ZERO * TUNER_TRAVEL_DEG);      // furthest left
    public static final double MAX_TURRET_DEG = Math.min(180, (1 - TUNER_ZERO) * TUNER_TRAVEL_DEG); // furthest right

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

    /** The TUNER_ZERO to type in if the turret points straight ahead while turret1 is at this Turret position. */
    public static double tunerZeroFor(double servo1Pos) {
        return (servo1Pos - SERVO_MIN_POS) / (SERVO_MAX_POS - SERVO_MIN_POS);
    }

    /** Turret pivot in the robot frame. Edit in AprilTagConfig (ROBOT GEOMETRY) (this is an alias). */
    public static final Point ROBOT_REL_TURRET_POINT = AprilTagConfig.ROBOT_REL_TURRET_POINT;

    // Driver turret offset added to every aim angle, degrees. TeleOp gamepad 2 dpad left/right changes it.
    public static double TURRET_OFFSET_DEG = 0;

}
