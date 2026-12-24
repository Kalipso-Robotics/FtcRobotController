package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;

import com.acmerobotics.dashboard.config.Config;


@Config
public class TurretConfig {
    //==========TURRET=========
    // One Axon MAX servo, no encoder. Servo 60T -> 20T pinion, same shaft 37T -> 92T turret ring (servo/pinion were 50T/15T until 2026-11-23).
    // Two external meshes, so the turret turns the same direction as the servo.
    public static final double SERVO_GEAR_T = 60;
    public static final double PINION_T = 20;
    public static final double TOP_GEAR_T = 37;
    public static final double RING_T = 92;
    public static final double TURRET_DEG_PER_SERVO_DEG = (SERVO_GEAR_T / PINION_T) * (TOP_GEAR_T / RING_T); // ~1.2065

    // Axon MAX servo mode: 500-2500 us maps onto its programmed range (355 default). Turret sets that PWM range.
    // If the Axon was reprogrammed to a different range, change this to match.
    public static final double SERVO_RANGE_DEG = 355;
    // [2026-11-22] 0.2589 pointed the shooter out the BACK: collector commanded 45 right from the corner, turret went
    // ~225 right. Front = 0.2589 + 180 deg of turret (0.3782 of servo, toward higher pos with dir -1). Fine-tune with
    // TurretServoTest (hold bumper + dpad).
    // [2026-11-23] Everything above was measured on the old 50T/15T gears; re-measure after the 60T/20T swap.
    // [2026-12-21] set to 0.2793 (was 0.4544): the servo position the user read for straight ahead.
    public static final double SERVO_ZERO_POS = 0.9330;
    public static final double SERVO_2_ZERO_POS = 0.9330; // TODO-measure

    // Positive turret angle = clockwise seen from above (to the robot's right, same as heading). Check with the
    // Test_Shooter "turret" log: a positive turretDeg must swing the turret right; if it swings left, flip this.
    // [2026-11-22] -1: straight ahead needed a HIGHER servo pos than 0.5 to undo "a little right", so higher pos =
    // turret left (servo mounted facing down). Verify: TurretServoTest dpad right (+5 deg) must turn it right.
    public static final int SERVO_DIRECTION = -1;

    // [2026-12-22] A second Axon MAX, "turret2", turns the same gear as "turret1" (everything above is turret1).
    // The two can never turn separately: Turret always moves both by the same amount.
    // turret2's position for straight ahead, from ServoZeroPositionTuner. NaN = not measured yet: turret2 stays off,
    // because a wrong number here makes the two servos fight each other through the gear.
    public static final boolean USE_SERVO_2 = !Double.isNaN(SERVO_2_ZERO_POS);
    // Same as turret1 when both servos are mounted the same way up; -SERVO_DIRECTION if turret2 is upside down.
    public static final int SERVO_2_DIRECTION = SERVO_DIRECTION; // TODO-measure: check in ServoZeroPositionTuner

    // Reachable turret travel: the turret angle at each end of the servo, capped at +-180 (no wrap logic, targets past
    // a limit are clamped). Only symmetric when SERVO_ZERO_POS = 0.5; 0.6371 with dir -1 gives -155.4..+180.
    private static final double SERVO_END_0_DEG = (0 - SERVO_ZERO_POS) * SERVO_RANGE_DEG * TURRET_DEG_PER_SERVO_DEG / SERVO_DIRECTION;
    private static final double SERVO_END_1_DEG = (1 - SERVO_ZERO_POS) * SERVO_RANGE_DEG * TURRET_DEG_PER_SERVO_DEG / SERVO_DIRECTION;
    // The same two ends for turret2. The turret stops at whichever servo runs out of travel first.
    private static final double SERVO_2_END_0_DEG = (0 - SERVO_2_ZERO_POS) * SERVO_RANGE_DEG * TURRET_DEG_PER_SERVO_DEG / SERVO_2_DIRECTION;
    private static final double SERVO_2_END_1_DEG = (1 - SERVO_2_ZERO_POS) * SERVO_RANGE_DEG * TURRET_DEG_PER_SERVO_DEG / SERVO_2_DIRECTION;
    private static final double SERVO_2_MIN_DEG = USE_SERVO_2 ? Math.min(SERVO_2_END_0_DEG, SERVO_2_END_1_DEG) : -180;
    private static final double SERVO_2_MAX_DEG = USE_SERVO_2 ? Math.max(SERVO_2_END_0_DEG, SERVO_2_END_1_DEG) : 180;
    public static final double MIN_TURRET_DEG = Math.max(Math.max(-180, SERVO_2_MIN_DEG), Math.min(SERVO_END_0_DEG, SERVO_END_1_DEG)); // furthest left
    public static final double MAX_TURRET_DEG = Math.min(Math.min(180, SERVO_2_MAX_DEG), Math.max(SERVO_END_0_DEG, SERVO_END_1_DEG));  // furthest right

    /** Turret pivot in the robot frame. Edit in AprilTagConfig (ROBOT GEOMETRY) (this is an alias). */
    public static final Point ROBOT_REL_TURRET_POINT = AprilTagConfig.ROBOT_REL_TURRET_POINT;

    // Driver turret offset added to every aim angle, degrees. TeleOp gamepad 2 dpad left/right changes it.
    public static double TURRET_OFFSET_DEG = 0;

}
