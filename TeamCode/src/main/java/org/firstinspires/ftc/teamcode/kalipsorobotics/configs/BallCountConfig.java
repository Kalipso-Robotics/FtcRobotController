package org.firstinspires.ftc.teamcode.kalipsorobotics.configs;

import com.acmerobotics.dashboard.config.Config;

/** The four digital beam breaks in the intake side walls (V2 robot), read by BeamBreakPairReader. */
@Config
public class BallCountConfig {

    /** false = never start the counter (BallCountAction then does nothing). */
    public static boolean ENABLED = true;

    /**
     * Names in the robot configuration, A end to B end (the counter depends on this order). All four on the same hub.
     * Expansion Hub digital ports: backInnerBeam 0-1, backOuterBeam 2-3, frontInnerBeam 4-5, frontOuterBeam 6-7.
     */
    public static final String[] DEVICE_NAMES = {"frontOuterBeam", "frontInnerBeam", "backInnerBeam", "backOuterBeam"};

    /** true = Control Hub, false = Expansion Hub. */
    public static final boolean ON_CONTROL_HUB = false;

    /** true when a blocked beam reads LOW. */
    public static final boolean BLOCKED_IS_LOW = true; // TODO-measure

    /** Keep at 3-5 ms: the simulated count drops from ~97% right to ~92% at 8 ms. Raise only if the main loop suffers. */
    public static int READ_PERIOD_MS = 4;

    /** TeleOp stops reading the beams this long after the last intake or open stopper, so the hub is free for driving and aiming.
     *  It reads again within READ_PERIOD_MS of the next one. A ball pushed in by hand during a pause is not counted. */
    public static double PAUSE_AFTER_MS = 2000;

    /**
     * THE TUNING KNOB (dashboard, live). If both beams look clear for less than this many ms, it was a hole or a flicker,
     * not a gap between balls. Useful range 0-20; 5-14 all score about the same in the sim.
     * Slower balls: raise it. Faster balls, or touching balls counted as one: lower it.
     * Polling slower than ~7 ms: set 0 (off).
     * Best way: LOG_BEAMS = true, then pythonScripts/tune_ball_count.py picks it from your own runs.
     */
    public static double CLEAR_FLICKER_MS = 8;

    /** Logs every beam change (tag KLog_BeamBreak_Raw) for tune_from_log.py. Off in matches. */
    public static boolean LOG_BEAMS = false;

    // ---- Shots. The beams can't see balls leave through the shooter, so a shot is judged by how long the stopper was
    // open with an intake turning inward. Any code that moves the Stopper is covered: ShootAllAction, manual.

    /** Fed at least this long = everything was fired: the count resets to 0. Must be above the partial-shot windows
     *  (PARTIAL_SHOOT_MS = 200) and below the full ones (600 and IntakeConfig.shootTimeMS = 1400). */
    public static double FULL_SHOT_MS = 500; // TODO-measure

    /** Shorter feeds take off one ball per this many ms. 100 = "2 of 4" in PARTIAL_SHOOT_MS = 200. An estimate. */
    public static double MS_PER_BALL_SHOT = 100; // TODO-measure

    /** A ball that came in this shortly before the stopper closed can't have reached the shooter, so it stays counted. */
    public static double JUST_ENTERED_MS = 150; // TODO-measure

    /** One beam changing this often while its partner never does = that partner is stuck or unplugged: count unreliable. */
    public static int STUCK_BEAM_CHANGES = 24;

    // ---- IntakeToBallCountAction
    /** Keep intaking this long after the target is reached, so the last balls gets past the beams. */
    public static double INTAKE_RUN_ON_MS = 150; // TODO-measure
    /** Keep reversing this long after the count reaches 0, so the last balls really leaves. */
    public static double EJECT_RUN_ON_MS = 250; // TODO-measure

    /** A new OpMode without an explicit start count takes over the last one's count if it is at most this old (auto -> TeleOp). */
    public static long CARRY_OVER_MS = 60_000;

    // ---- BeamBreakBlockCounter: clears up to this long are inside one ball, not a gap between two.
    // The BeamSysId OpMode fits these five and shows the lines to paste here.
    /** Longest clear seen inside a ball going in: 40 ms. Too high merges balls that follow each other closely. */
    public static double BLOCK_MERGE_IN_FRONT_MS = 60; // TODO-measure: touching balls
    public static double BLOCK_MERGE_IN_BACK_MS = 60; // TODO-measure: touching balls
    public static double BLOCK_MERGE_OUT_MS = 10; // TODO-measure: only a few balls seen going out
    /** Which beams count on each side: 1 = outer only, 2 = inner only, 3 = either one. */
    public static int BLOCK_BEAMS_FRONT = 3; // TODO-measure
    public static int BLOCK_BEAMS_BACK = 3; // TODO-measure

    /** Full: an outer beam blocked this much longer than clear while intaking. 150 to 450 did equally well (2026-12-25). */
    public static double PARKED_OUTER_MS = 250;
    /** At least 3 balls: an inner beam blocked this long. A passing ball: up to 58 ms. */
    public static double PARKED_INNER_MS = 300;
    /** Empty: both intakes reversing this long, and all beams clear for the last BLOCK_EMPTY_CLEAR_MS. */
    public static double BLOCK_EMPTY_REVERSE_MS = 800;
    public static double BLOCK_EMPTY_CLEAR_MS = 200;

    /** Longer than one ball ever blocks a side (up to 88 ms): two that touch, with CHANCE_LONG_IS_TWO. 90 to 105 did best. */
    public static double BLOCK_ONE_BALL_MS = 100; // TODO-measure: more touching balls
    public static double CHANCE_LONG_IS_TWO = 0.55;

    // ---- BeamBreakBlockCounter, how far to trust a beam. Half or double changes nothing on the logs so far.
    public static double CHANCE_FALSE_BALL = 0.03; // a block that is no new ball
    public static double CHANCE_TWO_BALLS = 0.03; // a block that is two balls
    public static double CHANCE_FALSE_OUT = 0.1;
    /** A ball comes in without any beam seeing it this often. Only counted once the motor speed confirms it. */
    public static double CHANCE_MISSED_BALL = 0.03;

    // ---- BeamBreakBlockCounter, motor speed at power 1, stopper closed. How many RPS slower than empty the {front, back} motor
    // turns with 0, 1, 2, 3 balls (4 turn like 3), one pair per way it was seen. Where two counts overlap, the beams decide.
    // Measured by score_ball_count.py on 2026-12-24 to 26. The 24th had no voltage in the log: estimated from the current.
    public static final double[][][] SPEED_DROPS = {
            {{0, 0}},
            {{2.0, 1.9}, {2.4, 3.8}}, // either side; the 24th
            {{12.2, 3.8}, {6.7, 4.4}, {99, 8.2}, {4.0, 1.5}, {2.3, 4.0}}, // front; front on the 24th; back or one on each side (99 = stalled); front and back on the 26th
            {{15.3, 4.9}, {11.3, 5.2}, {99, 12.5}, {12.8, 10.9}}, // front; front on the 24th; back; both sides
    };
    /** Empty speed at SPEED_VOLTAGE until it is learned: the empty run of BeamSysId, and slowly whenever the robot is surely empty. */
    public static double EMPTY_FRONT_RPS = 24.7;
    public static double EMPTY_BACK_RPS = 25.4;
    /** The battery voltage EMPTY_*_RPS are for. Its own number: the shooter's DEFAULT_VOLTAGE gets tuned. */
    public static final double SPEED_VOLTAGE = 12.5;
    /** Empty speed goes with (volts / SPEED_VOLTAGE) to this power. 1 = in proportion, 0 = no voltage compensation. */
    public static double SPEED_VOLTAGE_EXPONENT = 1; // TODO-measure: BeamSysId on a full and on a weak battery
    /** Start-up to skip after the intakes start. */
    public static double SPEED_IGNORE_MS = 500;
    /** How long after a ball the speed needs to reach its new level. */
    public static double SPEED_AFTER_BALL_MS = 250;
    /** How far a steady speed can be from the table. Higher = trust the speed less and the beams more. */
    public static double SPEED_SPREAD_RPS = 1.6;
    /** The most a speed can say against a count: e^-this. The beams can always outvote it with a few balls. 4 to 8 did equally well, 12 overruled right beams (2026-12-26). */
    public static double SPEED_MAX_TRUST = 7;
    /** Also log the motor currents, in the test programs, while no ball is passing: it slows the beam reads. */
    public static boolean LOG_CURRENT = true;
}
