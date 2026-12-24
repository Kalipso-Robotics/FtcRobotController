package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import com.acmerobotics.dashboard.config.Config;

/** The four digital beam breaks in the intake side walls (V2 robot), read by BeamBreakPairReader. */
@Config
public class BallCountConfig {

    /** false = never start the counter (BallCountAction then does nothing). */
    public static boolean ENABLED = true;

    /** A end to B end. All four must be on the same hub. */
    public static final String[] DEVICE_NAMES = { // TODO-measure: names in the robot configuration
            "beamBreakFrontOuter", "beamBreakFrontInner", "beamBreakBackInner", "beamBreakBackOuter"};

    /** true = Control Hub, false = Expansion Hub. */
    public static final boolean ON_CONTROL_HUB = true; // TODO-measure

    /** true when a blocked beam reads LOW. */
    public static final boolean BLOCKED_IS_LOW = true; // TODO-measure

    /** Keep at 3-5 ms: the simulated count drops from ~97% right to ~92% at 8 ms. Raise only if the main loop suffers. */
    public static int READ_PERIOD_MS = 4;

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
    // open with an intake turning inward. Any code that moves the Stopper is covered: ShootAllAction, passes, manual.

    /** Fed at least this long = everything was fired: the count resets to 0. Must be above the partial-shot windows
     *  (PARTIAL_SHOOT_MS = 200) and below the full ones (600 and IntakeConfig.shootTimeMS = 1200). */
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
}
