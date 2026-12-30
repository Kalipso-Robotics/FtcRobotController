package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * Shoot-on-the-move, as on the whiteboard: iterate tof = f(|G - (L + v*tof)|) from the shooter LUT,
 * then aim at the virtual goal G' = G - v * K * tof. Velocity only; K (~1) absorbs release latency.
 * Runs on its own thread (OpModeUtilities.runSOTMExecutorService) and publishes a Solution
 * to SharedData for the turret and shooter to read.
 */
public class SOTM {

    public static class Solution {
        public final int goalIndex;
        public final double aimHeadingRad;      // field heading from launcher to virtual goal
        public final double releaseHeadingRad;  // robot heading at the odometry sample
        public final double shotDistanceMM;     // launcher to the flywheel's virtual goal (K_FLYWHEEL), for the RPS and hood lookup
        public final double flightTimeMS;       // lead time actually used: K * LUT time of flight
        public final long sampleNanos;

        public Solution(int goalIndex, double aimHeadingRad, double releaseHeadingRad,
                        double shotDistanceMM, double flightTimeMS, long sampleNanos) {
            this.goalIndex = goalIndex;
            this.aimHeadingRad = aimHeadingRad;
            this.releaseHeadingRad = releaseHeadingRad;
            this.shotDistanceMM = shotDistanceMM;
            this.flightTimeMS = flightTimeMS;
            this.sampleNanos = sampleNanos;
        }

        /** Since the odometry sample it is based on. */
        public double ageMs() {
            return (System.nanoTime() - sampleNanos) / 1e6;
        }

        public boolean isUsable() {
            return ageMs() <= SOTMConfig.MAX_SOLUTION_AGE_MS;
        }

        /** Turret angle relative to the robot at release (before the driver turret offset). */
        public double turretAngleRad() {
            return MathFunctions.angleWrapRad(aimHeadingRad - releaseHeadingRad);
        }
    }

    public static boolean isActive() {
        return usableSolution() != null;
    }

    /** The one check for on or off: SOTMConfig.ENABLED, and a lead to aim with (K not 0). */
    public static boolean isEnabled() {
        return SOTMConfig.ENABLED && SOTMConfig.K != 0;
    }

    /** The published solution if SOTM is on and it is fresh, else null. */
    public static Solution usableSolution() {
        if (!isEnabled()) return null;
        Solution s = SharedData.getSOTMSolution();
        return s != null && s.isUsable() ? s : null;
    }

    /** Time-of-flight table. Read-only after construction, so safe on the SOTM thread; tests swap it. */
    static ShooterInterpolationDataLookup lut = new ShooterInterpolationDataLookup();

    private final OpModeUtilities opModeUtilities;
    private static final long LOG_EVERY_MS = 100;
    private long lastLogNanos = 0;
    private String lastConfig = "";

    public SOTM(OpModeUtilities opModeUtilities) {
        this.opModeUtilities = opModeUtilities;
        lut = new ShooterInterpolationDataLookup(); // re-read shooterData each OpMode init, like Shooter does
    }

    public OpModeUtilities getOpModeUtilities() {
        return opModeUtilities;
    }

    /** One tick: latest pose + velocity, solve for the active goal, publish. Does nothing while SOTM is off. */
    public void update() {
        if (!isEnabled()) {
            if (!lastConfig.equals("off")) {
                lastConfig = "off";
                KLog.d("SOTM_Config", () -> "event=config on=false " + configText());
            }
            return;
        }
        PositionHistory.Motion motion = SharedData.getShotMotion();
        boolean logNow = (System.nanoTime() - lastLogNanos) / 1e6 >= LOG_EVERY_MS; // every tick would push older logs out
        if (logNow) {
            lastLogNanos = System.nanoTime();
            logChanges(motion != null);
        }
        if (motion == null) return;
        int goalIndex = SharedData.getSOTMActiveGoal();
        Point goal = goal(goalIndex);
        Solution s = solve(goal.getX(), goal.getY(), goalIndex, motion);
        SharedData.setSOTMSolution(s);
        if (!logNow) return;
        PositionHistory.Motion fitted = SharedData.getFittedShotMotion(); // should agree with vx / vy at a steady speed
        KLog.d("SOTM", () -> String.format(
                "event=solve goal=%d aimDeg=%.1f headingDeg=%.1f shotDist=%.0f leadMs=%.0f vx=%.2f vy=%.2f fitVx=%.2f fitVy=%.2f ageMs=%.0f",
                s.goalIndex, Math.toDegrees(s.aimHeadingRad), Math.toDegrees(s.releaseHeadingRad),
                s.shotDistanceMM, s.flightTimeMS, motion.vx, motion.vy,
                fitted == null ? Double.NaN : fitted.vx, fitted == null ? Double.NaN : fitted.vy, s.ageMs()));
    }

    /** At the start, on every Dashboard edit (update() logs off), and when the robot speed comes or goes. */
    private void logChanges(boolean hasMotion) {
        String config = "on=true hasMotion=" + hasMotion + " " + configText();
        if (config.equals(lastConfig)) return;
        lastConfig = config;
        KLog.d("SOTM_Config", () -> "event=config " + config);
    }

    /** For the driver station: is the turret leading, and if not, why. */
    public static String statusText() {
        if (!isEnabled()) return SOTMConfig.ENABLED ? "OFF (K = 0)" : "OFF (SOTMConfig.ENABLED)";
        Solution s = SharedData.getSOTMSolution();
        if (s == null) return "NOT LEADING: no solution yet";
        return String.format("%s K=%.2f flywheel=%.2f, data %.0f ms old", s.isUsable() ? "ON" : "NOT LEADING: too old,",
                SOTMConfig.K, SOTMConfig.K_FLYWHEEL, s.ageMs());
    }

    /** Every setting that changes a moving shot, for the logs. */
    private static String configText() {
        return String.format("K=%.3f kFlywheel=%.3f fitWindowMs=%.0f iterations=%d maxAgeMs=%.0f"
                        + " turretTolDeg=%.2f turretOffsetDeg=%.1f",
                SOTMConfig.K, SOTMConfig.K_FLYWHEEL, SOTMConfig.MOTION_FIT_WINDOW_MS, SOTMConfig.MAX_ITERATIONS,
                SOTMConfig.MAX_SOLUTION_AGE_MS, TurretConfig.TELEOP_TOLERANCE_DEG, TurretConfig.TURRET_OFFSET_DEG);
    }

    /** Field position of the goal, in our alliance's own frame (same numbers for both alliances). */
    static Point goal(int index) {
        return SOTMConfig.GOALS[index < SOTMConfig.GOALS.length ? index : 0];
    }

    private static double flightTimeMS(double distanceMM) {
        return lut.timeOfFlightMS(distanceMM);
    }

    /** Pure. Goal in field mm; motion in mm, rad, ms. Launches from the turret pivot. */
    public static Solution solve(double gx, double gy, int goalIndex, PositionHistory.Motion m) {
        Point launcher = TurretConfig.ROBOT_REL_TURRET_POINT;
        return solve(gx, gy, goalIndex, m, launcher.getX(), launcher.getY());
    }

    /** The whiteboard: iterate tof, then aim at G' = G - v * K * tof. Explicit launcher offset (robot frame, mm) for tests. */
    static Solution solve(double gx, double gy, int goalIndex, PositionHistory.Motion m,
                          double launcherOffsetXMM, double launcherOffsetYMM) {
        // Launcher (turret pivot) in field frame
        double c = Math.cos(m.theta), s = Math.sin(m.theta);
        double lx = m.x + c * launcherOffsetXMM - s * launcherOffsetYMM;
        double ly = m.y + s * launcherOffsetXMM + c * launcherOffsetYMM;

        // Iterative time of flight: effPos = pos + v*tof, dist = |goal - effPos|, tof = f(dist)
        double tof = 0;
        for (int i = 0; i < SOTMConfig.MAX_ITERATIONS; i++) {
            double dx = gx - (lx + m.vx * tof), dy = gy - (ly + m.vy * tof);
            tof = flightTimeMS(Math.sqrt(dx * dx + dy * dy));
        }

        // Virtual goal G' = G - v * t', t' = K * tof
        double lead = SOTMConfig.K * tof;
        double vgx = gx - m.vx * lead, vgy = gy - m.vy * lead;
        // The flywheel and hood get their own lead
        double flywheelLead = SOTMConfig.K_FLYWHEEL * tof;
        double d = Math.hypot(gx - m.vx * flywheelLead - lx, gy - m.vy * flywheelLead - ly);
        return new Solution(goalIndex, Math.atan2(vgy - ly, vgx - lx), m.theta, d, lead, m.sampleNanos);
    }
}
