package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.TeleOpRed;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;

/**
 * Tunes SOTMConfig.K. The normal Red TeleOp (same buttons) with shoot-on-the-move switched on, passing off and a short
 * screen, also sent to FtcDashboard. How to use it: docs/shoot-on-the-move.md.
 *
 *  GP1 dpad left / right   K down / up
 *  GP1 Back                SOTM off / on, to compare
 *
 * SOTM goes back to how it was when this ends. K stays until the app restarts: copy the final value into SOTMConfig.
 */
@TeleOp(name = "Shoot On The Move Test", group = "Tune")
public class ShootOnTheMoveTest extends TeleOpRed {
    private static final double K_STEP = 0.05;

    private ShootAllAction firedShot = null; // the last shot whose stopper opened
    private String lastFireText = "none";

    @Override
    public void runOpMode() throws InterruptedException {
        boolean aimBefore = SOTMConfig.aimTurret, rpsBefore = SOTMConfig.adjustShooterRPS;
        setSotm(true);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("K: GP1 dpad left / right.  SOTM off / on: GP1 Back");
        telemetry.addData("LUT", tableProblem(ShooterInterpolationConfig.shooterData));
        telemetry.update();
        try {
            super.runOpMode();
        } finally {
            SOTMConfig.aimTurret = aimBefore;
            SOTMConfig.adjustShooterRPS = rpsBefore;
            FtcDashboard.getInstance().updateConfig();
        }
    }

    /** Both switches together; updateConfig makes the Dashboard boxes show it. */
    private static void setSotm(boolean on) {
        SOTMConfig.aimTurret = on;
        SOTMConfig.adjustShooterRPS = on;
        FtcDashboard.getInstance().updateConfig();
    }

    @Override
    protected double fullStickPower() {
        return SOTMConfig.TEST_DRIVE_POWER;
    }

    @Override
    protected boolean passingEnabled() {
        return false;
    }

    @Override
    protected void onLoop() {
        boolean lower = kGamePad1.isDpadLeftFirstPressed(), raise = kGamePad1.isDpadRightFirstPressed();
        if (lower) SOTMConfig.K = Math.max(0, SOTMConfig.K - K_STEP);
        if (raise) SOTMConfig.K += K_STEP;
        if (lower || raise) FtcDashboard.getInstance().updateConfig();
        if (kGamePad1.isBackButtonFirstPressed()) {
            setSotm(!SOTMConfig.aimTurret);
            KLog.d("SOTM_Config", () -> "event=switch sotm=" + SOTMConfig.aimTurret);
        }
    }

    /** Plain numbers with the unit in the name, so Dashboard can graph every one. Problems show only when there are any. */
    @Override
    protected void showTelemetry() {
        PositionHistory.Motion m = SharedData.getOdometryWheelIMUMotion((long) SOTMConfig.MOTION_FIT_WINDOW_MS);
        double speed = m == null ? 0 : Math.hypot(m.vx, m.vy); // mm/ms = m/s
        SOTM.Solution s = SOTM.usableSolution();
        if (shootAllAction != null && shootAllAction != firedShot && shootAllAction.getOpenStopper().getHasStarted()) {
            firedShot = shootAllAction;
            lastFireText = String.format(Locale.US, "%s: %.2f m/s, K %.2f%s", firedShot.getName(), speed, SOTMConfig.K,
                    s == null ? ", SOTM off" : "");
        }

        telemetry.addData("SOTM", !SOTMConfig.aimTurret ? "OFF" : s == null ? "NO SOLUTION" : "ON");
        number("K", "%.2f", SOTMConfig.K);
        telemetry.addData("Ready", shooterRun.isWithinRange() && turretAutoAlignTeleOp.isWithinRange());
        number("Speed m/s", "%.2f", speed);
        number("Lead mm", "%.0f", s == null ? 0 : speed * s.flightTimeMS);
        number("Distance mm", "%.0f", shooterRun.getDistanceMM());
        number("RPS", "%.1f", shooterRun.getCurrentRPS());
        number("RPS target", "%.1f", shooterRun.getTargetRPS());
        number("Turret error deg", "%.1f", turretAutoAlignTeleOp.getDeltaAngleDeg());
        telemetry.addData("Last shot", lastFireText);
        telemetry.addData("Odometry", SharedData.getOdometryWheelIMUPosition().toCompactString());
        String lut = tableProblem(ShooterInterpolationConfig.shooterData);
        if (!lut.startsWith("ok")) telemetry.addData("LUT", lut);
    }

    private void number(String label, String format, double value) {
        telemetry.addData(label, String.format(Locale.US, format, value));
    }

    /** "ok", or the first thing wrong with the shooter table: a missing number shifts every row after it. */
    static String tableProblem(double[] rows) {
        if (rows.length == 0) return "EMPTY";
        if (rows.length % 4 != 0) return "BROKEN: every row needs 4 numbers";
        for (int i = 0; i < rows.length; i += 4) {
            if (i > 0 && rows[i] <= rows[i - 4]) return "BROKEN: not sorted at row " + (i / 4 + 1);
            if (MathFunctions.clamp(rows[i + 2], ShooterConfig.MIN_HOOD, ShooterConfig.MAX_HOOD) != rows[i + 2]) {
                return String.format(Locale.US, "BROKEN: hood at %.0f mm is %.4f", rows[i], rows[i + 2]);
            }
            if (MathFunctions.clamp(rows[i + 3], 200, 1500) != rows[i + 3]) {
                return String.format(Locale.US, "CHECK time of flight at %.0f mm: %.0f ms", rows[i], rows[i + 3]);
            }
        }
        return "ok, " + rows.length / 4 + " rows";
    }
}
