package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

/**
 * Pattern: ShooterRun, without the hood or the distance table. Runs both intake sides open loop at a power (setPower,
 * what shots use) or holds them closed loop at a target RPS. Done only once stopped (stop() / STOP mode);
 * isWithinRange() says when either side is at speed (always true at a fixed power).
 */
public class IntakeRun extends Action {
    public static final String TAG = "Shooting_IntakeRun";

    private final Intake intake;
    private IntakeRunMode intakeRunMode;

    private double targetRPS = 0;
    private double power = 0; // > 0 = open loop at this power instead of holding targetRPS
    private boolean isWithinRange = false;

    public IntakeRun(Intake intake, double targetRPS) {
        this.intake = intake;
        this.intakeRunMode = IntakeRunMode.RUN_USING_TARGET_RPS;
        this.targetRPS = targetRPS;
        this.name = "IntakeRun";
    }

    @Override
    public void update() {
        if (!hasStarted) {
            hasStarted = true;
            KLog.d(TAG, () -> "event=start mode=" + intakeRunMode + " targetRps=" + targetRPS + " ratioB=" + IntakeConfig.FEED_SIDE_B_RATIO);
        }

        switch (intakeRunMode) {
            case STOP:
                intake.stop();
                targetRPS = 0;
                isWithinRange = false;
                isDone = true;
                return;
            case RUN_USING_TARGET_RPS:
                break;
        }

        if (power > 0) {
            intake.getModule(IntakeSide.FRONT).run(power);
            intake.getModule(IntakeSide.BACK).run(Math.min(1, power * IntakeConfig.FEED_SIDE_B_RATIO));
            isWithinRange = true; // no speed to hold
            return;
        }

        // Side B runs at FEED_SIDE_B_RATIO times side A (read every loop so Dashboard / test edits apply live)
        double targetA = getTargetRPSSideA();
        double targetB = getTargetRPSSideB();
        intake.getModule(IntakeSide.FRONT).runRPS(targetA);
        intake.getModule(IntakeSide.BACK).runRPS(targetB);
        isWithinRange = intake.getModule(IntakeSide.FRONT).isAtRPS(targetA, IntakeConfig.FEED_RPS_TOLERANCE)
                || intake.getModule(IntakeSide.BACK).isAtRPS(targetB, IntakeConfig.FEED_RPS_TOLERANCE);

        if (KLog.isDebug()) {
            KLog.d(TAG, () -> "mode=" + intakeRunMode + " targetRps=" + targetRPS + " ratioB=" + IntakeConfig.FEED_SIDE_B_RATIO
                    + " withinRange=" + isWithinRange);
        }
    }

    public boolean isWithinRange() {
        return isWithinRange;
    }

    public void stop() {
        setIntakeRunMode(IntakeRunMode.STOP);
        KLog.d(TAG, "event=stop");
    }

    public void setIntakeRunMode(IntakeRunMode intakeRunMode) {
        this.intakeRunMode = intakeRunMode;
        KLog.d(TAG, () -> "event=setMode mode=" + intakeRunMode);
        this.update();
    }

    public IntakeRunMode getIntakeRunMode() {
        return intakeRunMode;
    }

    /** Runs both sides open loop at this power (1 = full) instead of holding an RPS; 0 = back to the RPS. */
    public void setPower(double power) {
        this.power = power;
    }

    public void setTargetRPS(double targetRPS) {
        this.targetRPS = targetRPS;
    }

    public double getTargetRPS() {
        return targetRPS;
    }

    public double getTargetRPSSideA() {
        return targetRPS;
    }

    public double getTargetRPSSideB() {
        return targetRPS * IntakeConfig.FEED_SIDE_B_RATIO;
    }

    public Intake getIntake() {
        return intake;
    }
}
