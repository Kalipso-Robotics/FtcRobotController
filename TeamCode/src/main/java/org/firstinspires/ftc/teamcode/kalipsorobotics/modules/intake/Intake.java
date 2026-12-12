package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig.OUT_OF_RANGE_THRESHOLD;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.IShooterPredictor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterInterpolationDataLookup;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * The double-sided intake: module A (front, +X) and module B (back), plus the Flower on whichever
 * side ModuleConfig.FLOWER_SIDE says. Both-side commands are here; getModule() hands out one side
 * for callers that run them separately. Which side runs when is decided by the caller, not here.
 */
public class Intake {

    private final IntakeModule intakeSideFront;
    private final IntakeModule intakeSideBack;
    private final FlowerMech flowerMech;

    private final IShooterPredictor predictor;


    public Intake(OpModeUtilities opModeUtilities) {
        intakeSideFront = new IntakeModule(opModeUtilities, IntakeSide.FRONT, IntakeConfig.SIDE_FRONT);
        intakeSideBack = new IntakeModule(opModeUtilities, IntakeSide.BACK, IntakeConfig.SIDE_BACK);
        flowerMech = new FlowerMech(opModeUtilities, getModule(ModuleConfig.FLOWER_SIDE));

        predictor = new ShooterInterpolationDataLookup();
    }

    /** Direct-injection constructor (unit tests, public so actions tests can build one). The flower must already be attached to one of the modules. */
    public Intake(IntakeModule intakeSideFront, IntakeModule intakeSideBack, FlowerMech flowerMech) {
        this.intakeSideFront = intakeSideFront;
        this.intakeSideBack = intakeSideBack;
        this.flowerMech = flowerMech;
        this.predictor = null;
    }

    public IntakeModule getModule(IntakeSide side) {
        return side == IntakeSide.FRONT ? intakeSideFront : intakeSideBack;
    }

    /** The module facing a robot-frame forward (+X) direction or velocity: A for forward or zero, B for backward. */
    public IntakeModule getModuleFacing(double robotForward) {
        return robotForward >= 0 ? intakeSideFront : intakeSideBack;
    }

    public FlowerMech getFlower() {
        return flowerMech;
    }

    /** Open loop on both sides, the closest equivalent of last year's single intake motor. */
    public void run(double power) {
        intakeSideFront.run(power);
        intakeSideBack.run(power);
    }

    /** Closed loop on both sides at this motor RPS, each with its own gains. Call every loop; run() / stop() end it. */
    public void runRPS(double targetRPS) {
        intakeSideFront.runRPS(targetRPS);
        intakeSideBack.runRPS(targetRPS);
    }

    public void stop() {
        intakeSideFront.stop();
        intakeSideBack.stop();
    }

    /** Lowers both sides. Does not touch the flower. */
    public void lower() {
        intakeSideFront.lower();
        intakeSideBack.lower();
    }

    /** Raises both sides (the flower's side raises the flower first, see IntakeModule.raise). */
    public void raise() {
        intakeSideFront.raise();
        intakeSideBack.raise();
    }

    /** Call once per loop. */
    public void update() {
        intakeSideFront.update();
        intakeSideBack.update();
    }

    /** True when both sides are within toleranceRPS of targetRPS. */
    public boolean isAtRPS(double targetRPS, double toleranceRPS) {
        return intakeSideFront.isAtRPS(targetRPS, toleranceRPS) && intakeSideBack.isAtRPS(targetRPS, toleranceRPS);
    }

    /** Balls held, as last published by BeamBreakArray to SharedData. */
    public int getBallCount() {
        return SharedData.getBallCount();
    }

    /** True when the published beam-break count is at capacity. */
    public boolean isFull() {
        return SharedData.getBeamBreakData().isFull();
    }

    public double getIntakeRPSPrediction(double distanceMM) {
        if (distanceMM > OUT_OF_RANGE_THRESHOLD) {
            if (KLog.isDebug()) {
                KLog.d("Intake", () -> "event=outOfRangeFallback distanceMm=" + distanceMM +
                        " fallbackMm=" + ShooterInterpolationConfig.FALLBACK_OUT_OF_RANGE_DISTANCE_MM);
            }
            return predictor.predict(ShooterInterpolationConfig.FALLBACK_OUT_OF_RANGE_DISTANCE_MM).intakeRPS;
        }
        return predictor.predict(distanceMM).intakeRPS;
    }

    public double getRPSSideA() {
        return intakeSideFront.getRPS();
    }
    public double getRPSSideB() {
        return intakeSideBack.getRPS();
    }

}
