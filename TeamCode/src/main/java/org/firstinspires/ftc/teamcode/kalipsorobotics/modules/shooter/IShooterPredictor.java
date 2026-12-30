package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

/**
 * Interface for shooter parameter prediction.
 * Implementations provide RPS and hood position based on distance to target.
 */
public interface IShooterPredictor {

    /**
     * Result containing shooter parameters.
     */
    class ShooterParams {
        public final double shooterRPS;
        public final double hoodPosition;

        public ShooterParams(double shooterRPS, double hoodPosition) {
            this.shooterRPS = shooterRPS;
            this.hoodPosition = hoodPosition;
        }

        @Override
        public String toString() {
            return String.format("ShooterParams(rps=%.2f, hood=%.4f)", shooterRPS, hoodPosition);
        }
    }

    /**
     * Get shooter parameters for a given distance to target.
     *
     * @param distanceMM Distance to target in millimeters
     * @return Shooter parameters (RPS and hood position)
     */
    ShooterParams predict(double distanceMM);

    /** Slope of RPS over distance, in RPS per mm. 0 where predict() holds its value (outside the table). */
    double rpsPerMM(double distanceMM);
}
