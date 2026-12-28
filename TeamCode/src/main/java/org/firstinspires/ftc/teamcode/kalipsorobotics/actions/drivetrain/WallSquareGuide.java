package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;

/**
 * Soft-squares the robot to the nearest wall in TeleOp: when at least MIN_FRACTION of the robot is in a
 * strip along any wall, the turn becomes STICK_WEIGHT * stick + (1 - STICK_WEIGHT) * P(heading -> nearest 90°).
 * X/Y stay manual. Heading-only port of kleongf/FTC_Decode IouZoneGuide (see RobotFootprint.fractionInside).
 * Strips are symmetric, so both alliance frames get the same zones.
 * A full opposite stick can't fully beat a saturated pull (0.3 vs 0.7): toggle it off to override.
 */
@Config
public class WallSquareGuide {
    public static boolean ENABLED_DEFAULT = false;
    public static double WALL_ZONE_DEPTH_MM = 600;
    public static double MIN_FRACTION = 0.5;
    public static double STICK_WEIGHT = 0.3;
    public static double KP = PurePursuitAction.P_ANGLE;
    /** Flip to -1 if the robot turns away from square. Same sign as MoveStraightPIDAction's heading PID. */
    public static double TURN_SIGN = 1;

    private WallSquareGuide() {
    }

    /** Nearest multiple of 90° (rad, wrapped) when the robot is in a wall strip, else null. */
    public static Double targetHeading(Position p) {
        double f = FieldConfig.FIELD_MM;
        double d = WALL_ZONE_DEPTH_MM;
        double[][] strips = {{0, 0, d, f}, {f - d, 0, f, f}, {0, 0, f, d}, {0, f - d, f, f}};
        Point c = new Point(p.getX(), p.getY());
        for (double[] strip : strips) {
            if (RobotFootprint.fractionInside(c, p.getTheta(), strip) >= MIN_FRACTION) {
                double quarter = Math.PI / 2;
                return MathFunctions.angleWrapRad(Math.round(p.getTheta() / quarter) * quarter);
            }
        }
        return null;
    }

    /** The turn to drive with: stickTurn unchanged outside the wall strips, blended with the squaring pull inside. */
    public static double turn(double stickTurn, Position p) {
        Double target = targetHeading(p);
        if (target == null) {
            return stickTurn;
        }
        double error = MathFunctions.angleWrapRad(target - p.getTheta());
        double pull = MathFunctions.clamp(TURN_SIGN * KP * error, -1, 1);
        return STICK_WEIGHT * stickTurn + (1 - STICK_WEIGHT) * pull;
    }
}
