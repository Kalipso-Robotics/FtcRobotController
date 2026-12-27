package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Plays a team's OpModes. */
public final class TeamOpModes {
    abstract static class Base extends OpMode {
        @Override
        public void init() {
        }

        @Override
        public void loop() {
        }
    }

    @TeleOp(name = "Drive")
    public static class OldDrive extends Base {
    }

    @TeleOp
    public static class Deleted extends Base {
    }

    @TeleOp(name = "Drive")
    public static class NewDrive extends Base {
    }

    @Autonomous(name = "Red", group = "Match", preselectTeleOp = "Drive")
    public static class Red extends Base {
    }

    @Disabled
    @TeleOp
    public static class Off extends Base {
    }

    @TeleOp
    public static class Library extends Base {
    }

    @TeleOp
    public static class NotAnOpMode {
    }
}
