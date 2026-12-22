package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * Finds the zero position of any servo. The list of servos comes from the robot configuration on the Driver Station,
 * so a new servo shows up here by itself.
 *
 * GP1, one step per press:
 *   dpad up / down    = choose a servo
 *   dpad left / right = change the number on the screen by 0.01 (hold right bumper for 0.001). Nothing moves yet
 *   A                 = move the chosen servo to the number on the screen
 *   Y                 = save where the servo is now as its zero
 *
 * Only A moves a servo. The first A can be a big, fast move, because the robot cannot know where the
 * servo really is. Keep hands clear and check the position on the screen first.
 *
 * Saved zeros are only shown on the screen. Copy them into the code before pressing STOP.
 *
 * TURRET: turret1 and turret2 turn the same gear, so they are ONE item in the list. Every A moves both at the same time
 * by the same amount, and Y saves both.
 *   First time (TurretConfig.SERVO_2_ZERO_POS = NaN): start with turret2 OFF the gear. Its number is not known yet, so
 *   on the gear the two would fight.
 *     1. Press A. Both servos go to the same number and hold it.
 *     2. While they hold, point the turret straight ahead and put the servos on the gear.
 *     3. Fine-tune with dpad and A, then Y. Buzzing or a hot servo: STOP, take turret2 off and put it on again.
 *     4. Copy turret1's zero into SERVO_ZERO_POS and turret2's into SERVO_2_ZERO_POS.
 *   Later: both start at their zeros from TurretConfig, so they can stay on the gear.
 *   Took a turret servo off the gear? Set SERVO_2_ZERO_POS back to NaN and do the first time again.
 */
@TeleOp(name = "ServoZeroPositionTuner", group = "Check")
public class ServoZeroPositionTuner extends KOpMode {
    public static final String TAG = "Test_ServoZeroPositionTuner";
    private static final double STEP = 0.01;
    private static final double FINE_STEP = 0.001;
    private static final double START_POSITION = 0.5; // middle of the servo's range

    /** One servo from the robot configuration, and what we have done with it so far. */
    private static class TunedServo {
        final String name;
        final Servo servo;
        double position = START_POSITION; // the number on the screen
        double sentPosition = Double.NaN; // where the last A sent the servo
        boolean isOn = false;             // true after A
        double savedZero = Double.NaN; // NaN = nothing saved yet

        TunedServo(String name, Servo servo) {
            this.name = name;
            this.servo = servo;
        }

        /** The only place a servo is moved. */
        void moveToPosition() {
            isOn = true;
            sentPosition = position;
            servo.setPosition(position);
        }

        /** Changes the number on the screen, staying inside the servo's 0..1 range. The servo does not move. */
        void changePosition(double change) {
            position = MathFunctions.clamp(position + change, 0, 1);
        }

        /** The servo must be on, or the number was never tried on the real servo. */
        void saveZero() {
            if (!isOn) {
                return;
            }
            savedZero = sentPosition;
            position = sentPosition; // drop a change that was never sent
            KLog.d(TAG, () -> String.format("event=saveZero servo=%s zeroPos=%.4f", name, savedZero));
        }

        String positionText() {
            return String.format("%.4f  %s", position, isOn && position == sentPosition ? "(servo is here)" : "PRESS A TO MOVE HERE");
        }

        String zeroText() {
            return name + ": " + (Double.isNaN(savedZero) ? "not saved" : String.format("ZERO = %.4f", savedZero));
        }
    }

    /** turret1 and turret2 as one item: they always move at the same time, by the same amount. */
    private static class TurretServos extends TunedServo {
        private final TunedServo turret1;
        private final TunedServo turret2;

        TurretServos(TunedServo turret1, TunedServo turret2) {
            super("turret1 + turret2", turret1.servo);
            this.turret1 = turret1;
            this.turret2 = turret2;
            turret1.position = TurretConfig.SERVO_ZERO_POS;
            turret2.position = TurretConfig.USE_SERVO_2 ? TurretConfig.SERVO_2_ZERO_POS : TurretConfig.SERVO_ZERO_POS;
        }

        @Override
        void moveToPosition() {
            turret1.moveToPosition();
            turret2.moveToPosition();
        }

        /** Both by the same amount. If one is at the end of its range, neither changes. */
        @Override
        void changePosition(double change) {
            boolean sameDirection = TurretConfig.SERVO_2_DIRECTION == TurretConfig.SERVO_DIRECTION;
            double newPosition1 = turret1.position + change;
            double newPosition2 = turret2.position + (sameDirection ? change : -change);
            if (isInRange(newPosition1) && isInRange(newPosition2)) {
                turret1.position = newPosition1;
                turret2.position = newPosition2;
            }
        }

        @Override
        void saveZero() {
            turret1.saveZero();
            turret2.saveZero();
        }

        @Override
        String positionText() {
            String warning = TurretConfig.USE_SERVO_2 ? "" : "\nturret2 has no zero yet: keep it OFF the gear for the first A";
            return "turret1: " + turret1.positionText() + "   turret2: " + turret2.positionText() + warning;
        }

        @Override
        String zeroText() {
            return turret1.zeroText() + "   " + turret2.zeroText();
        }

        private static boolean isInRange(double position) {
            return position >= 0 && position <= 1;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        List<TunedServo> servos = findAllServos();
        int chosenIndex = 0;

        telemetry.addLine("Found " + servos.size() + " items. Nothing moves until you press A. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (servos.isEmpty()) {
                telemetry.addLine("No servos in the robot configuration");
                telemetry.update();
                continue;
            }

            // 1. Choose a servo. The % makes the list wrap around at both ends.
            if (kGamePad1.isDpadDownFirstPressed()) {
                chosenIndex = (chosenIndex + 1) % servos.size();
            }
            if (kGamePad1.isDpadUpFirstPressed()) {
                chosenIndex = (chosenIndex - 1 + servos.size()) % servos.size();
            }
            TunedServo chosen = servos.get(chosenIndex);

            // 2. Change the number on the screen.
            double step = gamepad1.right_bumper ? FINE_STEP : STEP;
            if (kGamePad1.isDpadRightFirstPressed()) {
                chosen.changePosition(step);
            }
            if (kGamePad1.isDpadLeftFirstPressed()) {
                chosen.changePosition(-step);
            }

            // 3. Move the servo there.
            if (kGamePad1.isButtonAFirstPressed()) {
                chosen.moveToPosition();
            }

            // 4. Save the zero.
            if (kGamePad1.isButtonYFirstPressed()) {
                chosen.saveZero();
            }

            showOnScreen(servos, chosen);
        }
        cleanupRobot();
    }

    /** Every servo in the robot configuration, in alphabetical order. The two turret servos are one item. */
    private List<TunedServo> findAllServos() {
        Map<String, Servo> servosByName = new TreeMap<>(); // a TreeMap keeps the names sorted
        for (Map.Entry<String, Servo> entry : hardwareMap.servo.entrySet()) {
            servosByName.put(entry.getKey(), entry.getValue());
        }

        boolean hasBothTurretServos = servosByName.containsKey("turret1") && servosByName.containsKey("turret2");
        List<TunedServo> servos = new ArrayList<>();
        for (Map.Entry<String, Servo> entry : servosByName.entrySet()) {
            String name = entry.getKey();
            matchRobotSetup(name, entry.getValue());
            if (hasBothTurretServos && name.equals("turret2")) {
                continue; // never on its own: added below, together with turret1
            }
            servos.add(new TunedServo(name, entry.getValue()));
        }
        if (hasBothTurretServos) {
            servos.removeIf(servo -> servo.name.equals("turret1"));
            servos.add(new TurretServos(new TunedServo("turret1", servosByName.get("turret1")),
                    new TunedServo("turret2", servosByName.get("turret2"))));
        }
        return servos;
    }

    /**
     * Some servos are set up in a special way by the robot code. Copy that here, or the same number would mean a
     * different place in the tuner than in the real code. A new servo with a special setup needs a line here too.
     */
    private void matchRobotSetup(String name, Servo servo) {
        if ((name.equals("turret1") || name.equals("turret2")) && servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500)); // same as Turret
        }
        if (name.equals("hood") && ShooterConfig.hoodFlipDirection) {
            servo.setDirection(Servo.Direction.REVERSE); // same as Shooter
        }
    }

    private void showOnScreen(List<TunedServo> servos, TunedServo chosen) {
        telemetry.addLine("dpad up/down: choose servo   A: MOVE (keep hands clear)   Y: save zero");
        telemetry.addLine("dpad left/right: change number " + STEP + "   hold RB: " + FINE_STEP);
        telemetry.addLine("position: " + chosen.positionText());
        telemetry.addLine();

        for (TunedServo servo : servos) {
            telemetry.addLine((servo == chosen ? "> " : "   ") + servo.zeroText());
        }
        telemetry.update();
    }
}
