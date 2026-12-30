package org.firstinspires.ftc.teamcode.kalipsorobotics.actions;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.Prism.Color;
import org.firstinspires.ftc.teamcode.kalipsorobotics.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.kalipsorobotics.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/** Whole strip shows the ball count: 0 white, 1 red, 2 orange, 3 yellow, 4 flashing green. */
public class BallLights {
    private static final int STRIP_LENGTH = 12;
    private static final int BRIGHTNESS = 90;
    private static final int FLASH_PERIOD_MS = 600;

    private static final Color OFF = new Color(0, 0, 0);
    // Less green than Color.ORANGE, which is hard to tell from yellow on LEDs.
    private static final Color ORANGE = new Color(255, 80, 0);

    private final GoBildaPrismDriver prism;
    /** Index = ball count. */
    private final PrismAnimations.AnimationBase[] animations = {
            new PrismAnimations.Solid(Color.WHITE),
            new PrismAnimations.Solid(Color.RED),
            new PrismAnimations.Solid(ORANGE),
            new PrismAnimations.Solid(Color.YELLOW),
            new PrismAnimations.Blink(Color.GREEN, OFF, FLASH_PERIOD_MS, FLASH_PERIOD_MS / 2),
    };
    private int lastCount = -1;

    public BallLights(HardwareMap hardwareMap) {
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        prism.setStripLength(STRIP_LENGTH);
        prism.clearAllAnimations();

        for (PrismAnimations.AnimationBase animation : animations) {
            animation.setBrightness(BRIGHTNESS);
            animation.setIndexes(0, STRIP_LENGTH - 1);
        }
    }

    /** Call every loop. Only writes to the strip when the count changes. */
    public void update() {
        int count = Math.max(0, Math.min(SharedData.getBallCount(), animations.length - 1));
        if (count == lastCount) return;
        lastCount = count;

        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, animations[count]);
    }
}
