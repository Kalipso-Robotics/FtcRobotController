package org.firstinspires.ftc.teamcode.kalipsorobotics.actions;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.Prism.Color;
import org.firstinspires.ftc.teamcode.kalipsorobotics.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.kalipsorobotics.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

public class BallLights {
    private final GoBildaPrismDriver prism;
    private final PrismAnimations.Solid bar1 = new PrismAnimations.Solid(Color.GREEN);
    private final PrismAnimations.Solid bar2 = new PrismAnimations.Solid(Color.GREEN);
    private int lastCount = -1;

    public BallLights(HardwareMap hardwareMap) {
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        prism.setStripLength(12);
        prism.clearAllAnimations();

        PrismAnimations.Solid off = new PrismAnimations.Solid(new Color(0, 0, 0));
        off.setIndexes(0, 11);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, off);

        bar1.setBrightness(90);
        bar2.setBrightness(90);
    }

    public void update() {
        int count = Math.max(0, Math.min(SharedData.getBallCount(), 6));
        if (count == lastCount) return;
        lastCount = count;

        int color = (count == 0) ? 0 : 255;
        int last = Math.max(count - 1, 0);

        //strip 1
        bar1.setPrimaryColor(color, 0, color);
        bar1.setIndexes(0, last);

        //strip2
        bar2.setPrimaryColor(color, 0, color);
        bar2.setIndexes(6, 6 + last);

        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_1, bar1);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_2, bar2);
    }
}