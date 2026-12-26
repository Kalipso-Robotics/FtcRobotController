package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.Clock;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Tracks the robot with the localizer on an OctoQuad. Set its ports, offsets, encoder resolution
 * and encoder directions, and call resetLocalizerAndCalibrateIMU(), before the first update().
 * Driving forward must raise its x, and driving left must raise its y.
 */
public final class OctoQuadLocalizer extends SensorLocalizer {
    private final OctoQuad octoQuad;
    private final OctoQuad.LocalizerDataBlock data = new OctoQuad.LocalizerDataBlock();

    public OctoQuadLocalizer(OctoQuad octoQuad) {
        this(octoQuad, Clock.SYSTEM);
    }

    OctoQuadLocalizer(OctoQuad octoQuad, Clock clock) {
        super(clock);
        this.octoQuad = octoQuad;
    }

    @Override
    public void update() {
        octoQuad.readLocalizerData(data);
        if (!data.crcOk) return;
        if (data.localizerStatus != OctoQuad.LocalizerStatus.RUNNING) {
            restart();
            return;
        }
        // The board also reports a velocity, but does not document which axes it is along.
        track(new Pose2d(DistanceUnit.INCH.fromMm(data.posX_mm), DistanceUnit.INCH.fromMm(data.posY_mm),
                data.heading_rad));
    }
}
