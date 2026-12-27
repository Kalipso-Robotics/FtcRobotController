package com.kalipso.kload.android;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;

/** An OpMode that moves nothing and says what is wrong. After a push that did not work it is the only one in the list. */
final class PushFailed extends OpMode {
    static final OpModeMeta META = meta("KLOAD PUSH FAILED"), OFF = meta("KLOAD IS OFF");
    private final String[] lines;

    private PushFailed(String... lines) {
        this.lines = lines;
    }

    static PushFailed because(String why) {
        return new PushFailed("Your last push did not work, so no team code runs.", why,
                "Push again, or do a normal install. The log is in kload-logs on the laptop.");
    }

    static PushFailed off(String why) {
        return new PushFailed("K Load did not start. The installed app runs, and not your last push.", why, "Do a normal install.");
    }

    private static OpModeMeta meta(String name) {
        return new OpModeMeta.Builder().setName(name).setFlavor(OpModeMeta.Flavor.TELEOP)
                .setGroup(OpModeMeta.DefaultGroup).setSource(OpModeMeta.Source.ANDROID_STUDIO).build();
    }

    @Override
    public void init() {
        for (String line : lines) telemetry.addLine(line);
    }

    @Override
    public void loop() {
        init();
    }
}
