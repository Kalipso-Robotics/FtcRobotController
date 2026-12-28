# What K Load can and can't do

It sends new team code to the robot without a full install. If the new code can't start, the push fails loudly and no team code runs. Older code never takes its place.

> [!IMPORTANT]
> **K Load is barely tested on a real hub.** Four pushes ran on one Control Hub on 2026-12-27, with a version from before the quick start. The rest was tested on a laptop and in an Android 7.1 emulator. First try it **on blocks, with a person present**, and not before a match.

A full install sends the whole app. K Load sends only your team's code, and the robot app restarts with it. An OpMode that runs is stopped first. This is called **hot loading**.

**Send your code**

```bash
./gradlew kload
```

It compiles, sends, and waits until the robot runs the new code. The Driver Station loses the robot app for a few seconds while it restarts. How long on a real hub is not measured.

**See what is not on the robot yet, without sending**

```bash
./gradlew kloadStatus
```

**Fetch only the logs of the running code**

```bash
./gradlew kloadFreshLogs
```

It fails if that is not the code on this laptop. [Made for AI agents too](fresh-logs.md).

## What it can change

Java and Kotlin classes in `org.firstinspires.ftc.teamcode`: your OpModes, subsystems and constants. FTC Dashboard's `@Config` values follow the new code.

## What it can't change

Libraries, `FtcRobotController`, hardware drivers, assets, `res`, the manifest, and code outside your team's package. K Load refuses and you do a normal install.

The same goes for classes with methods marked `@OnCreate`, `@OnCreateEventLoop`, `@OnCreateMenu`, `@OnDestroy`, `@WebHandlerRegistrar` or `@OpModeRegistrar`, and for every team class that they or a hardware driver use. [Details](DETAILS.md#what-it-reloads).

A send also restarts every `static` field from the code, such as a pose carried from autonomous to TeleOp.

## What protects you, and what doesn't

- **A push stops the OpMode that runs**, the way STOP on the Driver Station does, and then restarts the app. Keep clear of the robot when you push. If the OpMode does not stop within 5 seconds, the push is given up and does not start later.
- New code is on trial for 10 seconds. If the app crashes in that time, the push failed: **no team code runs**, and the Driver Station lists `KLOAD PUSH FAILED`. Push again or do a normal install.
- **The trial does not run your OpModes.** Code that drives wrong, throws inside an OpMode or kills the app later is kept.
- K Load only loads code signed with a key you put in the app. But anyone who can use `adb` on the robot's Wi-Fi can install a whole app, so change the Wi-Fi password.

## Next

[Install K Load](install.md), then take the [workshop card](workshop.md) to the robot. Curious? [Why it works this way](why.md).

---

Tested on: A laptop with a pretend robot, and an Android 7.1 emulator. `kloadFreshLogs` only with the pretend robot. Never a Control Hub.
