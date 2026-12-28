# First time on a hub

A person does this, with the robot on blocks. Stop at the first surprise.

> [!IMPORTANT]
> **A person does this, with the robot on blocks and the Driver Station in hand.** Keep clear of arms and lifts. Stop at the first surprise and write down what you saw.

You need the robot, the Driver Station, one laptop with K Load [installed](install.md), and a way to reach the hub: USB, or its Wi-Fi.

**Only over Wi-Fi: connect adb first**

```bash
adb connect 192.168.43.1:5555
```

This lets the laptop talk to the hub without a cable. If `adb` is not found, it is in the `platform-tools` folder of your Android SDK.

## The basics

1. Do a full install. Then fetch the robot's log with the command below. It should say `running the installed app`, with no `K Load is off`.
2. Change some telemetry text and run `./gradlew kload`. The Driver Station should lose the robot app for a few seconds. Write down how long, because nobody has measured it. About 10 seconds after it is back, `KLoad successfully ran` should pop up. Start the OpMode and look for the new text. Run `./gradlew kloadStatus`: it should say `UP TO DATE`. Restart the robot and look for the hot code warning on the Driver Station.
3. Restart the robot from the Driver Station. The new text should still be there. Power it off and on, and look again.
4. Add a new OpMode, send it, and find it on the Driver Station. Delete it, send again, and check it is gone.

**Fetch the robot's log without sending code**

```bash
./gradlew kloadLog
```

It prints where the log file is. Open that file.

## When things go wrong

5. **Robot on blocks.** Start an OpMode that turns a motor and send code. The motor should stop before the app restarts, the Driver Station should say `KLoad stops ... to load new code`, and the result should say `Stopped` and the name. Try it in INIT too, and with a LinearOpMode that never checks `opModeIsActive()`. No hub has done this yet.
6. Turn off the laptop's Wi-Fi in the middle of a send, then check the robot, also after a restart. Old text or new text is fine, because the upload may have finished. A mix, or an app that won't start, is a fault.
7. Pull the robot's power in the middle of a send. Check the same way.
8. Send a change, then press Run in Android Studio without changing anything. The new text should be gone, with no hot code warning.

Then try the very same app file twice. Save the APK and install it, send a change, and install the same file again.

**Install a saved APK again**

```bash
adb install -r saved.apk
```

`-r` replaces the installed app. The new text should be gone after the second install.

## Code that crashes

9. Send this class, then take it out again.

**A class that kills the app as it loads**

```java
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Crash {
    public static int x = 1;
    static { System.exit(1); }
}
```

`System.exit` stops the app. After two failed starts, the third start should list `KLOAD PUSH FAILED` and none of your OpModes. The build says `PUSH FAILED`, or `NOT CONFIRMED` if the app stayed away too long. If the app doesn't come back by itself, restart the robot, twice if needed. This needs FTC Dashboard in your project.

Then try a crash **with a motor running, robot on blocks, a hand near the power switch**: an OpMode that starts a motor and a thread that throws, started within 10 seconds of the restart. The motor should stop at once. This has never been tried on a hub.

**Delete `Crash` before any normal install.** Installed, it stops the app at every start and K Load can't undo that. If it happens, delete the class and press Run again.

## Last

10. If you use FTC Dashboard, change a value there after a send, and check the robot uses it.
11. Send 20 times in a row. The robot app should come back every time, with the newest text.
12. Send us the `.log` files in `kload-logs/`, not the `fresh-` folders: those are not cleaned and can hold private data. Read the files first.

[Open an issue](https://github.com/DarrenChan99/KLoad/issues) with what you saw.

---

Tested on: Nobody has done these steps on a hub. Pushes, a refusal, crashes and power cuts were tried in an Android 7.1 emulator.
