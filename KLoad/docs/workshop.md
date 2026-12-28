# Workshop card

First day with K Load on a real robot. **Robot on blocks, a person next to it, Driver Station in hand.** Stop at the first surprise.

## Switch it on

1. Set `hotloader=kload` in `gradle.properties`, if your project has that switch. If not, follow [Install](install.md).
2. Sync Gradle, then press **Run** once. This is a normal install.
3. From now on push with `./gradlew kload`, or the **New KLoad** button if your project has it.

## Read the result

```
[1/4] Packed your code in 2.0 s
[2/4] Sending 876691 bytes
[3/4] The robot checks it, then restarts its app. This can take half a minute
[3/4] Stopping "TeleOp Blue" on the robot
[4/4] New code started. The robot watches it for 10 s

------------------------------------------------------------
KLOAD: STARTED
------------------------------------------------------------
Robot   Runs your new code, e6861291e88d, and watches it for 10 s
Stopped "TeleOp Blue"
Time    21 s
Next    If it crashes in those 10 s, no team code runs. The Driver Station
        then lists KLOAD PUSH FAILED, and gradlew kloadStatus says why
------------------------------------------------------------
```

| You see | It means | Do |
| --- | --- | --- |
| `KLOAD: STARTED` | The robot runs exactly what you sent. It does not mean the code is right | Test it on blocks |
| `KLOAD: SUCCESS` | The same, and it stayed up for 10 s. Only with `-Pkload.confirm=true` | Test it on blocks |
| `KLOAD: NOT SENT` | The build stopped first, for example on a compile error. The robot is unchanged | Fix the first error, push again |
| `KLOAD: PUSH FAILED` | Your new code does not run. `Why` has the reason. `Robot`, if shown, says what the robot has now | Fix it, push again |
| `KLOAD: NOT CONFIRMED` | The robot gave no clear answer, or none is connected | **Check the robot before you drive** |

Example. Your times will differ. If the Driver Station lists `KLOAD PUSH FAILED`, no team code runs. Init it to read why. If it lists `KLOAD IS OFF`, the installed app runs and not your last push.

## Try these, in this order

- [ ] Push changed telemetry text. Start the OpMode and look for it.
- [ ] Power the robot off and on. The new text is still there.
- [ ] Push while an OpMode turns a motor, **on blocks**. The motor stops, the result says `Stopped` and its name, and the new code runs.
- [ ] Push two OpModes with the same name, or [code that crashes](first-time.md#code-that-crashes). It fails, and no team OpMode is listed. Push a fix.
- [ ] Change a Dashboard value after a push. The robot uses it.
- [ ] Push 20 times. Every one says `STARTED` and shows the newest text.

## If something goes wrong

- **Back to normal:** press **Run**, then `./gradlew kloadStatus`. It must say `Robot runs: the last normal install`. If not, change a line and press Run again.
- **Logs:** each push writes one file in `kload-logs/`, with every step, the robot's own log and the crash. The path is the last line. `./gradlew kloadLog` fetches the robot's log without a push.
- **What does the robot run?** `./gradlew kloadStatus`
- **Logs for you or an AI agent:** `./gradlew kloadFreshLogs` fetches only logs from the running code, and says if that is your newest code. [More](fresh-logs.md)
- **Matches:** use a normal install until K Load has passed this list on your robot.
