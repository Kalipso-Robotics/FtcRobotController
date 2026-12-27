# Changelog

## Not released yet

The first public version. Tested on a laptop with a pretend robot and in an Android 7.1 emulator, not on a Control Hub. The first release waits for that.

- Loading new code on the hub skips Android's ahead-of-time compile: 0.5 s instead of 3.8 s for a 1,363 class team, timed on a Control Hub outside the robot app.
- A push now restarts the robot app to start the new code, and only while no OpMode is active. A push during an OpMode is refused and does not start later. No old thread, static value or class is left, like after a normal install.
- New code that can't start, or crashes in its first 10 seconds, is an error, not a return to older code: no team code runs, the build fails with the reason, and the Driver Station lists `KLOAD PUSH FAILED`. A refused push changes nothing.
- If new code crashes the app during an OpMode, K Load tells the hubs to stop the motors before it restarts the app. Not tried on a hub.
- If K Load itself can't start, the Driver Station lists `KLOAD IS OFF`.
- A power cut no longer costs you code that was already confirmed.
- A push shows four steps and ends in one block: `SUCCESS`, `NOT SENT`, `PUSH FAILED` or `NOT CONFIRMED`. The build error gives the reason too.
- `./gradlew kloadStatus` says which source files are not on the robot yet. It sends nothing.
- `./gradlew kloadFreshLogs` fetches only the logs that the running code wrote, and fails if that is not the code on this laptop. Tested only with a pretend robot.
- Changing a hardware driver, a class with a method the SDK calls by itself (such as `@OnCreate`), or a team class they use is refused with "do a normal install". Before, some of these kept running the old code without a warning.
- Two team OpModes with the same name stop a push, and the reason gives that name. If an OpMode from a library, Blocks or OnBotJava has the same name, yours is listed with its class name added, and the Driver Station says so.
- The command waits up to 90 s for the robot. After 15 s of silence it starts the robot app once, if it isn't running.
- The Driver Station shows `KLoad successfully ran` when newly sent code has passed its 10 second health check, if a Driver Station is connected.
- The robot's status and answer files always have the same size, so the laptop can't read a cut-off one while the hub still remembers the old size.
- Deleting a shared file no longer fails when the laptop took it away first.
