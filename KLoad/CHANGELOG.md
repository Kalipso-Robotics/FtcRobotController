# Changelog

## Not released yet

- `./gradlew competition` installs the app without K Load, for competition games. Nothing can push to it. With K Dash in the project, K Dash's own check runs too.

The first public version. Tested on a laptop with a pretend robot and in an Android 7.1 emulator. Four pushes ran on one Control Hub on 2026-12-27, with a version from before the quick start. The first release waits for more.

- After a push, the robot starts without the FTC SDK's fixed waits: 5 s for USB devices and 3 s for a Wi-Fi address. K Load skips a wait only when a check shows that it isn't needed, and otherwise the SDK starts the usual way. On an emulator, a restart takes 2.4 to 3.7 s instead of 10 to 11 s. Not tried on a hub.

- Loading new code on the hub skips Android's ahead-of-time compile: 0.5 s instead of 3.8 s for a 1,363 class team, timed on a Control Hub outside the robot app.
- A push now restarts the robot app to start the new code, and no old thread, static value or class is left, like after a normal install.
- A push stops an OpMode that is active, the way STOP on the Driver Station does, and the result says which. Before, it was refused. If the OpMode does not stop in 5 seconds, the push is given up and never starts later.
- `./gradlew kload` ends with `KLOAD: STARTED` as soon as the robot runs the new code, about 10 s earlier than before. `-Pkload.confirm=true` waits for the health check and ends with `KLOAD: SUCCESS`.
- A push is about 6 s faster, 12 s instead of 18 s on an emulator. The laptop starts the robot app again as soon as it is gone, because Android takes 5 s, and packs the code while it checks the libraries. Android's own start stays as the backup.
- The first one to read the OpMode list after a start, such as FTC Dashboard, already gets the pushed OpModes.
- The robot takes pushes and says what it runs while it is still starting, for example while it waits for its Wi-Fi.
- A push is refused if a class outside the team's package uses one inside it, because it would run the installed copy.
- FTC Dashboard no longer shows `@Config` classes that the pushed code doesn't have.
- A push that needs a normal install names what changed, if this laptop built the installed app.
- New code that can't start, or crashes in its first 10 seconds, is an error, not a return to older code: no team code runs, the build fails with the reason, and the Driver Station lists `KLOAD PUSH FAILED`. A refused push changes nothing.
- If new code crashes the app during an OpMode, K Load tells the hubs to stop the motors before it restarts the app. Not tried on a hub.
- If K Load itself can't start, the Driver Station lists `KLOAD IS OFF`.
- A power cut no longer costs you code that was already confirmed.
- A push shows four steps and ends in one block: `STARTED`, `SUCCESS`, `NOT SENT`, `PUSH FAILED` or `NOT CONFIRMED`. The build error gives the reason too.
- `./gradlew kloadStatus` says which source files are not on the robot yet. It sends nothing.
- `./gradlew kloadFreshLogs` fetches only the logs that the running code wrote, and fails if that is not the code on this laptop. Tested only with a pretend robot.
- Changing a hardware driver, a class with a method the SDK calls by itself (such as `@OnCreate`), or a team class they use is refused with "do a normal install". Before, some of these kept running the old code without a warning.
- Two team OpModes with the same name stop a push, and the reason gives that name. If an OpMode from a library, Blocks or OnBotJava has the same name, yours is listed with its class name added, and the Driver Station says so.
- The command waits up to 90 s for the robot. After 15 s of silence it starts the robot app once, if it isn't running.
- The Driver Station shows `KLoad successfully ran` when newly sent code has passed its 10 second health check, if a Driver Station is connected.
- The robot's status and answer files always have the same size, so the laptop can't read a cut-off one while the hub still remembers the old size.
- Deleting a shared file no longer fails when the laptop took it away first.
