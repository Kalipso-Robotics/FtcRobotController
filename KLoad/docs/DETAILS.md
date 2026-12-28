# KLoad in detail

Sends new team code to an FTC robot without a full install. If the new code can't start or crashes the app, the push fails and no team code runs until the next push or normal install. Older code never takes its place.

**Barely tested on a real Control Hub.** Four pushes ran on one on 2026-12-27, before the quick start was added. The rest was tested on a laptop with a pretend robot and in an Android 7.1 emulator. Reviews found problems, and those were fixed and tested on a laptop only. The first try on a hub must be on blocks, with a person present. [Why it works this way](why.md).

## Use it

The docs for people are in this folder: [what it can do](README.md), [install](install.md) (also how to move from Sloth), [workshop card](workshop.md), [first time on a hub](first-time.md), [messages](messages.md), [going back](remove.md) and [troubleshooting](troubleshooting.md).

**Barely tested on a real hub. Try it first on blocks, with a person present.** After `NOT CONFIRMED`, treat the new code as running. The `.log` files in `kload-logs/` leave out keys, passwords, Wi-Fi names, your name and your home folder, but have class names and error messages from your code.

### A new laptop

Pull the repo, press Run once, commit `kload.keys`. That's all. There is no password to share.

The first build makes a key pair for that laptop. The private half stays in `~/.kload` in its home folder. Only the public half goes in `kload.keys`, and that list is safe in a public repo. The robot runs only code signed by a laptop on the list in its installed app.

- **Why not one key for the team?** It would have to be in the repo or in a chat, and then anyone who reads it can sign code for your robot.
- **"This robot does not trust this laptop yet"** means the last full install came from a laptop that didn't have your line. Pull, press Run once, and commit.
- **Lost laptop?** Put `#` in front of its line in `kload.keys` and do a full install. Until that install, the robot still trusts it. Don't delete the line: a git merge can bring a deleted line back.

## What it reloads

Only `org.firstinspires.ftc.teamcode`. Change it with `kload.hot=your.package` in `gradle.properties`, then do a full install. It refuses packages that would reach the SDK or K Dash.

You need a full install when you change a library, an asset, a Java resource file, `res`, the manifest, anything in `FtcRobotController`, a hardware driver, or code outside that package. A class outside the package may not use one inside it, because it would get the installed copy, so K Load refuses the push and names both. You don't have to remember this. K Load compares fingerprints and refuses.

The SDK takes some team classes from the installed app: hardware drivers, classes with methods marked `@OnCreate`, `@OnCreateEventLoop`, `@OnCreateMenu`, `@OnDestroy`, `@WebHandlerRegistrar` or `@OpModeRegistrar`, and classes marked for Blocks, such as `@ExportToBlocks`. Those stay as installed, and so does every team class they use, and every class that uses their fields or methods without `public`. Change one and the push is refused until you do a normal install.

## How new code starts

The robot checks the signed bundle and stores it. If an OpMode is active, in INIT or running, it then stops it. Then it restarts its app, the same way the SDK restarts it, and the laptop starts it again as soon as it is gone. If the laptop has lost the robot by then, Android starts it. Android takes 5 s for that, though the SDK asks for 1.5 s. The new code loads in that fresh app. No old thread, static value or class is left, like after a normal install. The Driver Station loses the robot app for a few seconds. How long on a real hub is not measured.

**Stopping the OpMode.** The robot does what STOP on the Driver Station does, so the SDK tells the hubs to stop the motors before it waits for the OpMode. An OpMode that ignores STOP makes the SDK restart the app after about 2.5 seconds, and that start runs the new code. If the OpMode is still there after 5 seconds, or a driver started another one, the push is given up first and then reported, so it never starts later. A push that is refused, for example for its signature or its libraries, never stops an OpMode. The checks come first, on a thread of the lowest priority.

**The trial.** `./gradlew kload` ends with `KLOAD: STARTED` when the robot runs the new code. The robot watches it for 10 more seconds, counted from when its OpModes are listed. With `-Pkload.confirm=true` the command waits for that and ends with `KLOAD: SUCCESS`.

**Libraries that look up your classes by name** should use the class loader of your OpMode, `getClass().getClassLoader()`. `Class.forName` inside a library finds the installed copy. The thread's context class loader is set to the pushed code when an OpMode starts.

If two team OpModes have the same name, the push fails, no team code runs, and the command gives the name they share. If an OpMode has the same name as one from a library, Blocks or OnBotJava, yours is listed as its name plus its class name, and the Driver Station says so.

## What is on the robot

`./gradlew kloadStatus` compiles, asks the robot what it runs, and lists the source files that were changed, added or deleted since. It sends no code. If the robot doesn't answer just then, or has no list of its files, it says `CAN'T TELL`. [All its messages](messages.md#what-kloadstatus-says).

FTC Dashboard's `@Config` values follow the new code. Other tools can do the same with `KLoad.addListener`.

## Check it

```bash
./check.sh
```

About six minutes on a 10-core Mac held to 6 cores, with the `kload.gradle` part. `./check.sh --mutants` breaks the Java 37 ways, one at a time, and prints which test caught each. `./check.sh --full` adds the big model, the broken variants and the Sloth bugs. That needs `GRADLE_HOME`, set to Gradle 8.13. With 8.9, Sloth's own source does not compile.

With `ANDROID_HOME` and `GRADLE_HOME` set, `./check.sh` and `./check.sh --full` also build a small FTC app with `kload.gradle` and send code from it to the pretend robot. `--full` fails without them. The first run downloads the Android Gradle plugin and the SDK libraries.

Pushes began to restart the app after the big model was last run. So the model numbers here are from the smaller models in `./check.sh`. The big one from `--full` has not been run again.

| Claim | How it was checked |
| --- | --- |
| The protocol survives power cuts, cut-off uploads, several laptops and bad bundles | **Model checked** with TLA+: 806,822 states with 2 bundles, 2 power cuts and 3 uploads. Only true inside those limits |
| Confirmed code is only replaced by newer code or a full install, and a full install beats anything sent before it | Model checked: 2,574,134 states with 2 bundles, 1 power cut, 3 uploads and 1 full install |
| It never gets stuck | Model checked: 806,822 states with 2 bundles, 2 power cuts and 3 uploads, without a full install |
| The model can fail | 12 broken versions of it. Not run since the last redesign |
| The Java does the same | **Tested** with 76 tests: 4,248 power cuts at every storage step, 4,653 runs with a second cut during recovery, 300 random lives, every truncation and bit flip of a bundle, errors from full private and shared storage, 6 laptops at once |
| The Java tests can fail | 37 broken versions of the Java, all caught |
| The deploy command doesn't say false things | Tested through a stand-in adb. The link breaks at each of its first 9 calls, in 3 ways, with and without an OpMode: 81 runs. Each time the answer is compared with what the robot runs. Also with robot storage that fails at each step (264 runs) and a link that drops for a while (162 runs). No false answer in any of them. There are 81 laptop tests |
| `kloadStatus` doesn't call old code up to date | Tested through the stand-in adb: a robot app that is gone, a waiting push, a changed library, a push that failed, and a missing or cut-off list |
| A normal install beats hot code, even of the same APK | The real `KLoad.java`, on SDK 11.0.0 and 12.0.0, with stand-ins for Android and the robot, on a laptop. Whether a real hub changes the install time is not tested |
| `kload.gradle` builds, fingerprints and sends | A small FTC app made by the check, SDK 11.0.0, Android Gradle plugin 8.7.0, Gradle 8.9 and 8.13, pretend robot |
| A broken log never breaks a load | Tested: the engine tests all run with a log that throws, and the command runs without a usable log folder on either side |
| OpModes swap correctly | Tested on the real `RegisteredOpModes` class from SDK 11.0.0 and 12.0.0, on a laptop |
| It works on real Android | An Android 7.1.1 emulator with Kalipso's real app, 1,377 pushed classes, SDK 11.0.0. Good pushes ran the new code in a new process. Broken code and a crash gave `PUSH FAILED` with the reason. A push during INIT and one during a running OpMode stopped it in under half a second, one during a LinearOpMode that ignores STOP ran after the SDK restarted the app, and one that was refused left the OpMode running. Of 4 power cuts, 1 kept the old code and 3 ran the new code, each time as the command said or with a failed build. No Control Hub hardware, Wi-Fi or Driver Station |
| A push holds the same code as a normal install | Each class compared with the APK: 1,344 of 1,377 are the same, instruction by instruction. 33 differ. In the 4 looked at, the compiler wrote the same action another way |
| Kotlin team code and the normal FTC Dashboard | A small sample on FIRST's SDK 11.0.0 project, Kotlin 2.0.21, Android Gradle plugin 8.7.0, dashboard 0.5.1. Edits were hot loaded onto the pretend robot, which doesn't load the classes. The classes were loaded separately on a laptop's Java |

After the last fixes (motor stop at a crash, storage errors, `kloadFreshLogs`) only the affected tests were run again on the laptop, not the long power-cut runs. GitHub runs those at every push.

The model leaves out: laptops taking an upload back, lost replies, storage that gives errors, a damaged state file, and a power cut in the middle of loading new code. Only the Java tests cover those. The logs are outside it too, because they never change what the engine does.

The model checks the design, not the Java. The tests cover the Java, but tests can't prove there are no bugs.

## Speed

**One push to a real Control Hub took 21.5 s** (Kalipso's app, SDK 12.0.0, one changed file, Wi-Fi, 2026-12-27). Another that day took 19.9 s. The SDK slept for 8 s of it: 5 s for USB devices, and 3 s for a Wi-Fi client address that a hub never gets, because it is the access point.

![Flame chart of one push. Two sleeps of the SDK take 8 of 21.5 seconds.](img/loading-time.svg)

**The quick start leaves out those two waits**, on the first start after a push only. It has only run on an emulator, where the restart and health check took 2.4 to 3.7 s instead of 10 to 11 s. On a hub we expect about 14 s for the whole push. That is a guess until someone times it.

- The USB wait is skipped if the hub had been on for 2 minutes at the push, the push was less than a minute ago, and Android lists exactly the same USB devices as before it. The SDK then still looks for the hubs itself.
- The Wi-Fi wait is skipped if the hub's own network is up and has its address.
- If a check fails, or a step of the quick start does, the SDK's full normal start runs. The log says why.

Compiling, closing the app and opening it again took 9.7 s of that push, so a push that restarts the app can't get below 10 s on that hub. We tried to swap the code without a restart when Android proves that the old code is gone. The proof failed after every OpMode, even a harmless one, and we don't know why, so K Load doesn't do it.

The times for a whole send are from before a push restarted the robot app. With the restart, one changed file took 12.3 to 12.6 s from `gradlew kload` to `STARTED` (3 runs, Mac, Android 7.1.1 emulator over USB), and 18.1 to 18.6 s before the laptop started the app itself. The FTC SDK sleeps 5 s of that at every start of the app, to wait for USB devices. A Control Hub is slower than that emulator, and we haven't timed it there.

Kalipso's 396 files on a busy 4-core cloud machine, whole Gradle command, Gradle already running, pretend robot: **7.4 to 8.1 s after a one-file edit (5 runs), 6.8 s for a first send with nothing to compile**. That leaves out Wi-Fi and the hub's own work. On a real robot, the new code has loaded once the command says `[4/4] New code started`. The command then waits 10 more seconds to see that the app stays up.

On a Mac laptop, we sent a small sample app to a pretend robot. We timed five edits before the change and five after, then took the middle time for each step. The whole send took **4.8 s before and 3.3 s after**. Turning classes into robot code took **1.60 s before and 0.88 s after**. The Mac was less busy in the second set, so we don't know how much of the gain came from the change.

**The loading step on a real Control Hub** (Android 7.1.2, a real team jar with 1,363 classes, 3 runs each): **3.7 to 4.0 s with `DexClassLoader`, 0.5 s with `PathClassLoader`**, which K Load now uses. The first one makes Android compile the whole jar before it returns. We timed the same steps in a separate process, not K Load inside the robot app.

## Memory

A push ends the old robot app, so its code can't stay in memory. An older test, where 200 loads in one running app held on to about 1 GB, no longer applies.

## Not tested

Everything that needs a hub:

- Android's own class loader and `fsync`, and how `/sdcard` handles files that adb wrote.
- The quick start: real USB devices such as a webcam, the hubs, and the Driver Station connecting again.
- The restart at a push: how long the robot app is away, and that it comes back every time.
- What the Driver Station shows during that restart, and its list of OpModes after it.
- What the robot's log costs. It writes a few lines per send, on K Load's own thread.
- Kotlin and FTC Dashboard on Android itself.

## Weak spots

- If the robot's shared storage lets K Load write files but not delete them, stored code never starts. Accepted, not fixed: restart the robot.
- "Confirmed" means the app stayed up for 10 s. It doesn't mean your code is right.
- The signature stops K Load from running code you didn't sign. Anyone who can use adb on the robot's Wi-Fi can still install a whole app. Change the Wi-Fi password.
- It uses three protected members of the SDK's OpMode list. If a new SDK renames them, K Load turns itself off, the installed app runs, and the Driver Station says so.
- If the power goes while the robot is reading an upload, that upload is lost. Send it again.
- The quick start uses private parts of the SDK's robot service. We read them in SDK 11.0.0 and 12.0.0. If a new SDK changes them, the robot starts the usual way, about 8 s slower.
- Debug builds only. A release build shows "K Load is off".

## Sloth

[Sloth](https://github.com/Dairy-Foundation/Sloth) had this idea first. K Load shares no code with it. `sloth/repro.sh` downloads Sloth's source and runs it to show the bugs K Load was built to avoid.

Shown by running Sloth's own code, with small stand-ins for Android:

- **0.2.4: a cut-off upload replaces the good code, and the app hangs at every start.** This matches what `kload.sh` in the team repo records from a real robot. `SlothTeamCodeLoader.kt:160` takes the file as soon as it appears. `SinisterImpl.kt:374` retries with no limit.
- **Commit `5708b10`: the deploy task waits for the wrong file.** The robot makes `sloth.lock` (`SlothTeamCodeLoader.kt:25`), the laptop looks for `lock` (`DeploySloth.kt:49` and `:89`). So it reports success while the robot is still loading.
- **Commit `5708b10`: a cut-off upload makes every start throw**, after deleting the last good jar (`SlothTeamCodeLoader.kt:183`, `:102`). An upload slower than 2.5 s is dropped (`:85`).

The hang rests on one guess: that Android's error for a cut-off jar starts with the text Sloth looks for. The team's robot behaved that way.

Only read, not run: 0.2.4's compiled deploy task also looks for `lock`. `SlothClassLoader.kt` looks up pinned classes by the jar's path instead of the class name.
