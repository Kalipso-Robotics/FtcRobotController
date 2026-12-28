<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/img/banner-dark.png">
    <img src="docs/img/banner-light.png" alt="KLoad. New robot code in seconds. A clear error if it breaks. A little purple robot carries a box to a control hub." width="100%">
  </picture>
</p>

<p align="center">
  <a href="https://github.com/DarrenChan99/KLoad/actions/workflows/checks.yml"><img src="https://github.com/DarrenChan99/KLoad/actions/workflows/checks.yml/badge.svg" alt="Checks"></a>
  <img src="https://img.shields.io/badge/FTC%20SDK-11.0-6f5bd6" alt="FTC SDK 11.0">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-4d5965" alt="MIT license"></a>
  <img src="https://img.shields.io/badge/FTC-23346%20Kalipso-6b3fb5" alt="FTC team 23346 Kalipso">
</p>

<p align="center">
  <a href="#try-to-break-it"><b>Try to break it</b></a> ·
  <a href="#install">Install</a> ·
  <a href="#how-it-stays-safe">How it stays safe</a> ·
  <a href="docs/messages.md">Messages</a> ·
  <a href="docs/README.md">Docs</a> ·
  <a href="CHANGELOG.md">Changelog</a>
</p>

KLoad sends your team's code to an FTC robot without a full install. It compiles, sends, restarts the robot app with the new code, and tells you when the robot itself says it is running. If the new code can't start or crashes the app, the push fails loudly: the build turns red, the Driver Station shows `KLOAD PUSH FAILED`, and no team code runs. Older code never takes its place.

```bash
./gradlew kload
```

> [!WARNING]
> **KLoad is barely tested on a real Control Hub.** Four pushes ran on one Control Hub on 2026-12-27, with a version from before the quick start. All four started the new code. Everything else below was tested on a laptop, some of it in an Android emulator. Do the [workshop card](docs/workshop.md) with the robot on blocks and a person beside it, not before a match, and [tell us how it went](https://github.com/DarrenChan99/KLoad/issues/new?template=first-run.yml).

## Try to break it

No robot needed. You need Java 11 or newer, and Android Studio already brings one.

```bash
git clone https://github.com/DarrenChan99/KLoad
```

Open the `KLoad/try` folder and double-click **`Try K Load.command`** on a Mac or **`Try K Load.bat`** on Windows. Send some code, then crash it, pull the power or cut the Wi-Fi while it sends. The Windows file has not been run on Windows yet.

## Install

You need your robot project (the folder with `gradlew`), Git, and internet for the first build.

1. **Get KLoad.** In your robot project's folder:

   ```bash
   git clone https://github.com/DarrenChan99/KLoad
   ```

   Add the line `KLoad/` to your project's `.gitignore`. Each laptop that builds the app needs this step.

2. **Tell Gradle.** At the bottom of `TeamCode/build.gradle`:

   ```groovy
   apply from: '../KLoad/kload.gradle'
   ```

   Keep `org.gradle.configuration-cache` off in `gradle.properties`.

3. **Do one normal install.** Press Run in Android Studio. The build makes a key for this laptop by itself.

4. **Commit two small files:** `TeamCode/src/main/assets/kload.keys` and the `.gitattributes` next to it.

From now on, `./gradlew kload` sends your code. `./gradlew kloadStatus` says which files are not on the robot yet, and sends nothing. `./gradlew kloadFreshLogs` fetches only [logs of the running code](docs/fresh-logs.md), so nobody debugs from an old one. **Only `KLOAD: STARTED` or `KLOAD: SUCCESS` means the robot runs what you sent.** After `NOT CONFIRMED`, the new code may run, so check the robot. [All messages](docs/messages.md).

**Want an agent to do it?** Paste [this](docs/agent-install.md) into one in your robot project.

<details>
<summary><b>Add another laptop, or shut one out</b></summary>

- **New laptop:** clone KLoad as in step 1, pull your project, press Run once, commit `kload.keys`. There is no password to share. The private half of the key stays in `~/.kload` on that laptop, and only the public half is in the list.
- **Lost laptop:** put `#` in front of its line in `kload.keys` and do a full install. Until that install, the robot still trusts it. Don't delete the line, because a git merge can bring it back.

</details>

<details>
<summary><b>Moving from Sloth</b></summary>

Only one of the two can be installed. [What to change](docs/install.md#moving-from-sloth) takes a few small edits. Do them before step 2. Sloth had this idea first, and KLoad shares no code with it.

</details>

<details>
<summary><b>Go back to normal, or remove it</b></summary>

Press Run in Android Studio, then check that `./gradlew kloadStatus` says `Robot runs: the last normal install`. If not, change a line and press Run again. To remove KLoad, delete its line from `build.gradle` and the `kload.keys` file, then do a normal install. [Details](docs/remove.md).

</details>

## How it stays safe

- **Signed.** The robot only runs code from a laptop on the list inside its installed app.
- **Stops the OpMode first.** A push during an OpMode stops it the way STOP on the Driver Station does, so the motors are off before the app restarts. Keep clear of the robot when you push. A push that is refused stops nothing, and one that is given up never starts later.
- **Clean start.** The robot app restarts to start new code, so no old thread, static value or class is left, like after a normal install.
- **On trial.** New code counts as good only after the app stayed up for 10 seconds. If the app crashes before that, no team code runs until you push again or do a normal install.
- **Honest.** The command says it worked only when the robot said so, for exactly the code you sent.

| What was checked, on a laptop | How |
| --- | --- |
| In a small model, the design survives power cuts, cut-off uploads and several laptops at once | Model checked in TLA+: 806,822 states, and 2,574,134 with a normal install in between. The much larger model has not been run since the last redesign |
| The Java does the same | A power cut at every storage step, 4,248 of them, and every cut-off and flipped bit of an upload |
| The command said nothing false in these tests | The link broken at each of its first 9 calls, in 3 ways, with the answer compared to what runs |
| It works on real Android 7.1 | A real 1,377 class team app in an Android emulator: good pushes, broken code, a crash, pushes during INIT, a running OpMode and one that ignores STOP, and 4 power cuts. Not a Control Hub, and no motors or servos |
| The tests can fail | 37 broken versions of the Java, all caught. The broken versions of the model have not been run since the last redesign |

Exact numbers, limits and how to run each one are in [the details](docs/DETAILS.md). [Why it works this way](docs/why.md) has the research behind it, and where it differs from common practice.

## What it can and can't send

| Sent in seconds | Needs a normal install |
| --- | --- |
| Java and Kotlin in `org.firstinspires.ftc.teamcode`: OpModes, subsystems, constants | Libraries, assets, `res`, the manifest, `FtcRobotController`, hardware drivers, classes with methods the SDK calls by itself (such as `@OnCreate`), and every team class those two use |

You don't have to remember this. KLoad compares fingerprints, refuses, and tells you to do a normal install. [The full list](docs/DETAILS.md#what-it-reloads).

**How fast?** A whole send took 3.3 seconds on a laptop with a small sample app and a pretend robot (the middle of 5 sends). That was before pushes began to restart the robot app, so it is longer now. The restart, real Wi-Fi and a real hub add time we haven't measured. The command ends when the robot runs the new code. The robot watches it for 10 more seconds. Add `-Pkload.confirm=true` to wait for that too.

## What it won't protect you from

- **The trial does not run your OpModes.** Code that drives wrong or throws inside an OpMode is kept.
- Anyone who can use `adb` on the robot's Wi-Fi can still install a whole app. Change the Wi-Fi password.
- Each push restarts the robot app, so the Driver Station loses it for a few seconds. How long on a real hub is not measured.

## Contributing

The most useful thing you can do is [try it on a robot and tell us](https://github.com/DarrenChan99/KLoad/issues/new?template=first-run.yml). To change the code, read [CONTRIBUTING.md](CONTRIBUTING.md). Found a way to run code that isn't signed? [Report it privately](SECURITY.md).

| Folder | What's in it |
| --- | --- |
| `core/` | The part that decides which code runs. Plain Java 8, no libraries |
| `cli/` | The laptop side: packs, signs, sends and listens |
| `android/` | Hooks into the FTC app |
| `formal/` | The TLA+ model |
| `try/` | The page with the pretend robot |

Works well with [KDash](https://github.com/DarrenChan99/KDash), live graphs and tuning in your browser.

---

<p align="center">
  Made by FTC team 23346, Kalipso.<br>
  <sub>Not affiliated with <i>FIRST</i>, REV Robotics or Dairy Foundation.</sub>
</p>
