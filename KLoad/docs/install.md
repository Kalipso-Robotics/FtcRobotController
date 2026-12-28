# Install K Load

One line in Gradle and one normal install.

> [!IMPORTANT]
> K Load is barely tested on a hub. Read [what it can do](README.md), then do the [first run](first-time.md) with the robot on blocks.

**Moving from Sloth?** Do [this](#moving-from-sloth) first. **Want an agent to do it?** Give it [this text](agent-install.md).

Tested with FTC SDK 11.0.0 and Gradle 8.9 and 8.13. Other versions may not work.

## 1. Get KLoad

**In your robot project's folder (the one with gradlew)**

```bash
git clone https://github.com/DarrenChan99/KLoad
```

Then add the line `KLoad/` to your project's `.gitignore`. Every laptop that builds the app needs this clone.

**Check your copy is new enough**

```bash
ls KLoad/docs/fresh-logs.md
```

**If it says "No such file", stop here.** That older K Load goes back to older code after a failed push.

## 2. Add it to Gradle

**Bottom of TeamCode/build.gradle**

```groovy
apply from: '../KLoad/kload.gradle'
```

Change the path if you cloned KLoad somewhere else. Keep `org.gradle.configuration-cache` off in `gradle.properties`: with it on, even a normal build fails.

## 3. Do one normal install

Sync Gradle, then press Run in Android Studio. You need at least one OpMode in TeamCode before you can push. The build makes a key for this laptop and adds its public half to `TeamCode/src/main/assets/kload.keys`. You type nothing.

The key proves to the robot that code came from your team. The private half stays in `~/.kload`. Never share or commit it.

## 4. Commit the list

Commit `kload.keys` and the small `.gitattributes` file next to it. They hold only public halves.

Do the same on each new laptop: pull, press Run once, commit. From now on, `./gradlew kload` sends your code.

No Java in your terminal? Use [the button](#a-button-in-android-studio). On Windows, type `.\gradlew` in place of `./gradlew`.

## Moving from Sloth

Only one of the two can be installed. **Do this before step 2.** In `TeamCode/build.gradle`:

- Delete `classpath "dev.frozenmilk:Load:..."`. If nothing else is in the `buildscript` block, delete the block.
- Delete `apply plugin: 'dev.frozenmilk.sinister.sloth.load'`.
- Delete `dev.frozenmilk.sinister:Sloth`.
- If you use FTC Dashboard, change `com.acmerobotics.slothboard:dashboard` to `com.acmerobotics.dashboard:dashboard:0.5.1`, and add `maven { url = 'https://maven.brott.dev/' }` to `repositories`.

In Android Studio, open Run > Edit Configurations > TeamCode and remove `removeSlothRemote` from "Before launch". Delete the `deploySloth` button. If your code imports `dev.frozenmilk`, remove that too.

### Or keep both and switch

One line in `gradle.properties` then picks the hot loader. Do a normal install after each change.

**gradle.properties**

```properties
hotloader=kload
```

**TeamCode/build.gradle**

```groovy
// In buildscript { dependencies { ... } }
if (findProperty('hotloader') != 'kload') classpath "dev.frozenmilk:Load:0.2.4"

// After buildscript
def useKLoad = findProperty('hotloader') == 'kload'
if (!useKLoad && findProperty('hotloader') != 'sloth') throw new GradleException("gradle.properties needs hotloader=sloth or hotloader=kload")

// In place of the line that applies Sloth's plugin
if (!useKLoad) apply plugin: 'dev.frozenmilk.sinister.sloth.load'

// In dependencies { ... }, in place of Sloth and its dashboard
if (useKLoad) {
    implementation("com.acmerobotics.dashboard:dashboard:0.5.1")
} else {
    implementation("dev.frozenmilk.sinister:Sloth:0.2.4")
    implementation("com.acmerobotics.slothboard:dashboard:0.2.4+0.5.1")
}

// At the bottom
if (useKLoad) apply from: '../KLoad/kload.gradle'
```

If your Run button starts the task `removeSlothRemote` first, add `tasks.register('removeSlothRemote')` inside a last `if (useKLoad) { }`.

## A button in Android Studio

Run > Edit Configurations > + > Gradle. Name it `New KLoad`, pick your project, and type `:TeamCode:kload` under Run. Do the same with `:TeamCode:kloadStatus` to see which files are not on the robot yet, and with `:TeamCode:kloadFreshLogs` to fetch [logs of the running code only](fresh-logs.md).

## Next

[Workshop card](workshop.md), then [first time on a hub](first-time.md).

---

Tested on: The Gradle file built a small FTC app and a real project on a laptop. The app ran in an Android 7.1 emulator. Nothing was installed on a hub.
