# Let an agent install K Load

Open your coding agent **in your robot project** (the folder with `gradlew`) and paste everything below the line. The agent changes files and builds. You do everything that touches the robot.

---

# Task: install K Load in this FTC robot project

K Load sends team code to the robot without a full install, and tells logs of the current code from old ones. Set it up, prove that it builds, then hand over to me.

## Rules

- **Never touch the robot.** Do not run `kload`, `installDebug`, `deploySloth`, `kload.sh`, or any `adb` command that changes something. Never start an OpMode. I do those.
- Do not commit, push, switch branches, stash or reset.
- Do not edit any OpMode, subsystem or other team Java or Kotlin. This install needs none of that.
- Keep every change that is already in the working tree. Look at `git status` and `git diff` first.
- Never print, copy or commit anything from `~/.kload`. It holds a private key. Only `kload.keys` in the assets folder is public.
- Check before each step if it is done already. If it is, leave it and say so.
- If something is not as described here, stop and tell me. Do not improvise in Gradle files.

## Steps

1. **Look.** Confirm `gradlew` and `TeamCode/build.gradle` exist. Read `TeamCode/build.gradle`, `gradle.properties`, `.gitignore` and any `CLAUDE.md` or `AGENTS.md`. Note if Sloth is used (search for `frozenmilk`).
2. **Find K Load.** `KLoad/kload.gradle` must exist and `KLoad/docs/fresh-logs.md` too. `KLoad` may be a link to another folder: leave it so. If it is missing, or `KLoad/open-problems` exists, stop and ask me where the current copy is. Do not clone it yourself: the public copy may be older.
3. **Follow `KLoad/docs/install.md`** for the Gradle part.
   - No Sloth: add the one `apply from` line.
   - Sloth is used: take the section "Or keep both and switch", so I can go back. If a `hotloader` line exists already, the project has the switch. Check it against that section and change only what is missing.
   - `/KLoad` or `KLoad/` must be in `.gitignore`, and `org.gradle.configuration-cache` must not be on.
4. **Switch it on.** If the project has the switch, set `hotloader=kload` in `gradle.properties`.
5. **Prove it builds.** Run these one after the other and read the output. They send nothing.
   - `./gradlew :TeamCode:assembleDebug`
   - `./gradlew :TeamCode:tasks --group "K Load"`: it must list `kload`, `kloadStatus`, `kloadFreshLogs` and `kloadLog`.
   - Check that `TeamCode/src/main/assets/kload.keys` exists now and has a line for this laptop.
   - Check that the newest APK in `TeamCode/build/outputs/apk/debug` holds `assets/kload.libs`, `assets/kload.keys` and no class named `dev/frozenmilk`.
6. **Add the log rule.** Put this block at the end of `CLAUDE.md` (make the file if there is none, and keep all that is in it). If the project has a debugging skill, such as `.claude/skills/robot-debugging/SKILL.md`, add one line at the top of its evidence step: `First follow "Robot logs" in CLAUDE.md.`

   ```markdown
   ## Robot logs

   Before you use any robot log, run `./gradlew kloadFreshLogs`.
   - Only if it prints `KLOAD: LOGS ARE CURRENT`, use the logs, and only those in the folder it names.
   - Otherwise do not suggest a fix from logs. Say what it printed and what the person must do.
   - If the task does not exist, the project is not in K Load mode (`hotloader` in `gradle.properties`). Then nobody knows which code wrote a log. Say so.
   - Run it again after every push and every edit. Older `fresh-` folders and `robot-logs/` do not show what the code does now.
   - Never push code or start an OpMode yourself.
   ```
7. **Check yourself.** Read `git diff` once more. Every changed line must belong to a step above, and no team code may be changed.

## Your report

Keep it short:

- A table: step, done / was done already / stopped, and the proof (the output line or file).
- Every file you changed, and the one line that switches back.
- Anything that differed from this text.
- Then this list for me, word for word:

> **Robot on blocks, a person next to it, Driver Station in hand.**
> 1. Sync Gradle in Android Studio.
> 2. Connect to the robot and press **Run** once. This is a normal install.
> 3. Change some telemetry text and push with **New KLoad**, or `./gradlew kload`. Wait for `KLOAD: STARTED`. Keep clear: a push stops an OpMode that runs.
> 4. Start the OpMode, look for the new text, stop it.
> 5. Run `./gradlew kloadFreshLogs`. It must say `KLOAD: LOGS ARE CURRENT`.
> 6. Go on with `KLoad/docs/workshop.md`. Stop at the first surprise.
> 7. **For matches, use a normal install** until that list is done.
