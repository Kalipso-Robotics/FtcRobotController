---
name: fix-deploy
description: Use when the FTC robot seems bricked after a deploy - Driver Station says "No voltage sensor", the Robot Controller app hangs or never reaches "Robot Status", a Sloth/deploySloth push got interrupted or stuck on the lock file, or a reboot or reinstall doesn't bring the robot back.
---

# Fix deploy (Sloth empty-jar brick)

## Overview
"No voltage sensor" after a deploy is almost never a voltage-sensor or hardware problem, and the voltage code (SharedData.refreshVoltage) is not the bug. It means the RC app never finished starting. The known cause: an interrupted Sloth push leaves a **0-byte `/sdcard/FIRST/dairy/sloth/loaded.jar`**. At boot, Sinister retries `DexFile(loaded.jar)` in an endless main-thread loop (`Failed to open DexFile ... loaded.jar, trying again...`), so the hardware map is never built. Rebooting can't clear it. `installDebug` doesn't either, because `removeSlothRemote` is disabled in `TeamCode/build.gradle`.

## Fix
Run from the repo root:

```bash
bash .claude/skills/fix-deploy/fix-deploy.sh          # diagnose, fix, verify
bash .claude/skills/fix-deploy/fix-deploy.sh --check  # diagnose only
bash .claude/skills/fix-deploy/fix-deploy.sh --force  # clear Sloth even if loaded.jar looks fine
```

The script connects adb, checks the Sloth folder and logcat for the retry loop, deletes `loaded.jar`, `to_load.jar` and `sloth.lock`, restarts the RC app, and confirms `Robot Status` appears.

## After it reports FIXED
- Tell the user the robot is running the **last full APK**, not the hot-loaded code. They need to redeploy.
- Don't edit Gradle. The permanent fix is deleting the `removeSlothRemote { enabled = false }` block in `TeamCode/build.gradle`. Flag it for Darren.

## If it reports something else
| Script output | Meaning / next step |
|---|---|
| `no adb device` | Hub offline. User must reconnect (robot Wi-Fi, `adb connect 192.168.43.1:5555`, or USB). Don't loop retrying. |
| `OK: no Sloth brick signature` | Not this bug. Pull logcat with a subagent (per CLAUDE.md) and look for a FATAL EXCEPTION or hub comms errors. |
| `no 'Robot Status' within 20 s` | A different startup crash. Pull logcat and investigate. |
