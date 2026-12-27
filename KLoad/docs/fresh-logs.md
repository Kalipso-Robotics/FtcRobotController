# Logs for AI agents

An agent that reads a log of older code suggests a fix for a bug you no longer have. `kloadFreshLogs` helps prevent that. **Your robot code does not change.**

**After a push, run the OpMode, stop it, then:**

```bash
./gradlew kloadFreshLogs
```

It asks the robot what it runs, compares that with the code on this laptop, and fetches only the logs that the running code wrote.

| You see | It means |
| --- | --- |
| `KLOAD: LOGS ARE CURRENT` | The logs are from the code on this laptop. Use the folder it names |
| `KLOAD: DO NOT USE THESE LOGS` | The code on this laptop is not what the robot runs. It lists the files. Push, run the OpMode, fetch again |
| `KLOAD: LOGS NOT CONFIRMED` | It can't tell. Do not use them |

Only the first one lets the build succeed. Each run makes a new folder, `kload-logs/fresh-<time>-<push>/`, with:

- `VERDICT.txt`: the result, at the moment of fetching. After another edit it is out of date, so fetch again.
- `logcat.txt`: everything the robot app logged since it last started, as far as the robot still has it.
- The files in `RobotLogs` that did not exist before the push. A file that older code started is not used, and named in the result.

## Paste this into your agent's instructions

This goes in `CLAUDE.md`, `AGENTS.md` or a debugging skill:

```markdown
Before you use any robot log, run `./gradlew kloadFreshLogs`.
- Only if it prints `KLOAD: LOGS ARE CURRENT`, use the logs, and only those in the folder it names.
- Otherwise do not suggest a fix from logs. Say what it printed and what the person must do.
- Run it again after every push and every edit. Never use an older `fresh-` folder or `robot-logs/` as proof of what the code does now.
- Never push code or start an OpMode yourself.
```

## Limits

- It fetches logcat and the files directly in `/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs`. It skips subfolders and files saved anywhere else.
- Give each run its own file name, for example with the time in it. A file that every run adds to is only used if the current code made it.
- If the app restarted since the push, the result says so. An earlier crash is then not in `logcat.txt`.
- On a real hub, wait about 10 s after the OpMode stops. Android 7 can show an old file size for some seconds.
- After a normal install, or a push from an older K Load, it fetches only `logcat.txt`. It can't tell which other files are new.
- Files written before the push said `SUCCESS` count as old.
- Any edit makes the logs old, even one in a file that OpMode never uses.
- A current log can still be misread. This only shows which code wrote it.

---

Tested on: A laptop with a pretend robot. Never Android, never a Control Hub.
