Robot code plan: see docs/biobuzz-robot-handoff.md

## Robot logs

Before you use any robot log, run `./gradlew kloadFreshLogs`.
- Only if it prints `KLOAD: LOGS ARE CURRENT`, use the logs, and only those in the folder it names.
- Otherwise do not suggest a fix from logs. Say what it printed and what the person must do.
- If the task does not exist, the project is not in K Load mode (`hotloader` in `gradle.properties`). Then nobody knows which code wrote a log. Say so.
- Run it again after every push and every edit. Older `fresh-` folders and `robot-logs/` do not show what the code does now.
- Never push code or start an OpMode yourself.
