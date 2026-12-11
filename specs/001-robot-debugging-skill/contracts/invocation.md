# Contract: skill invocation

```
/robot-debugging audit <scope>            # lite: diff (default), file path(s), or OpMode class
/robot-debugging debug "<symptom>"        # lite: evidence gate first
/robot-debugging full audit|debug ...     # forces full; otherwise full happens only by escalation
```

- With no scope, `audit` uses the uncommitted diff plus the last commit's files (`git diff HEAD~1 --name-only` together with `git status`).
- The skill also triggers on a description match: "debug the robot", "why did auto ...", "audit this before I deploy", and robot run logs.
- **Side effects allowed:**
  - edits under `TeamCode/src/main` and `TeamCode/src/test`;
  - `docs/robot/*.md`;
  - logs in `$CLAUDE_JOB_DIR/tmp` (or the session temp directory).
- **Side effects not allowed:**
  - git commit, push or branch;
  - Gradle files;
  - `sim/`;
  - powered robot motion started by the agent.

  The skill never starts an OpMode. Darren runs OpModes.
