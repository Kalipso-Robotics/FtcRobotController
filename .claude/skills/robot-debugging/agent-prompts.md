# Agent prompts

Fill in the `<...>` parts. Send the agents that can run in parallel in one message.

## Haiku: gate runner (`model: haiku`)
```
Run these read-only commands from the repo root and report the results. Give each adb command a 10 s timeout
(`timeout 10 adb ...`, or `gtimeout`; if neither exists, run it in the background and kill it after 10 s).
1. adb connect 192.168.43.1:5555 ; adb devices
2. adb shell dumpsys package com.qualcomm.ftcrobotcontroller | grep lastUpdateTime
3. Newest modification time under TeamCode/src/main (stat or ls -lt on the newest .java)
4. adb logcat -g
5. adb logcat -d -v time > <job tmp>/run-<timestamp>.log ; wc -l on it
6. grep that log for these OpMode class names: <names>. Report the first and last match with timestamps.
Reply with exactly one line:
adb: connected|offline | build: current|STALE (apk <t> < src <t>)|unknown | log buffer: <size>|unknown | opmode: <name>|unknown | log: <path>|none
Then any command errors, one line each. Don't interpret the results.
```

## Haiku: read-site searcher (`model: haiku`)
```
Input: <input name, e.g. "Limelight results / LLResult / getLatestObservations">. Scope files: <paths>.
Find every place in the scope (and any direct callers in TeamCode/src/main) that reads this input or a value derived
from it. For each one, return:
- file:line
- the enclosing method
- an excerpt of at most 15 lines around the read
List them only. Don't judge whether the code is correct.
```

## Haiku: log filter (`model: haiku`)
```
Log: <path>. Tags: <KLog_Tag1, KLog_Tag2>. Window: <time range or "all">.
Return the matching lines, at most 200, in time order. If there are more than 200, return the first 50, the last 50,
and 100 evenly spaced lines in between. State the total count. Don't interpret them.
```

## Sonnet: implementer (`model: sonnet`)
```
Repo: /Users/darren/Robotics/FtcRobotController. Do exactly this plan, nothing more:
Finding: <fault_id> at <file:line>. Input sequence: <sequence>. Expected: <x>. Actual: <y>.
Pure logic:
0. Run ./gradlew :TeamCode:testDebugUnitTest once first and record which tests already fail (some may fail before you start).
1. Write a JUnit test in TeamCode/src/test/java/... next to <nearest existing test>, using its style. Feed it the input sequence.
2. Run ./gradlew :TeamCode:testDebugUnitTest --tests <Test>. It must FAIL. Paste the failure.
3. Apply this fix: <fix spec>.
4. Run the full ./gradlew :TeamCode:testDebugUnitTest. Your new test passes, and no test fails that wasn't already failing in step 0. Paste both summaries.
Hardware (no unit test possible): add KLog.e("VIOLATION_<rule>", () -> "<values>") at <where>, triggered when <condition>.
Make sure it compiles.
Never: commit, edit Gradle, touch sim/, or change files the plan doesn't name.
Return: the files changed, the red output, the green output.
```

## Opus: tracer, full only (`model: opus`)
```
You are tracing one input family in an FTC robot codebase for real-world faults. Read-only.
Input family: <name>. Read sites: <ReadSite list>. Fault checklist: <rows that apply to this kind>.
For each read site and each fault, trace what the code actually does, following calls as far as needed.
Report only real misbehavior, as: fault_id | file:line | input sequence | expected | actual.
List every pair you checked and found fine, one line each.
```

## Opus: verifier, full only (`model: opus`)
```
Claim: "<fault_id> at <file:line> misbehaves." Code to read: <paths>. Read-only.
Try to make it happen: give a concrete input sequence (sensor values or frames over time), the expected behavior,
and what the code does instead, citing lines. If you can't build a sequence that misbehaves, reply
"cannot reproduce" and say why.
```
