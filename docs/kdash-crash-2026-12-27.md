# KDash 0.1.0 crashes the Robot Controller app (2026-12-27)

**Status:** 0.1.1 has fixes for both bugs below, but they are not confirmed on this Control Hub yet. It splits `PASS` into two simpler regexes, and an error in the log thread no longer closes the app. Don't use 0.1.0. The rest of this file describes 0.1.0.

## What happened

After a full install of the SDK 12.0 build at 14:07, the Robot Controller app started, ran for a few seconds, crashed and restarted, over and over. Crashes were about 18 seconds apart, and the hub's log held 12 of them by 14:09.

- Hub: Android 7.1.2
- App: SDK 12.0, `hotloader=kload`, KDash 0.1.0
- Crashing thread: `k-dash log`

## Why

There are two bugs in KDash. The first breaks its log view. The second turns that into an app crash.

### 1. The hub rejects one of KDash's regexes

KDash hides passwords before it shows log lines. The regex for that is `PASS`, in `Line.java:20`. Android 7.1.2 won't compile it:

```
java.util.regex.PatternSyntaxException: U_ILLEGAL_ARGUMENT_ERROR
(?i)((?:password|passphrase|passwd|passcode|psk|pre-?shared-?key)["']?\s*(?:value\s*)?(?:[:=]|\bis\b)\s*)\S.*?(?=,\s*["']?\w+["']?\s*[=:]|$)
    at org.ksuite.dash.Line.<clinit>(Line.java:20)
```

Android uses a different regex engine from the Java on a laptop, so a regex can work on one and fail on the other.

`PASS` is a static field, so when it fails, the whole `Line` class fails to load. Every later use of `Line` throws `NoClassDefFoundError`.

### 2. The error handler hits the same error

In `LogReader.run()`:

1. `follow()` reads a log line and calls `KDash.log()`, which creates a `Line`. That throws.
2. `run()` catches it.
3. `run()` then reports the problem by calling `KDash.log()` (line 47), which needs `Line` again.
4. That second error is outside the `try`, so nothing catches it. On Android, an uncaught error in any thread kills the app.

## What it was not

- **Not the robot code.** Nothing in `TeamCode/src` or `FtcRobotController/src` uses KDash.
- **Not the SDK 12.0 merge**, as far as the log shows. The error comes from KDash's own code and Android's regex engine.

## Get the robot running

The two KDash lines in `TeamCode/build.gradle` are not wrong. They are what puts KDash in the app, and KDash starts by itself, so leaving it out stops the crash.

1. Comment out line 22, `classpath 'org.ksuite:kdash:0.1.0'`, and line 27, `apply plugin: 'org.ksuite.dash'`.
2. Sync Gradle.
3. Run **TeamCode** (a full install). A K Load push can't do this, because it doesn't replace KDash's code.

FTC Dashboard is a separate dependency and stays in the build.

## Fix KDash

The source in `~/ksuite/dash` has the same `Line.java` as 0.1.0, so it needs these changes too:

1. Rewrite `PASS` so Android 7.1.2 accepts it, and check that it still hides passwords.
2. Make `LogReader.run()` survive a failure while it reports a problem. A dashboard should never be able to take down the robot app.
3. Compile all four regexes in `Line.java` on a Control Hub. `PASS` fails first, so the other three (`KEY`, `BARE`, `LOGIN`) haven't been tried there.
4. Release it as 0.1.1, put the two lines back with the new version, and do a full install.

## Not known yet

- Which part of `PASS` Android rejects. The error doesn't say.
- Whether anything else in KDash fails on the hub once this is fixed.

The log also has many `assertion failed` errors from KDash calling `RegisteredOpModes.getOpModes()`. They didn't cause these crashes, but they should be looked at. The likely reason is that KDash asks for the OpMode list before the SDK has finished building it.
