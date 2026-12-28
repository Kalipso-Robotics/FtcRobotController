# Changing KLoad

Bug reports, first runs on real robots and pull requests are all welcome.

KLoad is developed inside [K Suite](https://github.com/DarrenChan99/ksuite), and this repository is made from its `kload/` folder. Open your pull request here. We bring it over with your name on it, and it comes back with the next update.

## Check it

You need JDK 17 to 21, curl, unzip and python3. The first run downloads about 180 MB into `build/`.

```bash
./check.sh            # a few minutes
./check.sh --mutants  # breaks the Java on purpose, and the tests must notice
```

Set `ANDROID_HOME` and `GRADLE_HOME` (Gradle 8.13) to also build a small FTC app with `kload.gradle`.

## Rules

- **A power cut or a full disk never costs confirmed code.** A change to `core/` needs a test that cuts the power in the middle of it.
- **The command never says something it doesn't know.** `KLOAD: STARTED` and `KLOAD: SUCCESS` are only for when the robot said so.
- **`core/` and `android/` stay plain Java 8.** Control Hubs can run Android 7.
- **A fix comes with a test that failed before it.**
- **A number in the docs needs a source.** If nobody measured it, write "unknown".
