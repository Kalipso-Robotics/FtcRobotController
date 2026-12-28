# When K Load doesn't work

Find what you see, then do what it says.

For what `./gradlew kload` printed, see [What each message means](messages.md). This page is for everything else.

## My change doesn't show on the robot

- Run `./gradlew kloadStatus`. It [says which files](messages.md#what-kloadstatus-says) are not on the robot yet.
- Did it say `KLOAD: STARTED` or `KLOAD: SUCCESS`? If not, [read the message](messages.md).
- Was the change outside team code? A library or asset needs a full install.
- Does a library look up your class by name? It may find the installed copy. [What to do](DETAILS.md#how-new-code-starts)
- Is it in a hardware driver, a class with a method such as `@OnCreate`, or a team class one of those uses? K Load refuses those. Do a normal install.

## The build says "K Load and Sloth both swap team code"

Remove Sloth. The steps are under [Install](install.md).

## The build warns "K Load will be off on the robot"

There is no `kload.keys` file. Builds make it by themselves, so read the K Load lines above the warning for the reason. To try again:

**Make a key**

```bash
./gradlew kloadSetup
```

Then do a normal install.

## Even a normal build fails

Check `gradle.properties` for `org.gradle.configuration-cache` and turn it off.

## "Unsupported class file major version"

Your Java is too new for your project's Gradle. Point `JAVA_HOME` at JDK 17.

## Deploys are off, or stored code never starts

Restart the robot. If the robot's storage can write files but not delete them, stored code may never start. This is a known weak spot.

---

Tested on: Messages were read from the code. Nothing was tried on a hub.
