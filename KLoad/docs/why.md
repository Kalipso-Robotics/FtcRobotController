# Why KLoad works this way

KLoad has **never run on a real Control Hub**. These sources support the ideas. They don't prove that KLoad works on your robot.

## It restarts the robot app

Java can't fully remove old code while something still uses it, and an old thread is enough. [Java's rules](https://docs.oracle.com/javase/specs/jls/se8/html/jls-12.html) also say a class can't be reloaded without side effects. A restart clears old threads and static values.

Android Studio can swap some code live, but [only on Android 8 or newer](https://developer.android.com/studio/run). The Control Hub has Android 7.1.

**The cost:** the Driver Station loses the robot app for a few seconds, and values in memory are lost.

## It never writes over the only copy

KLoad saves new code in a new file, makes sure it is on the disk, then switches to it with a rename. During a rename, the name always points to [the old file or the new one](https://pubs.opengroup.org/onlinepubs/9699919799/functions/rename.html). KLoad also [syncs the folder](https://man7.org/linux/man-pages/man2/fsync.2.html), so the new name survives a power cut.

[File systems behave differently](https://www.usenix.org/system/files/conference/osdi14/osdi14-paper-pillai.pdf) when power fails, so this still needs a test on a real hub.

## New code gets a trial

The app must stay up for 10 seconds. Android also waits for a new system to [prove that it starts](https://source.android.com/docs/core/ota/ab).

Ten seconds is our choice, not a number from research. The trial **does not run your OpModes**. It means "the app started", not "the robot drives correctly".

## If new code fails, no team code runs

**This is not what most update systems do.** Android goes back to the old version, and [Google's advice](https://sre.google/workbook/canarying-releases/) is to roll back a bad release.

We stop instead because:

- A person is next to the robot and can push again.
- If old code ran quietly, you could test it and think it was your new code.
- [Failing right away, where you can see it](https://martinfowler.com/ieeeSoftware/failFast.pdf), makes bugs easier to find.

**The cost:** one bad push leaves you with no OpModes, even if the last code worked. Don't push just before a match. If you must, leave time for a normal install.

## Only your laptops can send code

Each push is signed, and its build number must be higher than the last one. [The Update Framework](https://theupdateframework.github.io/specification/latest/) and [Android](https://source.android.com/docs/security/features/verifiedboot/verified-boot) also refuse older versions.

KLoad is simpler than both. Its keys don't expire, and the number is in a normal file. Anyone who can use `adb` can still install a whole app, so change the Wi-Fi password.

## How we checked it

- **A model of the design.** [Amazon found serious bugs this way](https://lamport.azurewebsites.net/tla/formal-methods-amazon.pdf). A model checks the plan, not the Java.
- **A pretend power cut at every storage step.** [Research tools](https://www.usenix.org/system/files/osdi18-mohan.pdf) found real bugs with small crash tests. Ours use a pretend disk.
- **Breaking the code on purpose** to see if a test notices. This [goes with finding real bugs](https://homes.cs.washington.edu/~rjust/publ/mutants_real_faults_fse_2014.pdf), but misses some kinds.

## Logs belong to one version

A log from old code can send you after a bug you already fixed. Big software teams [record the version](https://opentelemetry.io/docs/specs/semconv/resource/service/) with their data. [`kloadFreshLogs`](fresh-logs.md) says whether the logs came from the code on your laptop.

## Should you use Sloth instead?

[Sloth](https://github.com/Dairy-Foundation/Sloth) had this idea first. It says uploads usually take less than a second. It doesn't restart the app, accepts a push while an OpMode runs, and works with more tools.

KLoad is slower. In return it checks who sent the code, waits for the whole file, and says `SUCCESS` only after the robot confirms that exact code. Choose Sloth for speed. Try KLoad if those checks matter more to you, first on blocks with a person beside the robot.
