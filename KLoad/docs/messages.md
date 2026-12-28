# What each message means

Every push ends in one block: `KLOAD: STARTED`, `SUCCESS`, `NOT SENT`, `PUSH FAILED` or `NOT CONFIRMED`. [The workshop card](workshop.md) has the short version.

> [!IMPORTANT]
> **Only `KLOAD: STARTED` or `KLOAD: SUCCESS` means the robot runs what you sent.** After `NOT CONFIRMED`, the new code may run. Look at the robot before you drive.

After `./gradlew kload`, any result other than `STARTED` or `SUCCESS` makes the build fail, and the build error repeats the reason.

## It worked

**`KLOAD: STARTED`** The robot runs exactly the code you sent, and said so itself. It still watches it for 10 seconds. If the app crashes in that time, no team code runs, the Driver Station lists `KLOAD PUSH FAILED`, and `./gradlew kloadStatus` says why.

**`KLOAD: SUCCESS`** The same, and it stayed up for those 10 seconds. You get this with `./gradlew kload -Pkload.confirm=true`, which waits for it. To always wait, put `kload.confirm=true` in `gradle.properties`.

**`Stopped "TeleOp Blue"`** in the block: that OpMode was active, in INIT or running, and the push stopped it.

The robot app restarts to start new code, so the Driver Station loses it for a few seconds. The command waits up to about 90 s. If it hears nothing new for 15 s, it starts the robot app once, if that isn't running.

## It is on the robot, but the app did not restart

**`Treat your new code as RUNNING. ... it was still waiting when the robot last answered.`** The robot stored the code, but its app did not restart.

Do: restart the robot. **The next Init may run the new code.** Check it on blocks.

## The robot said no

**`KLOAD: PUSH FAILED`** in the block, `PUSH FAILED. Your new code is not running. Robot says ...` in the build error and the log.

- `refused`: nothing changed. The code from before this push still runs.
- `failed`: the new code was tried and did not work. **No team code runs**, and the Driver Station lists `KLOAD PUSH FAILED` with the reason. Older code never takes its place.
- `replaced`: someone sent newer code.

| The reason says | Do |
| --- | --- |
| `the libraries changed since the last full install` | Do a normal install |
| `this robot does not trust this laptop yet` | Do a normal install from this laptop, then commit `kload.keys` |
| `could not write to storage`, `could not store` or `restart the robot first` | Restart the robot, then send again. After a restart the code may run |
| `two OpModes are called ...` | Give one of them another name and send again |
| `the app crashed: ...`, `it did not stay up after ... starts`, or a Java error | Your code broke the app or would not load. The reason names the file and line when it can. Fix it and send again |
| `"TeleOp Blue" did not stop in time` | The OpMode ignored STOP for 5 seconds. Stop it and send again. This push never starts later, and the code from before it still runs |
| `an OpMode was started at the same moment` | Send again. This push never starts later |
| `a newer deploy took its place` | Check the robot. Someone sent after you |
| Anything else | Send again |

## The laptop doesn't know

| Message | Do |
| --- | --- |
| `I lost contact with the robot, so I can't tell which code will run.` | **Check the robot before you drive** |
| `Your new code started, but the robot never said it was healthy.` | Check the robot |
| `Your new code started, but the robot is not finished starting, ...` | The robot app still waits for something, such as its Wi-Fi. Its screen says what |
| `The robot did not answer in 90 s. I took the upload back, so this code will not run.` | Check the connection and send again. Something you sent earlier may still be waiting |
| `adb stopped working, so I can't tell which code will run.` | **Check the robot before you drive** |
| `The upload failed. This code is not on the robot, ...` | Send again. Something you sent earlier may still be waiting |
| `The robot could not take the upload. This code will not run, ...` | Restart the robot, send again |

## Before anything was sent

The block says `PUSH FAILED` or `NOT CONFIRMED` here too, but nothing was sent. The robot has what it had before.

| Message | Do |
| --- | --- |
| `No robot is connected to adb.` | Plug in USB, or join its Wi-Fi and run `adb connect 192.168.43.1:5555` |
| `More than one device is connected` | Add `-Pkload.serial=` and the robot's id from the list |
| `K Load is not answering on this robot.` | Open the robot app. If it is open, do a normal install with K Load in it |
| `Something a hot load can't change is different ...` | If you just installed, wait for the app to start and send again. If not, do a normal install. It is a library, an asset, a hardware driver, a class with a method such as `@OnCreate`, a team class one of those uses, or code outside your package. The message names what changed if this laptop built the installed app |
| `... is outside org.firstinspires.ftc.teamcode but uses ...` | A class outside your package would go on using the installed copy of the class it uses. Move it into your package |
| `no signing key at ...` | [Make this laptop's key](install.md) |

## What `kloadStatus` says

`./gradlew kloadStatus` compares the code on the robot with the files on this laptop. It sends no code.

The first line is `Robot runs: the last normal install` or `Robot runs: K Load push ...`. `, which is still being checked` after it means the 10 seconds are not over.

| Message | Means |
| --- | --- |
| `UP TO DATE. The robot runs the code on this laptop.` | Nothing to send |
| `2 FILES NOT ON THE ROBOT YET:` (or `1 FILE`) | The list follows, with `changed`, `added` or `deleted` before each file. `deleted` means the robot has it and this laptop doesn't. Send your code |
| `NEEDS A NORMAL INSTALL. Something K Load can't send is different: a library, an asset, a hardware driver or code outside the hot package.` | Do a normal install |
| `ANOTHER PUSH IS WAITING on the robot...` | It starts at the next restart of the robot app. Keep clear |
| `PUSH FAILED. The robot runs no team code. ...` | The reason follows. Send working code or do a normal install |
| `An earlier push, ..., failed. The robot does not run it.` | An old failure. The first line says what runs now |

`CAN'T TELL.` means it doesn't know, and Gradle says the build failed. The reason follows:

| The reason says | Do |
| --- | --- |
| `K Load is not on this robot, or the robot can't be reached.` | Check the connection. If it is fine, do a normal install with K Load in it |
| `K Load did not answer. The robot app may be closed or still starting.` | Open the robot app, wait, try again |
| `The robot's status could not be read.` or `The robot stopped answering.` | Check the connection, try again |
| `Robot runs: .... There is no list of the files in it, so they can't be compared.` | Try again. If it stays, send your code or do a normal install |

## On the Driver Station

**`KLoad successfully ran`** pops up when newly sent code has passed its 10 second health check. It only does so at the first start of that code, and only when a Driver Station is connected.

**`KLOAD PUSH FAILED`** in the OpMode list means your last push did not work and no team code runs. Init it to read why. It stays there until a push works or you do a normal install. Blocks OpModes and those your code registers itself, such as tuning, are not listed then either. OpModes from libraries still are.

**`KLOAD IS OFF`** in the list means K Load did not start. The installed app runs, not your last push. Do a normal install.

**`KLoad stops ... to load new code`** pops up when a push stops an OpMode.

| Warning | Means |
| --- | --- |
| `K Load started hot loaded code in place of the installed app's.` | Code from a push was started, not the installed app's. It shows at every start of such code. A normal install replaces it |
| `PUSH FAILED. No team code runs. ...` | The reason follows. Pressing Init clears this warning, but `KLOAD PUSH FAILED` stays in the list |
| `K Load refused the last push, so the code from before it still runs. ...` | The reason follows |
| `K Load could not restart the app. Restart the robot to start the new code.` | The new code is stored and starts at the next restart |
| `Your OpMode ... is listed as ..., because one that is not in TeamCode has the same name` | A library, Blocks or OnBotJava has an OpMode with that name. **The plain name starts that one, not yours.** Give yours another name |
| `K Load cannot write to storage.` | No more sends until the robot restarts |
| `K Load's saved state was damaged` | No team code runs. Do a normal install and tell us |
| `K Load is off, so the installed app runs and not your last push. ...` | The reason follows |

## Read the whole story

Each send writes a file in `kload-logs/`, next to `gradlew`, and prints its path. It leaves out keys, passwords and your name as far as it can, but it has class names and errors from your code. Read it before you post it.

---

Tested on: The messages are copied from the code. Tested with a pretend robot.
