# Go back to a normal install

Press Run in Android Studio. To remove K Load, delete one line first.

## Drop the hot code

Press **Run** in Android Studio, even if nothing changed. A normal install replaces hot loaded code. Use Run, not Apply Changes.

Then restart the robot. **The hot code warning must not come back.** If it does, change a line and press Run again. Check your OpMode on blocks before you drive.

## A competition game

```
./gradlew competition
```

This installs the code on this laptop as an app without K Load. Nothing looks for pushes, and a push can't change what the robot runs. An older push can't come back, because the app has nothing that could load it. Press **Run** in Android Studio to practice again.

With K Dash in the project, the command also leaves out K Dash and FTC Dashboard and checks the finished app.

## Remove K Load

1. Delete this line from `TeamCode/build.gradle`.

**The line to delete**

```groovy
apply from: '../KLoad/kload.gradle'
```

2. Delete `TeamCode/src/main/assets/kload.keys`.
3. Do a normal install.

The private key in `~/.kload` can stay for next time, or be deleted.

---

Tested on: A laptop with stand-ins for Android. Whether a real hub behaves the same is not tested.
