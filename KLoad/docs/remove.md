# Go back to a normal install

Press Run in Android Studio. To remove K Load, delete one line first.

## Drop the hot code

Press **Run** in Android Studio, even if nothing changed. A normal install replaces hot loaded code. Use Run, not Apply Changes.

Then restart the robot. **The hot code warning must not come back.** If it does, change a line and press Run again. Check your OpMode on blocks before you drive.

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
