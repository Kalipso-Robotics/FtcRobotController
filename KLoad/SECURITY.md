# Security

KLoad runs code on a robot, so this matters. **If you can make a robot run code that isn't signed by a laptop on its list, please don't open a public issue.** Use **Report a vulnerability** on this repository's [Security tab](https://github.com/DarrenChan99/KLoad/security).

Say what you did and what ran. A test like the ones in `cli/src/test` is ideal.

## What KLoad protects against

- Code that isn't signed by a laptop in `kload.keys` of the installed app.
- An upload that was cut off, changed on the way, or sent before the newest full install.

## What it doesn't

- Someone who can use `adb` on the robot. They can install a whole app without KLoad, so change the robot's Wi-Fi password.
- Someone who can read `~/.kload` on a trusted laptop. Shut that laptop out as the README describes.

If a private key was ever committed or shared, treat it as public: put `#` in front of its line, delete `~/.kload`, build again to get a new key, and do a full install.
