# Fault checklist

Ask each question at every place its input kind is read. Kinds:
- `camera`: Limelight, Arducam, vision results
- `pose`: OctoQuad, odometry, IMU, `SharedData` pose
- `digital`: beam break, limit switch
- `encoder`: motor velocity or position
- `servo`
- `motor`
- `timer`
- `state`: flags, state machines, `isDone`
- `config`: constants
- `any`

## Sensors
| id | kind | question |
|---|---|---|
| single-dropout | camera, digital, pose | Exactly one frame or read is missing or invalid. Does any decision change on that one sample? |
| persistent-missing | camera, pose | The input is gone for seconds (unplugged, looking away). Does anything wait forever, or act on the last value as if it were fresh? |
| stale-value | camera, pose, encoder | The same old value keeps being returned (frozen device, same timestamp). Is it treated as new? Does "alive" stay true? |
| spike-noise | camera, pose, encoder, digital | One outlier, or a bouncing digital edge. Is it filtered, debounced, or rate-limited? |
| wrong-id | camera | A tag or target from the other alliance, or the wrong one. Is the ID checked before use? |
| latency | camera, pose | The value describes the world 50–150 ms ago. Is it fused or compared against the current pose without compensation? |
| not-ready-at-init | any | The first reads are null, 0 or NaN before the device is ready. Is that guarded at init and on start? |

## State
| id | kind | question |
|---|---|---|
| single-sample-flip | state | Can one sample flip a mode that should need agreement (hysteresis, N-of-M)? |
| static-carries-over-runs | state, config | A `static` field set in one OpMode run still holds its value in the next (auto → TeleOp, or re-init). Is that intended? |
| auto-vs-teleop-defaults | state, config | A default that differs between auto and TeleOp (auto-rezero, an enable flag). Does the code assume one of them? |

## Actuators
| id | kind | question |
|---|---|---|
| servo-commanded-not-reached | servo | There is no feedback. Does the code treat the commanded position as reached (jam, slow move, out-of-range clamp)? |
| motor-stall | motor | The mechanism is blocked (stopper closed, wall). Is there a time or current limit? Does the code wait forever on velocity? |
| sign-direction | motor, servo, pose | Is a reversed direction, mirrored alliance or axis convention handled consistently at this read site? |

## Timing
| id | kind | question |
|---|---|---|
| loop-jitter | timer, any | The loop takes 30–80 ms instead of 10 (logging, vision). Do gains, dt or "N loops" assumptions break? |
| action-never-ends | state, timer | Can the done condition never become true (an overshoot that never passes, an exact `==` check)? What happens at the timeout? |
| timeout-path-differs | state, timer | When the timeout fires, does the next step get the state it assumes? |
| thread-race | any | Is it read on one thread and written on another (vision, odometry executor) without `synchronized` or volatile? Is a read-modify-write split? |
| loop-stall | any | Can the loop block (a sleep, a blocking I2C read, `while` inside the loop)? The suggested robot-side fix is a watchdog that logs `Thread.getAllStackTraces()` when a loop takes over 100 ms. |

## Environment
| id | kind | question |
|---|---|---|
| battery-sag | motor, encoder | At 12.0 V instead of 13.5 V, does a power-based (not velocity-based) setting still work? |
| collision-pod-lift | pose | An impact (wall, game element, push-in) makes an odometry pod skip or lift. x/y jump while heading stays fine. Is it detected? |

## Deployment and parity
| id | kind | question |
|---|---|---|
| stale-build | any | Is the code being read the code that ran? Check the gate. |
| hardware-map-name | any | Does the config name used here match the hardware map, and does the same name mean the same device in every OpMode? |
| test-vs-match-init | any | Does the test OpMode that "works" set up the same threads, defaults and modules as the match OpMode? |

## Evidence
| id | kind | question |
|---|---|---|
| test-blind-spot | any | Does the test or check that passed actually measure this quantity? For example, return-to-start can't see a scale error, and a forward-only check can't see strafe. |
| comment-contradicts-value | config | Does a constant's own comment record a different measured value, or a date or reason that disagrees with the code? |

Merge the entries from `docs/robot/hardware-faults.md` here at run time.
