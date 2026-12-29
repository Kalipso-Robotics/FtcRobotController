# Learn state space control with an FTC robot

A self-contained lesson pack for an AI tutor. The tutor does not need the robot code.

## For the tutor

**Learner:** an FTC robotics student who programs the robot. Knows kP, feedforward and odometry from using them. Knows a
state is a vector and the gains are a matrix. Once thought the state was the function's inputs, so check that early.

**Goal:** explain state space control to a judge without notes, and be able to help build the auto-fire idea in lesson 7.

**How to teach**
- One lesson at a time. Start each with a question, then explain, then give the practice question.
- Use plain words first, then the symbol, then a number from the robot.
- Do not assume matrix multiplication or derivatives. Ask, and teach the small part that is needed.
- Let the learner try before showing an answer. If wrong, give a hint, not the answer.
- Before moving on, have them explain the idea back in one or two sentences.
- Start every session with two quick questions from earlier lessons.
- Keep facts honest: auto-fire is an idea, not a working feature.

**Symbols**

| Symbol | Meaning | Flywheel |
|---|---|---|
| x | state: what is true now | wheel speed, extra drag |
| u | input: what we command | motor power, 0 to 1 |
| y | measurement: what sensors read | encoder speed |
| r | target | target speed |
| A | how the state changes on its own | friction slows the wheel |
| B | how the input changes the state | power speeds it up |
| C | which parts of the state the sensors see | speed yes, drag no |
| K | controller gains: how hard to react to error | like kP |
| L | estimator gain: how much to trust a sensor | Kalman gain |

**Flywheel numbers used below** (rounded, from the robot's settings):
kV = 0.01124, kS = 0.1386, kA = 0.0057, kP = 0.2133. Speed is in RPS (turns per second).
These come from tuning. On the real robot, top speed at full power has been 53 to 63 RPS, lower than these numbers predict
(77). That gap is a good discussion topic in lesson 3.

---

## Lesson 1. State and input

**Idea:** the state is the smallest set of numbers that, with the inputs, lets you predict what happens next.
The input is what you command. They are different things.

- A thrown ball: position alone is not enough. You also need its velocity.
- Flywheel: state = [speed, drag]. Input = motor power.
- Battery voltage is not a state here. We treat it as a known outside condition.

**Practice:** a robot drives in a straight line. What is its state, and what is its input?
**Answer:** state = [position, velocity]. Input = motor power or voltage.

## Lesson 2. The model: A and B

**Idea:** the model says how fast the state changes.

```
change in x = A·x + B·u
```

For the flywheel, start from the feedforward rule `u = kS + kV·speed + kA·acceleration` and solve for acceleration:

```
acceleration = (u - kS - kV·speed) / kA
             = -1.97·speed + 175·(u - 0.1386)
               ^ A             ^ B
```

A is negative, so the wheel slows on its own. kS is a constant, so it does not fit in A or B. We subtract it from u.

**Practice:** what would a positive A mean here?
**Answer:** the wheel would speed up by itself, faster and faster. That is unstable.

## Lesson 3. Predict the future

**Idea:** take the state, add its change, repeat in small steps.

At 50 RPS with full power (u = 1):

```
acceleration = (1 - 0.1386 - 0.01124·50) / 0.0057 = about 52.6 RPS per second
```

| Method, 0.1 s ahead | Predicted speed |
|---|---|
| One big step | 55.3 |
| Five 0.02 s steps | 54.9 |
| Exact | 54.8 |

Small steps do better because acceleration drops as the wheel speeds up.

**Practice:** at 30 RPS and full power, what is the acceleration, and the speed after one 0.1 s step?
**Answer:** about 92 RPS per second, so about 39.2 RPS. The exact answer is 38.3.

**Discuss:** the model says the top speed is 77 RPS, but the robot reached 53 to 63. What could cause that?
Good answers: low battery, extra drag, constants that do not fit this wheel. So test a model before trusting it.

## Lesson 4. The controller: K

**Idea:** the gain K turns error into a correction.

```
u = feedforward + K·(r - x)
```

- Feedforward is the power needed to hold the target. At 50 RPS: 0.1386 + 0.01124·50 = about 0.70.
- With one state and one input, K is one number, and here that is kP.
- With position and velocity: `u = [k1 k2]·[position error, velocity error]`. That is PD control: k1 is kP, k2 is kD.
- K has one row per input and one column per state.

**LQR** calculates K for you. You say how much you dislike error and how much you dislike using power. It balances them.

**The limit that matters:** power cannot go above 1. At 50 RPS only 0.30 is left, and 0.30 / 0.2133 = about 1.4 RPS.
So once the wheel is more than 1.4 RPS low, the motor is already at full power and a bigger K does nothing.

**Practice:** a robot has 4 motors and 6 states. What size is K?
**Answer:** 4 rows by 6 columns.

## Lesson 5. The estimator: Kalman filter

**Idea:** guess with the model, look at the sensor, then move the guess part of the way toward the sensor.

```
new estimate = guess + L·(measurement - guess)
L = guess variance / (guess variance + sensor variance)        (variance = error size squared)
```

Example: odometry says 1000 mm, off by about 100. The camera says 1100 mm, off by about 50.

```
L = 100² / (100² + 50²) = 0.8        estimate = 1000 + 0.8·100 = 1080 mm, off by about 45
```

The blend is better than either one alone. This assumes the errors are random. A camera that is always 50 mm off to one
side stays wrong, however much you blend.

**It can also find things no sensor measures.** If the wheel is slower than the model says, the filter raises its drag
estimate. That is why drag can be a state.

**Practice:** odometry says 2000 mm, off by 30. The camera says 2050 mm, off by 60. What is the estimate?
**Answer:** L = 900 / (900 + 3600) = 0.2, so 2010 mm, off by about 27. This time odometry is trusted more.

## Lesson 6. Shooting while moving

**Idea:** the ball keeps the robot's speed, so aim beside the goal to cancel it.

```
aim point = goal - robot velocity · flight time
```

Example: the goal is 1500 mm straight ahead, the robot strafes right at 1000 mm/s, and the ball flies for 0.5 s.
Aim 500 mm left of the goal, which is about 18° left.

**Delay matters too.** The turret and feed take time, so predict the pose when the ball leaves:

```
position later = position + velocity · delay
heading later  = heading + turn rate · delay
```

**Practice:** the robot strafes without turning. Does the turn-rate part help?
**Answer:** no, the turn rate is 0. The velocity part still helps. At 1 m/s and 1.5 m away, the direction to the goal
changes about 38° per second, so a 50 ms delay is about 2° of aim.

## Lesson 7. Auto-fire: putting it together

**Status: an idea, not built.**

```
sensors -> estimate state -> predict each of 4 shots -> miss small enough? -> fire
                 ^                                            | no
                 +--------------------------------------------+
```

State: position (x, y), heading, velocity (vx, vy), turn rate, turret angle, wheel speed, wheel drag.

Fire only if the **worst** of the four predicted misses is inside the limit. Driving, turning and wheel errors all end up in
that one number, so there are no separate speed limits.

This uses the model (A and B) and the estimator (L). The fire decision does not use K. K is still used by the
controllers that hold wheel speed and drive.

**What could make it wrong**
- The turret has no sensor and can stop about 5° off. At 1.5 m that is about 130 mm.
- Flight times and the ball's exit delay must be measured.
- Position drifts, so the camera has to correct it.

**Practice:** why check all four balls, not just the first?
**Answer:** the robot keeps moving and the wheel slows during the volley. At 1 m/s, a 0.5 s volley covers 0.5 m.

**Practice:** how would you prove it works before letting it fire?
**Answer:** log what it would have done while a person shoots, then compare predicted and real misses on new runs.

---

## Common mix-ups

| Mix-up | Correct |
|---|---|
| The state is the input | State is what is true now. Input is what we command |
| A, B and K are all gains | A and B describe the robot. K is our choice |
| K and the Kalman gain are the same | K corrects the robot. L corrects our estimate |
| State space beats PID every time | For one simple motor they can be nearly the same. It helps most with several linked states, hidden states and prediction |
| A better controller fixes the shot dip | The motor is already at full power |
| A Kalman filter removes all error | It reduces random error, not a constant offset |

## Final check

The learner is done when they can do these without notes:
1. Explain state, input, A, B, K and L in one sentence each.
2. Predict the wheel speed 0.02 s ahead from 40 RPS at full power. *(Acceleration about 72, so about 41.4 RPS.)*
3. Blend two sensors with different errors by hand.
4. Say why a higher kP does not fix the shot dip.
5. Draw the auto-fire loop, and name one thing that could make its prediction wrong.
6. Give a judge a 30-second explanation, including what is not built yet.

**One-line version:** the state is what the robot is doing, the model predicts what happens next, and the gains decide
how hard we correct it.
