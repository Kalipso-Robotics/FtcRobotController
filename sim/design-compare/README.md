# Design compare
Full 4-robot BIOBUZZ matches (30 s auto, 8 s transition, 120 s teleop) comparing robot designs. Same Hive/Flower/ball physics as `../physics`.

    npm install
    node check.mjs tip ; node check.mjs shots      # Hive tip weight and hit-rate checks
    node run.mjs main | official | sens            # score batches -> out/
    node run_detail.mjs detail | handling          # cycle-time batches -> out/
    node analyze.mjs ; node stats_detail.mjs       # tables

`match_detail.mjs` is `match.mjs` plus cycle recording and `myExtraCycleS`; keep the two in step.

Assumed, not measured: driver logic (not the team's auto code), 80% of 1.8 m/s top speed, aim scatter 1.6 deg / 1.5% speed, the same intake and
feed speed for both designs, 0.25 s between shots, no nectar jams. Nectar leaves 0.8% slower (Pollen shooter sim impulse model).
Fouls are counted, not subtracted. Flower ownership (nectar in a Flower) is not played by either design.
