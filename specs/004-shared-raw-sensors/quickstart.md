# Quickstart: validating Shared Raw Sensors

Desk only. No robot is needed, because nothing writes the slots yet.

## 1. Compile

```
./gradlew :TeamCode:compileDebugJavaWithJavac -q
```

**Expected:** succeeds, with warnings only.

## 2. New unit tests

```
./gradlew :TeamCode:testDebugUnitTest --tests '*SharedDataRawSensorsTest'
```

**Expected:** all pass, covering:
- EMPTY defaults on all four slots (US1-1);
- a held sample unchanged after a newer publish (US1-2);
- all fields and classes final, i.e. immutability (US1-3, FR-003);
- the same `seq` across the three board slots for one read, advancing on the next (US2);
- reset returns all four to EMPTY (US3-1);
- a null setter throws.

## 3. Existing tests unchanged (SC-004)

```
./gradlew :TeamCode:testDebugUnitTest --tests '*.localization.*' --tests '*.utilities.*' --tests '*.test.octoquad.*'
```

**Expected:** all pass, with no test files edited. The `sim` package is deliberately not run.

## 4. Review checks

- `git diff --stat` shows only:
  - `RawSensors.java` (new);
  - the new test;
  - `SharedData.java` (additions only).

  No match-path file appears.
- `git diff SharedData.java` contains only added lines.
