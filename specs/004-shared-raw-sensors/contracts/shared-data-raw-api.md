# Contract: SharedData raw layer API

New public static members on `utilities/SharedData.java`. No existing member changes.

```java
// Readers: any thread. Never return null. Returned samples are immutable; hold them freely.
RawSensors.PodCounts     getPodCounts()
RawSensors.OctoImu       getOctoImu()
RawSensors.OctoLocalizer getOctoLocalizer()
RawSensors.HubImu        getHubImu()

// Writer: the odometry thread only (single-writer contract, documented, not enforced).
// Null → NullPointerException.
void setPodCounts(RawSensors.PodCounts s)
void setOctoImu(RawSensors.OctoImu s)
void setOctoLocalizer(RawSensors.OctoLocalizer s)
void setHubImu(RawSensors.HubImu s)

// All four slots → EMPTY. Safe any time. Not called by anything in this feature; the producer
// follow-up calls it first thing in OpModeUtilities.startOdometry, every time, before the executor starts.
void resetRawSensors()
```

## Consumer rules

1. **Same-instant board data:** read the slots you need and compare `seq`. If they differ, a publish happened in between, and the older sample of the slot that moved is already gone. So read all the slots you need again until their `seq` values match. (If you only need two of the three, only those two have to match.)
2. **Hub gyro against board data:** match on `tNanos`, never on `seq`.
3. **Validity:** check `valid` before using the facts. Invalid samples are published on purpose, so a consumer can count them.
4. **Conversions are yours:** counts → mm (`OctoConfig.COUNTS_PER_MM_*`), board frame → robot frame (`OctoConfig.toRobotFrame` convention: mirror y, negate heading). SharedData never converts.
5. **Sequence across a reset:** don't compare `seq` across `resetRawSensors()`.
