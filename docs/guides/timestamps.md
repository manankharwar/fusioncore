# Timestamps: backward jumps, out-of-order input and clock disagreement

Every `update_*` call on `FusionCore` carries a `timestamp_seconds`. This page states what the filter does with it when the stamp is not simply "a little later than the last one": it goes backwards, sensors interleave out of order, two sensors disagree about the clock, or a stamp repeats. Everything here is read from `fusioncore_core/src/fusioncore.cpp` and pinned by `fusioncore_core/tests/test_clock_skew.cpp`.

---

## The filter clock

The filter keeps one clock, `last_timestamp_`. It is not wall time. It is the newest stamp that has moved the filter forward. `predict_to(t)` advances the state to `t` and sets the clock to `t`. Which stamps move it, and what happens to a stamp that is behind it, depends on the entry point (next sections).

Two settings bound the arithmetic:

| Setting | Default | Meaning |
|---|---|---|
| `max_measurement_delay` | 0.5 s | How far behind the filter clock a measurement may be and still be used. ROS parameter `max_measurement_delay`. |
| `min_dt`, `max_dt` | 1e-6 s, 1.0 s | Gate the size of one predict step. `FusionCoreConfig` fields only, not ROS parameters. |

`min_dt` and `max_dt` gate the **forward step** `dt = stamp - clock`:

- `dt < min_dt` (zero, negative, or a rounding-sized step): no predict, and the clock is **not** moved.
- `min_dt <= dt <= max_dt`: one predict of `dt`, clock set to the stamp.
- `dt > max_dt` (sensor dropout, startup lag): the filter predicts in `max_dt` chunks plus the remainder, so covariance grows with the real elapsed time, then sets the clock to the stamp. A 5 s gap is five 1 s predicts, not one 5 s step.

---

## A stamp that is behind the clock

What happens depends on which sensor sent it.

### IMU, IMU orientation, encoder, GNSS heading, magnetometer

These go through the skew guard (`reject_stale_from_skew`) before anything else. Let `behind = clock - stamp`.

| Case | Result |
|---|---|
| `behind <= max_measurement_delay` | Not guarded. `predict_to` is a no-op (negative `dt`), the clock stays, and the measurement is applied to the current state as if it were current. There is no retrodiction for these sensors. |
| `behind > max_measurement_delay`, and this sensor's own previous stamp is lower (or it has none yet) | **Rejected as stale.** The measurement is dropped and the sensor's stale counter is incremented (`imu_stale_reject_count`, `encoder_stale_reject_count`, ... in `/fusion/debug/filter_health`). The sensor is on a clock that lags the one driving the filter. The data may be perfect; the timestamps disagree. |
| `behind > max_measurement_delay`, and this sensor's own stamps also went backwards | Treated as a **real time-base reset** (bag replay restart, clock correction). `predict_to` re-bases the clock to the new stamp without a predict step, and the measurement is applied on the new base. Nothing is counted as stale. |

The re-base is what keeps a reset from freezing the filter: if the clock stayed in the future, every later predict would see a negative `dt` and be skipped while updates kept running, until the covariance lost positive-definiteness and the Cholesky factorization failed. That used to abort the process. It now survives.

The own-stream test matters because re-basing on a merely lagging sensor is wrong: the leading sensor's next message would integrate the whole offset window forward again, at its full rate. A 3 s offset at 50 Hz turned a 0.4 m/s robot into roughly 10 m/s of position divergence (issue #73).

### GNSS and VSLAM pose

These do not use the skew guard. If `clock - stamp > min_dt` they take the retrodiction path (`apply_delayed_measurement`):

- `behind <= max_measurement_delay`: the filter restores the closest earlier state snapshot, applies the measurement at its own time, and replays the buffered IMU samples forward to the present. This is how a 100-300 ms late GPS fix is fused at its true time. See [Handling delayed GPS measurements](delayed-gps-measurements.md).
- `behind > max_measurement_delay` (or no snapshot exists): the measurement is dropped. For GNSS the rejection reason is `DELAY_TOO_LARGE`; `update_gnss` and `update_pose` return `false`.

Neither re-bases the clock. After a real time-base reset, GNSS and pose measurements on the new base are dropped as too old until a sensor from the previous list moves the clock.

### ZUPT

`update_zupt` is triggered by another sensor's stamp. If that stamp lags the clock by more than `max_measurement_delay` it returns without doing anything (no counter) rather than let `predict_to` re-base the clock backwards.

### Ground constraint

`update_ground_constraint` does not use its timestamp for ordering. It forces one `min_dt` predict so process noise is injected before the update, and it deliberately leaves the clock alone: advancing it would make every following GNSS message look delayed.

---

## Out-of-order input across sensors

There is no requirement that sensors arrive in global timestamp order. The requirement is per message: its stamp must not be more than `max_measurement_delay` behind the clock.

- Within the window, IMU/encoder/heading/magnetometer messages are applied at the current state; GNSS and pose messages are retrodicted to their own time.
- Beyond the window, see the tables above: dropped as stale or `DELAY_TOO_LARGE`, or, if the sensor's own stream jumped back, a re-base.

Within one sensor, stamps should increase. A single sensor going backwards by less than `max_measurement_delay` is handled like any small lag. By more than that it is a re-base for the sensors in the first list and a drop for GNSS and pose.

---

## Two sensors that disagree about the clock

The common case is a separate IMU board with its own clock, or two machines without NTP. The sensor with the later stamps drives the filter clock. Every message from the other sensor then arrives behind the clock.

- If the offset is below `max_measurement_delay`, the lagging sensor is still fused, just at the wrong time. `SlightlyDelayedEncoderStillFuses` in `test_clock_skew.cpp` covers a 0.3 s lag.
- If it is above, the lagging sensor is rejected as stale on every message, and its counter climbs at roughly its publish rate. The leading sensor keeps fusing normally. `SkewedSensorPairDoesNotDiverge` reproduces issue #73 with the IMU 3 s ahead of the encoder: every encoder update is rejected, counted, and the position stays bounded.

Raising `max_measurement_delay` above the offset makes the filter accept the lagging sensor, at the price of a larger snapshot window and of fusing data stamped on a different clock. The better fix is to put both sensors on one time base, or let the filter measure the offset: see `time_offset.estimate_interval_s` in [Configuration](../configuration.md) and the stale-reject diagnosis in [Troubleshooting](../troubleshooting.md).

---

## A repeated timestamp

A stamp equal to the clock is not an error and is not deduplicated.

- `predict_to` sees `dt = 0 < min_dt` and does nothing, so no process noise is added.
- The update itself still runs. Two updates with the same stamp are two separate measurements; the second sees the covariance the first left behind.
- GNSS and pose with `stamp == clock` are not "delayed" (the test is `behind > min_dt`) and take the normal path.

`update_ground_constraint` exists partly for this case: it is usually called right after `update_encoder` at the same stamp, so it injects its own `min_dt` of process noise.

---

## Fixed IMU rate

With `imu_fixed_rate_hz > 0` the IMU advances the filter clock by exactly `1 / imu_fixed_rate_hz` per message instead of by the gap between stamps, so stamp jitter cannot reach the integrator. The skew guard still reads the raw stamp. The clock therefore stays on the nominal grid and drifts from real time at exactly the rate error; `imu_fixed_rate_mismatch` reports when the configured rate disagrees with the observed one.
