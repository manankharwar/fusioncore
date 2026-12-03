#pragma once
#include "fusioncore/ukf.hpp"
#include "fusioncore/time_offset.hpp"
#include "fusioncore/state.hpp"
#include "fusioncore/motion_model.hpp"
#include "fusioncore/sensors/imu.hpp"
#include "fusioncore/sensors/encoder.hpp"
#include "fusioncore/sensors/gnss.hpp"
#include "fusioncore/sensors/vslam.hpp"
#include "fusioncore/sensors/magnetometer.hpp"
#include <chrono>
#include <optional>
#include <string>
#include <deque>
#include <functional>
#include <array>

namespace fusioncore {

struct FusionCoreConfig {
  UKFParams              ukf;
  sensors::ImuParams     imu;
  sensors::EncoderParams encoder;
  sensors::GnssParams    gnss;
  sensors::VslamParams   vslam;
  sensors::MagParams     mag;
  double min_dt = 1e-6;
  double max_dt = 1.0;

  // How long without a sensor update before that sensor is marked STALE (seconds)
  double stale_timeout = 1.0;

  // Minimum distance robot must travel (meters) before heading is considered
  // geometrically observable from GPS track alone.
  double heading_observable_distance = 5.0;

  // GPS track heading fusion: fuses the GPS displacement bearing as a yaw
  // pseudo-measurement whenever the robot has moved at least min_dist meters
  // since the last heading fusion. This is the same mechanism navsat_transform
  // uses internally and directly corrects heading from GPS geometry without
  // relying on gyro bias estimation.
  // max_sigma: skip fusion if position_noise / displacement > this (rad).
  // 0.4 rad (23 deg) is a reasonable ceiling; tighter GPS gives automatic improvement.
  bool   gps_track_heading_enabled  = true;
  double gps_track_heading_min_dist = 5.0;   // meters
  double gps_track_heading_max_sigma = 0.4;  // radians
  // Warn when the heading actually in use disagrees with the GPS track bearing
  // by more than this many degrees, sustained over several straight segments.
  //
  // When an absolute heading source is present (dual antenna, magnetometer, or
  // a 9-axis IMU's orientation) track heading correctly stands down: that source
  // outranks it. Standing down SILENTLY is the problem. The track bearing is an
  // independent measurement of where the robot actually went, so it is the one
  // thing that can catch an absolute source which is confidently wrong, and the
  // filter is already computing it.
  //
  // Issue #73, measured from a user's own log: a magnetometer heading 23 deg off
  // true drove an entire waypoint mission into a dogleg on every leg. FusionCore
  // reproduced that heading faithfully (within 1.6 deg of the IMU it was handed),
  // its own position track disagreed with its own published yaw by a median 23.5
  // deg across 20 straight segments, and nothing anywhere said so. The user found
  // it by exporting a spreadsheet.
  //
  // This only ever warns. It does not override a heading source the config chose.
  // 0 = disabled.
  double gps_track_heading_cross_check_deg = 15.0;

  // Motion quality thresholds for GPS track heading observability.
  // A GPS displacement step only counts toward heading_observable_distance when:
  //   - robot speed >= min_speed (filters GPS jitter and standstill noise)
  //   - yaw rate <= max_yaw_rate (during fast turns the bearing changes too quickly
  //     to give a reliable heading measurement)
  // Increase min_speed on high-vibration platforms. Decrease max_yaw_rate if heading
  // is being incorrectly validated during tight turns (parking lot maneuvers).
  double gps_track_heading_min_speed    = 0.2;   // m/s
  double gps_track_heading_max_yaw_rate = 0.3;   // rad/s (~17 deg/s)

  // Discard the bearing window on the ANGLE TURNED across it, in degrees,
  // instead of on an instantaneous yaw-rate sample. 0.0 keeps the rate check
  // above and is the default, so nothing changes until this is set.
  //
  // Why it exists (#144). max_yaw_rate is tested against one sample, so a single
  // 20 ms jolt off a stone discards the whole accumulated baseline. Measured over
  // five rover bags on ordinary grass: the rate gate latched 791-887 times per run
  // and the baseline never got past 8.8-11.9 m against the 25 m that fusion needs,
  // so ZERO bearings were ever fused. The excursions were not noise and not
  // corners: median duration one sample, median NET angle 0.43-0.52 degrees,
  // 93-100% under 2 degrees, and zero excursions while parked. Meanwhile the four
  // scripted 90 degree corners were driven at 0.09 rad/s achieved, under the 0.3
  // threshold, so the gate caught none of the turns it exists for.
  //
  // At 5.0 degrees the same five bags reach 26.7-29.9 m and clear 25 m on every
  // one, latching 103-110 times instead of 791-887. Raising max_yaw_rate instead
  // was tried across four bags and rejected: it lets a bearing span a real turn,
  // which injects a wrong heading.
  //
  // The angle is integrated from the RAW GYRO. The other three sources were each
  // tried and each fails: the yaw ESTIMATE swings 122 degrees on a 1.03 degree
  // truth and sometimes reverses sign because the quaternion covariance is
  // unbounded; the filter's WZ state accumulates its own noise and bias, so six
  // seconds of driving straight trips the gate; and wheel encoders over-report
  // rotation under slip, 129 degrees out on one of the five bags. Integrating the
  // raw gyro therefore needs IMU samples: on a platform with no gyro, leave this
  // at 0.0 and keep the rate check.
  double gps_track_heading_max_window_turn_deg = 0.0;  // degrees, 0 = use max_yaw_rate

  // GNSS rotation heading bootstrap (RTK only in practice).
  //
  // When the antenna sits off base_link, rotating the robot sweeps the antenna
  // along an arc. The observed GNSS displacement, the relative yaw over the same
  // window and the known lever arm give absolute heading without the robot having
  // to drive in a straight line, which is what gps_track_heading needs.
  //
  // This is an RTK-grade feature and the noise model enforces that on its own
  // rather than through a flag: passing max_sigma at min_arc_baseline requires the
  // lateral sigma of the displacement between the two fixes to be under about
  // 10 cm, so roughly 7 cm per fix. Consumer GNSS at 2 to 5 m is far outside that
  // and the bootstrap simply never fires. Leaving it enabled costs nothing there.
  bool   gps_rotation_heading_enabled              = true;
  double gps_rotation_heading_min_yaw_delta        = 1.0;   // radians of rotation needed
  double gps_rotation_heading_min_arc_baseline     = 0.25;  // metres of predicted arc
  double gps_rotation_heading_max_base_translation = 0.20;  // metres the base may move
  double gps_rotation_heading_max_sigma            = 0.4;   // radians, reject above this
  double gps_rotation_heading_sigma_floor          = 0.05;  // radians, floor on the result
  double gps_rotation_heading_delta_yaw_sigma      = 0.03;  // radians, FLOOR on delta-yaw sigma
  double gps_rotation_heading_max_window_s         = 10.0;  // seconds, window lifetime
  // How many sigma the observed displacement length may differ from the length the
  // rotation model predicts before the window is discarded. The angle of a
  // displacement that is the wrong size carries no heading information.
  double gps_rotation_heading_max_len_residual_sigma = 3.0;

  // ---- how encoder yaw-rate error is modelled ----
  //
  // false (default): z_wz = WZ + B_EWZ, an additive bias.
  // true:            z_wz = (1 + B_EWZ) * WZ, a multiplicative scale.
  //
  // An encoder has no constant additive yaw-rate offset. Its errors are scale (track
  // width), speed-proportional (wheel radius) and slip. Modelling scale as a bias
  // creates a null direction in which the gyro bias can hide, measured at 77 deg of
  // yaw error in 10 s from a 20 deg/s gyro bias.
  //
  // The scale model removes it because a STRAIGHT DRIVE reads zero yaw rate whatever
  // the scale is, so every straight stretch is a known zero for WZ and the gyro's
  // reading there is its bias. No stop required.
  //
  // OFF BY DEFAULT until it is measured on real data. When on, B_EWZ is a
  // DIMENSIONLESS scale error, not a rad/s bias, and encoder_wz_scale_initial_sigma
  // applies instead of gyro_bias_initial_sigma.
  bool   encoder_yaw_scale_model = false;
  double encoder_wz_scale_initial_sigma = 0.30;   // dimensionless, 30%

    // Initial bias uncertainty is NOT filter config: it belongs to the State you hand
  // init(), as State::P. It lived here briefly and check_config_wiring.py was right
  // to reject it ("mapped to config.gyro_bias_initial_sigma, but never read by
  // fusioncore_core"): a config field the core ignores is a lie to a library user.
  //
  // The ROS wrapper exposes imu.gyro_bias_initial_sigma and friends and builds P from
  // them, which is a node-level concern the checker allows. A library user sets P
  // directly, which is the natural API and needs no parameter at all.
  //
  // Why it matters at all: the gyro measures rate + bias, so the two are not
  // separately observable and the filter divides a reading between them in proportion
  // to their covariances. Datasheet initial zero-rate offset is +/- 20 deg/s on an
  // MPU-6050 and +/- 5 dps on an ICM-20948, so a tight prior is tight-and-WRONG on an
  // uncalibrated driver: measured 103 deg of yaw error in 10 s against a loose
  // prior's 77. Neither is acceptable, which is the argument for measuring the bias
  // at boot rather than guessing it. See docs/observability.md.

  // ---- inter-sensor time offset ----
  //
  // The filter has always GUARDED against clock disagreement: reject_stale_from_skew
  // drops a measurement whose stamp lags the filter clock by more than
  // max_measurement_delay, and DELAY_TOO_LARGE counts it. Safe, and it throws the
  // data away. Nothing measured the offset so it could be corrected instead.
  //
  // It is measurable with no extra hardware, because the gyro's z rate and a
  // differential drive's encoder yaw rate are the same signal observed twice, so the
  // lag that maximises their agreement is the offset. See time_offset.hpp.
  //
  // Estimating is ON by default because it only reports. APPLYING is a separate,
  // manual decision: a filter that silently shifted a sensor stream would be very
  // hard to debug the first time it was wrong, and the behaviour being replaced here
  // was already too quiet.
  double time_offset_estimate_interval_s = 10.0;   // 0 disables the estimator
  // Added to every encoder timestamp before use. Set it from the reported estimate
  // once you believe it. Reported offset is what to ADD, so the sign matches.
  double encoder_time_offset = 0.0;                // seconds

  // Lever arm correction is only applied when heading uncertainty is below this threshold.
  // When heading_sigma exceeds this value (e.g. during prolonged turns with no GPS track
  // heading fusions firing), rotating the lever arm by an uncertain heading adds more
  // position error than it removes. Lever arm silently deactivates until heading tightens.
  // Rule of thumb: lever_arm_length_m * sin(threshold_rad) should be < GPS noise sigma.
  // Default 20 deg: disables lever arm during tight-turn sections where heading degrades,
  // leaves it active during straight/gentle-curve driving where it genuinely helps.
  double gnss_lever_arm_max_heading_sigma_deg = 20.0;

  // Delay compensation: state snapshot buffer
  // Mahalanobis outlier rejection
  // Rejects measurements that are statistically implausible.
  // Threshold is chi-squared percentile for the measurement dimension.
  // 99.9th percentile recommended: rejects GPS jumps, encoder spikes.
  bool   outlier_rejection       = true;
  double outlier_threshold_gnss  = 16.27;  // chi2(3, 0.999): 3D position
  double outlier_threshold_imu   = 15.09;  // chi2(6, 0.999): 6D IMU
  double outlier_threshold_enc   = 11.34;  // chi2(3, 0.999): 3D encoder
  double outlier_threshold_hdg   = 10.83;  // chi2(1, 0.999): 1D heading
  double outlier_threshold_vslam = 22.46;  // chi2(6, 0.999): 6D pose

  // Physical plausibility gate for GNSS position.
  // A fix cannot be farther from the filter's predicted position than the robot
  // could physically have moved or drifted since the last accepted fix:
  // dead-reckoning error is bounded by the distance traveled, which is bounded
  // by max_speed * dt. This rejects an adversarial outlier cluster arriving at a
  // GPS-blackout boundary, which a coast-relaxed chi2 gate would otherwise admit
  // (the chi2 covariance has been inflated to re-acquire, so a far outlier slips
  // through; chi2 alone cannot tell a 700 m outlier from a legitimate recovery
  // fix after a long gap, but physics can). An implausible fix is rejected and
  // does NOT count toward coast, so an outlier can never relax the gate.
  // Set to the platform's maximum plausible speed (m/s); a few times cruise
  // speed is safe. 0 = disabled (default, preserves prior behavior).
  double gnss_max_speed        = 0.0;
  // Fixed slack added to the max_speed * dt bound (m), covering prediction error
  // that is not explained by the receiver's own noise.
  double gnss_max_speed_margin = 5.0;
  // Multiples of the receiver's REPORTED horizontal sigma added to the bound.
  //
  // Without this the whole bound is absolute metres, and a fixed margin cannot
  // tell an impossible jump from ordinary noise unless it happens to sit well
  // outside the receiver's spread. Measured 2026-08-03 on a u-blox M9N: the
  // bound worked out to 7 m at 1 Hz while the receiver's own sigma was ~6 m, so
  // the gate sat inside the noise distribution and rejected 157 of 500 perfectly
  // good fixes, turning a 2.62 m loop closure into 7.27 m.
  //
  // Deliberately scaled by the RECEIVER's sigma and not by the filter's P. The
  // entire point of this gate is to catch an outlier cluster that a coast-relaxed
  // chi2 would admit, and chi2 is already the P-scaled test. Scaling this one by
  // P too would just be a second chi2 and would reopen the hole it exists to plug.
  double gnss_max_speed_sigma_k = 5.0;
  // Multiples of the FILTER's own position sigma added to the bound.
  //
  // The original design assumed dead-reckoning error is bounded by distance
  // travelled, so max_speed * gap covered both how far the robot could drive AND
  // how far the prediction could be wrong. That is false: a filter whose heading
  // has drifted goes sideways further than it went forward, and after a GPS
  // blackout the prediction error is the dominant term. Measured on NCLT
  // 2013-04-05, which has a 34 s outage at t+620 s: with the gate off the filter
  // drifts to 98 m during the outage and is back to 4.4 m a minute later, but
  // with the gate on at 3.0 the FIRST post-outage fix is rejected, the filter
  // keeps drifting, and by the time the bound would admit a fix the chi2 gate
  // refuses it. One rejection at the wrong moment locks GPS out permanently:
  // 4.4 m becomes 358 m and climbing.
  //
  // Earlier revisions of this comment argued the bound must NOT scale with P,
  // on the grounds that chi2 is already the P-scaled test and coast inflation
  // would reopen the hole this gate plugs. That reasoning was wrong. Coast only
  // inflates P after a genuine GPS GAP (the gap-gating in fede6e0), which is
  // exactly the situation where a wide bound is correct. A sustained spike with
  // no preceding gap never triggers coast, so P stays tight and the spike is
  // still rejected. P is precisely the right quantity here.
  double gnss_max_speed_drift_k = 3.0;

  // Adaptive noise covariance
  // Whether to enable adaptive R estimation for each sensor
  bool adaptive_imu     = true;
  bool adaptive_encoder = true;
  bool adaptive_gnss    = true;

  // Whether to enable adaptive R for ground constraint pseudo-measurements (VZ=0, AZ=0).
  // When true, VZ and AZ noise automatically inflates on rough terrain as innovations grow,
  // then relaxes back when terrain is smooth. No config changes needed across environments.
  bool adaptive_ground_constraint = true;

  // Sliding window size for innovation tracking (number of updates)
  int adaptive_window = 50;

  // Learning rate: how fast R adapts to estimated noise (0.0 = off, 0.1 = fast)
  double adaptive_alpha = 0.01;

  // Hard ceiling on an adapted R, as a multiple of the configured nominal. 0 means
  // unbounded, which is the current behaviour and the default so nothing moves.
  //
  // adapt_R moves R toward the measured innovation covariance and clamps it only
  // from BELOW. That is a positive feedback loop: a wrong filter produces large
  // innovations, R grows toward them, the update carries less weight AND the
  // chi-squared gate widens because it normalises by S = H*P*H' + R, so the filter
  // gets wronger. Measured on NCLT 2013-04-05 with the shipped config, the gyro R
  // reached 1723x its configured value: var(WZ + B_GZ) of 1.551077e-02 against a
  // configured 9.000e-06. With adaptation off the same quantity is 8.912238e-06,
  // a ratio of 1.0 to nominal, which is what confirms the gyro is otherwise fused
  // correctly.
  //
  // A wrong filter should not be able to manufacture its own permission to stay
  // wrong. 10.0 is a reasonable setting: it still lets adaptation absorb a sensor
  // that is genuinely several times noisier than specified.
  double adaptive_r_max_scale = 0.0;

  // Subtract the filter's own contribution before treating the innovation window
  // as an estimate of R.
  //
  // The innovation covariance is E[nu*nu'] = H*P*H' + R, so assigning the measured
  // window covariance straight into R double counts H*P*H'. That is a SECOND
  // feedback path with the same shape as the missing ceiling: a large P inflates
  // the innovations, which inflates R, which widens the gate. The textbook estimate
  // is C_hat - H*P*H', floored at the nominal.
  //
  // Default false so the existing behaviour is byte identical.
  bool adaptive_subtract_hph = false;

  // Max delay to compensate for (seconds). GNSS is typically 100-300ms late.
  double max_measurement_delay = 0.5;

  // How many state snapshots to keep. At 100Hz IMU, 50 = 0.5 seconds.
  int snapshot_buffer_size = 50;

  // How many IMU messages to keep for full replay retrodiction.
  // At 100Hz IMU and 500ms max delay: 50 messages minimum.
  int imu_buffer_size = 100;

  // Optional custom motion model. nullptr = use ConstantVelocityAcceleration (default).
  // Set via create_motion_model("DifferentialDrive") etc. before passing to FusionCore.
  std::shared_ptr<MotionModelBase> motion_model = nullptr;

  // Zero-velocity update (ZUPT) parameters
  // Velocity threshold below which the robot is considered stationary (m/s and rad/s)
  double zupt_velocity_threshold = 0.05;
  double zupt_angular_threshold  = 0.05;
  // Noise sigma applied during ZUPT (m/s). Tight = filter strongly believes zero velocity.
  double zupt_noise_sigma = 0.01;

  // Position process noise scale applied while ZUPT holds the robot stationary.
  // 1.0 keeps the previous behaviour exactly; below 1.0 stops the position
  // covariance growing while the wheels say the robot is not moving.
  //
  // ZUPT fuses [VX=0, VY=0, WZ=0]: it pins VELOCITY, and says nothing about
  // position. So a parked robot's P kept growing from process noise between
  // fixes, the Kalman gain stayed high, and the filter chased a wandering
  // receiver. Measured on the 2026-09-07 bags: parked for 57 s with the
  // encoders confirming stillness, the receiver's reported position moved
  // 9.76 m and the fused position followed it for 7.18 m, i.e. 74% of pure
  // GNSS wander on a robot that did not move at all.
  //
  // With process noise suppressed while stationary, P decays as fixes arrive
  // instead of being held up, the gain falls, and consecutive fixes average
  // rather than drag. Martin Pecka put the property well on ROS Discourse:
  // a parked robot's estimate should not drift toward the GNSS mean.
  double zupt_position_noise_scale = 1.0;

  // UPPER BOUND on how much less to believe GNSS while the wheels say the robot
  // is stationary. 1.0 disables it entirely and keeps the previous behaviour.
  //
  // This is a CAP on a MEASURED quantity, not a fixed policy, and the difference
  // is the whole point. A fixed "always distrust GNSS 100x while parked" is
  // right for one receiver in one place and wrong everywhere else, which is the
  // same defect that has bitten every absolute-threshold GNSS gate in this
  // project. Standing still is the one moment in a run where the filter can
  // check a sensor against evidence instead of against a tuned constant,
  // because every fix is then sampling the SAME physical point. Two things get
  // measured from those fixes, per axis:
  //
  //   1. MAGNITUDE. Their spread is the receiver's real short-term sigma. Divide
  //      by the sigma it declares and square: a receiver that is as good as it
  //      claims scores 1 and is left alone.
  //
  //   2. CORRELATION, and this one is usually the larger of the two. A Kalman
  //      filter assumes measurement errors are white, so N fixes of a fixed
  //      point shrink its uncertainty like sqrt(N). GNSS error is not white:
  //      multipath, ionosphere and satellite geometry drift over minutes, so
  //      consecutive fixes are largely the same error repeated. Measure the
  //      lag-1 autocorrelation r of the parked fixes and the honest effective
  //      sample size is N(1-r)/(1+r), so R has to carry a factor (1+r)/(1-r) for
  //      the filter's own posterior to mean what it says. At the 0.95 to 0.99
  //      typical of a parked consumer receiver at 1 Hz, that alone is 39x to
  //      199x, and it is why a hand-picked 100 happened to work.
  //
  // The applied inflation is the product, capped here. So this number bounds how
  // far one bad parked window can push the filter and does NOT decide the
  // amount, and there is nothing to retune per environment or per receiver.
  //
  // Note that (2) fires for an honest receiver too, and should: an RTK unit
  // reporting a correct 2 cm sigma still has errors correlated over minutes, so
  // a filter that parks for a minute and averages 60 of them ends up far more
  // confident than the geometry supports, and carries that over-confidence into
  // the next leg. That is a general defect, not a bad-receiver defect.
  //
  // Measured origin: on the 2026-09-07 bags the receiver's reported position
  // moved 9.76 m over 57 parked seconds while declaring 3.6 m of accuracy.
  // Suppressing position process noise alone (zupt_position_noise_scale) got the
  // fused drift down from 10.16 m, but no further than 1.64 m mean across 11
  // parked windows, because the filter still weighed that receiver by its own
  // stated covariance.
  //
  // THE COST, and it is real: a robot parked for a long time cannot re-acquire
  // if it was genuinely lost before it stopped. For a stop of tens of seconds
  // that does not matter. For one parked overnight it does.
  double zupt_gnss_noise_scale = 1.0;

  // Parked fixes needed before their spread is treated as a measurement of the
  // receiver's noise rather than as noise itself. Floored at 3 internally, since
  // the autocorrelation term needs at least two consecutive pairs.
  int zupt_gnss_min_samples = 5;
  // Stand the parked inflation down when the fix is further away than the receiver's own
  // measured parked scatter can explain (#145). 0 disables the check.
  //
  // The inflation exists for a receiver repeating a correlated error, and it cannot tell
  // that from a filter that is simply biased. On fc_field_20260926_1755 the filter sat
  // 8.20 m from a receiver whose parked scatter was 2.8 m, accepted all 150 fixes, and
  // moved 0.279 m in total: an effective gain of 0.0002. Loop closure read 7.22 m where
  // the raw receiver closed 0.90 m, and the workaround was to switch the whole feature
  // off, which costs 0.37 m of idle excursion becoming 2.36 m.
  //
  // An offset many times the observed scatter is not correlated receiver noise, it is the
  // filter being wrong, and refusing the correction is the wrong response.
  //
  // 5.0 is measured, not chosen. Swept on the rover bags with the inflation left at 100,
  // reading closure on fc_field_20260926_1755 against idle excursion on the 17.5 minute
  // parked fc_field_20260926_1810:
  //
  //     ratio   1755 closure   1810 idle excursion
  //       0        3.80 m           0.37 m          (before this check existed)
  //       3        1.18 m           1.59 m
  //       4        1.48 m           0.75 m
  //       5        1.83 m           0.36 m          <- full idle benefit kept
  //       8        2.96 m           0.37 m
  //
  // So it halves the closure cost while keeping ALL of the idle-drift benefit the
  // inflation exists for. It does NOT eliminate the tradeoff: disabling the inflation
  // entirely still closes better (0.79 m) at the cost of idle drift going to 2.36 m.
  //
  // The reason a simple innovation test cannot fully separate the two: a receiver
  // genuinely wandering while parked reaches several times its own scatter (4.60 m peak
  // against ~1 m on 1810), which is indistinguishable from bias on any single fix. The
  // better discriminator is PERSISTENCE, because filter bias holds one direction while
  // receiver wander changes direction. That needs the mean innovation over the parked
  // window rather than the instantaneous one, and is not done here.
  double zupt_gnss_bias_ratio = 5.0;

  // Catch wheel odometry that has died while the robot is still driving.
  //
  // ZUPT fires when the encoders report near-zero velocity. Encoders that lose
  // power do not go silent, they report ZERO, which is indistinguishable from a
  // parked robot. The two settings above then make that far worse than it used
  // to be: the filter holds its position covariance down AND distrusts GNSS by
  // up to the cap, so the robot drives away while the estimate sits still,
  // actively ignoring the GPS that is telling it otherwise. On this rover a
  // loose breadboard power rail took out all four encoders at once, and that
  // rail is shared, so it is a single point of failure.
  //
  // Displacement alone cannot tell the two apart: a genuinely parked receiver
  // wandered 12.85 m over 57 s on the 2026-09-07 log. What separates them is
  // STRAIGHTNESS, the ratio of net displacement to the path length through the
  // fixes. A parked receiver wanders and returns, so its path is much longer
  // than its displacement: measured 0.37 on that same window. A robot actually
  // driving goes one way, so the two converge on 1.0.
  //
  // Metres of net displacement before the check can fire. 0.0 disables it.
  // Only active while the ZUPT suppression above is doing something.
  double zupt_parked_motion_m = 5.0;
  // Straightness above which the displacement is real motion, not wander.
  //
  // 0.85, and the margin is measured rather than chosen. Across three genuinely
  // parked windows on the 2026-09 rover logs the worst straightness reached, at
  // any point where displacement exceeded the threshold above, was:
  //     2026-09-07, 57 s, 12.85 m of wander   0.59
  //     2026-09-05, 30 s,  2.70 m             0.00 (never reached 5 m)
  //     2026-09-05, 27 s,  8.83 m             0.72   <- the one that matters
  // A first attempt at 0.70 would have FIRED on that third window and disabled
  // the idle-drift fix on a robot that was sitting still. A robot genuinely
  // driving on dead encoders tracks close to 1.0, so 0.85 leaves room on both
  // sides. Note the parked worst case is not small: a receiver whose error
  // drifts one way under changing satellite geometry looks quite straight.
  //
  // CORRECTION, 2026-09-15, and it is why this value is no longer trusted on its
  // own. Those three numbers are each one whole parked window, but the check
  // runs on every PREFIX of the window as fixes arrive, and short prefixes are
  // far straighter. Re-measuring every prefix on the same bags, worst parked
  // straightness at the moment displacement first passes 5 m:
  //
  //     6 segments   0.902      17 segments  0.847
  //     8 segments   0.877      22 segments  0.840
  //    10 segments   0.880      30 segments  0.811
  //    13 segments   0.855      38 segments  0.722   <- the old figure
  //
  // So 0.85 is breached by a stationary robot anywhere under about 30 segments,
  // and at one segment the figure is exactly 1.00 by construction. It false
  // fired three times on 2026-09-15, once indoors 2.8 s after the first fix.
  // Hence kParkedMotionMinSegments, and hence the accelerometer now has to
  // agree the robot is moving before the wheels are called liars.
  // Refuse ZUPT when the accelerometer says the robot is moving, however still
  // the wheels claim to be. Standard deviation of accelerometer MAGNITUDE over
  // the last second, in m/s^2. 0 disables the check.
  //
  // The wheels alone are not evidence of being stationary: they can skid, slip,
  // or simply fail. Raised by Martin Pecka on ROS Discourse, and it had already
  // cost a run here: an encoder died mid-drive and kept reporting zero, so the
  // filter concluded parked, suppressed position noise, and then refused to let
  // GNSS move the estimate. It recovered 7 m of the 20 m actually driven.
  //
  // A robot in motion vibrates and a parked one does not, and the gap is not
  // subtle. Measured over 1 s windows across six 2026-09 rover logs:
  //
  //     genuinely driving    1.69, 1.90, 2.14, 2.25 m/s^2
  //     stationary           0.013 to 0.021 m/s^2
  //
  // Default 0.5 is deliberately generous rather than centred: too HIGH only
  // leaves today's behaviour, while too LOW would stop ZUPT firing at all and
  // bring back the idle drift it exists to suppress. At 0.5 there is 25x margin
  // above a parked rover and 3.4x below a driving one, which leaves room for a
  // noisier IMU than this one. The measured value is published as
  // zupt_accel_std so a user can pick their own from their own data.
  //
  // Honest limit: this is not a proof of stationarity. A robot at constant
  // velocity on a very smooth surface has little angular rate and near zero net
  // acceleration, so vibration is what gives it away and vibration is surface
  // dependent. It is a large improvement on trusting the wheels, not a
  // guarantee.
  double zupt_accel_std_threshold = 0.5;
  double zupt_parked_motion_straightness = 0.85;

  // Nominal IMU rate in Hz. Above zero, the PREDICT step between IMU messages
  // advances by exactly 1/rate instead of the gap between two stamps. Zero
  // keeps the previous behaviour.
  //
  // Anything downstream that integrates amplifies stamp error: shifting every
  // IMU stamp on one recorded run by a single MICROSECOND changed final yaw by
  // 109 degrees. Most of that is an unbounded quaternion covariance rather than
  // the stamps, but a nominal dt removes the input sensitivity entirely. Martin
  // Pecka's team does exactly this, never computing dt in fusion from IMU
  // timestamps.
  //
  // THE HAZARD, which is why FusionCoreStatus reports a mismatch: if the rate
  // is wrong the filter integrates the wrong amount of time on EVERY step, and
  // that error is systematic rather than noisy. A BNO085 nominally at 100 Hz
  // was logged at 103 and 109. Only set a rate you have measured.
  double imu_fixed_rate_hz = 0.0;

  // Does the IMU have a magnetometer (9-axis)?
  // true : IMU orientation includes magnetically-referenced yaw (BNO08x,
  //         VectorNav, Xsens). Orientation update validates heading.
  // false: IMU is 6-axis only. Yaw is integrated gyro and drifts.
  //         Orientation update validates roll/pitch ONLY, not heading.
  //         Lever arm will not activate from IMU orientation alone.
  bool imu_has_magnetometer = false;


  // Non-holonomic constraint: body-frame vertical velocity (VZ) tightness.
  // For ground robots, VZ should be zero during steady locomotion.
  // Default 0.1 m/s: fine for flat ground and mild terrain.
  // Increase to 0.3-1.0 for robots traversing obstacles, curbs, or rough terrain
  // where the chassis genuinely has transient vertical motion during transitions.
  double ground_constraint_vz_sigma = 0.1;

  // Non-holonomic constraint: body-frame vertical acceleration (AZ) tightness.
  // Constraining AZ prevents gravity-constant mismatch (WGS84 vs local g) from
  // leaking into AZ and integrating into VZ drift via the motion model.
  // Default 0.5 m/s²: loose enough for bumps and ramps, tight enough to stop drift.
  // Increase to 2.0+ for aggressive terrain where vertical accelerations are real.
  double ground_constraint_az_sigma = 0.5;

  // Position-level ground constraint: fuses Z=0 as a pseudo-measurement each
  // encoder callback. Tighter than GPS altitude noise (5m std dev on NCLT),
  // so it dominates and keeps the filter at ground level on flat terrain.
  // 0.0 = disabled (default: GPS altitude drives Z normally).
  // ~0.3m sigma = flat terrain mode (campus, parking lot, warehouse floor).
  double ground_z_position_sigma = 0.0;

  // Inertial coast mode: after this many consecutive GNSS rejections, inflate
  // Q_position so P grows and the Mahalanobis gate naturally relaxes.
  // This prevents cascade failure when the filter drifts during a GPS gap
  // and then rejects the recovery fixes as apparent outliers.
  // 0 = disabled; typical value: 5
  int    gnss_coast_n        = 5;
  // Rejection-triggered coast only fires when the rejection sequence began
  // after a GPS gap of at least this many seconds (i.e. the filter plausibly
  // drifted blind and is now rejecting the returning fix). A continuously
  // present GPS that keeps failing the chi2 gate is a persistent outlier (e.g.
  // a multipath spike), NOT filter drift: inflating P to admit it would let the
  // outlier defeat the gate. Gating coast on a preceding gap keeps a sustained
  // spike rejected for its whole duration while preserving post-outage
  // re-acquisition. The pure-absence coast path (gnss_coast_timeout_s) is
  // unaffected. Set to 0 to restore the old gap-agnostic behavior.
  double gnss_coast_min_gap_s = 1.0;
  // Multiplier applied to q_position each predict step while in coast mode.
  // 20.0 = 4.5x position sigma growth per second at 100Hz IMU.
  double gnss_coast_q_factor = 20.0;
  // Multiplier applied to q_gyro_bias while in coast mode.
  // Loosens the filter's confidence in its gyro bias estimate so that encoder WZ
  // can drive fast bias correction during GPS outages. Without this, a non-zero
  // gyro bias (present on every real MEMS IMU) accumulates into heading at ~bias*t
  // with no correction, producing tens of degrees of heading error per minute.
  // 100.0 is a good default for campus-scale GPS outages (30-500s).
  double gnss_coast_q_bias_factor = 100.0;

  // Multiplier applied to R_imu[WZ,WZ] during GPS coast mode.
  // Reduces the IMU's influence on heading rate so the encoder WZ (which has
  // lower systematic bias than a MEMS gyro) dominates heading integration.
  // Without GPS, gyro bias corrupts heading at ~bias*time with no correction.
  // Scale = 100: encoder provides ~70% of WZ information (vs 2% normally).
  // Scale = 1000: encoder provides ~96% (essentially RL behavior for heading).
  // 1.0 = disabled (default). Suggested: 500.0 for deployments with long GPS outages.
  double gnss_coast_imu_wz_scale = 1.0;
  // Multiplier applied to R_encoder[WZ] during GPS coast mode, the mirror of
  // gnss_coast_imu_wz_scale: large values leave heading rate to the gyro (pair it
  // with gnss_coast_imu_wz_scale = 1). 1.0 = disabled. Experimental and not exposed
  // as a ROS parameter: on NCLT it helped four sequences and cost 2013-04-05 65%,
  // see tools/benchmark_regression.md 2026-10-22, the coast variant.
  double gnss_coast_encoder_wz_scale = 1.0;
  // During GPS coast, after each IMU update, hold the three body acceleration states
  // at zero with this 1-sigma (m/s^2), so speed comes from the wheels rather than from
  // integrating acceleration. The IMU's accelerometer rows still run, so gravity keeps
  // roll and pitch observable; only AX/AY/AZ are pinned. 0 = disabled. Experimental,
  // replay-only: see tools/benchmark_regression.md 2026-10-22.
  double gnss_coast_hold_accel_sigma = 0.0;
  // Non-holonomic lateral-acceleration constraint for wheeled robots: on every encoder
  // update, fuse AY - VX*WZ = 0 with this 1-sigma (m/s^2). A robot that does not slip
  // sideways has only centripetal lateral acceleration. VY = 0 is already fused through
  // the encoder (encoder.nhc_vy_sigma); AY was left free, and with nothing observing it
  // during a GNSS gap its cross-covariance with position grows and every update kicks
  // position sideways (tools/benchmark_regression.md 2026-10-22). 0 = disabled.
  // Experimental, replay-only.
  double nhc_ay_sigma = 0.0;
  // Also enter coast mode when GPS has been absent for this many seconds.
  // Handles GPS outages where the receiver stops publishing entirely (mode=2,
  // power loss, tunnel) rather than publishing fixes that fail the chi2 gate.
  // 0.0 = disabled; typical value: 30.0
  double gnss_coast_timeout_s = 0.0;


  // After this many consecutive chi2 rejections that FOLLOW a GNSS gap, inflate
  // P[x,x] and P[y,y] so the next fix passes the gate and corrects through a
  // normal Bayesian update. This is what breaks the cascade where GNSS is
  // present and healthy but the filter has dead-reckoned far enough that every
  // incoming fix fails chi2, so the one measurement that would fix the drift is
  // the one thing the filter refuses to look at.
  //
  // This used to default to 0, off. Measured cost of that default, on NCLT
  // 2012-06-15 (issue #63) with the trajectories aligned on the pre-blackout
  // segment: FusionCore tracks to 4.74 m median while GNSS is present, drifts to
  // 397.7 m across a 461 s blackout, and is still 277.2 m out 300 s after fixes
  // return at 5 Hz. robot_localization, same data, is back to 17.4 m within 30 s.
  // Drifting more than a 2D filter during the blackout is the known cost of the
  // 3D model. Never coming back afterwards was a separate defect, and it is the
  // one that matters to a robot that drives under a bridge.
  //
  // Gap-gated: only a rejection sequence that STARTED after a GNSS gap can
  // trigger it, so a continuous multipath spike cannot inflate P and talk its
  // way in (see gnss_coast_min_gap_s, and SustainedSpikeStaysRejected).
  // Must be > gnss_coast_n. 0 = disabled.
  //
  // THE TRADE, measured, not hypothesised. Believing a returning receiver means
  // believing it when it is wrong too. OutlierClusterAtTheBlackoutBoundary drives
  // the adversarial case: a blackout, then 20 s of self-consistent fixes offset
  // 700 m (the shape of the NCLT 2012-08-20 cluster, issue #64). 85 of those are
  // accepted and the filter ends the run 613 m out, and gnss_max_speed does NOT
  // save it, because that gate's drift term reads the P this inflation just
  // raised. Worse, once captured the filter cannot escape: escaping needs a
  // rejection sequence that follows a gap, and the good fixes arrive with no gap.
  //
  // It is still the right default. The failure it removes is certain and
  // universal, every robot that loses GNSS for long enough to drift past the gate
  // never comes back. The failure it admits needs a sustained, internally
  // consistent, far-offset cluster arriving in the seconds after an outage. But
  // the trade is real and #64 is where it would show up, so re-run that sequence
  // after touching anything here.
  int    gnss_recovery_rejection_n = 15;
  // Number of consecutive accepted fixes required to confirm GNSS recovery.
  // Set to 0 to disable confirmation and clear the outage latch immediately.
  int    gnss_reacquire_confirm_fixes = 3;

  // ── Re-anchoring after a blackout ───────────────────────────────────────────
  //
  // Measured 2026-10-18 on NCLT: 74.8% to 96.8% of the error on every sequence is
  // in GNSS gaps or the recovery after them, and steady coverage never exceeds
  // 25.2%. Inside the recovery windows the gate rejects 81.0% and 81.2% of fixes
  // against 10.4% and 10.6% over the whole run, with a median mahalanobis of
  // 85.542 against a threshold of 16.27. The filter drifts in the hole, then
  // throws away the fixes that would get it out because they disagree with it.
  //
  // The existing maybe_inflate_for_recovery() widens P but never MOVES the
  // filter, and 81% rejection is what that is worth. Re-anchoring moves it.
  //
  // THE EVIDENCE IS AGREEMENT AMONG THE FIXES, NOT WITH THE FILTER. The filter is
  // the thing in doubt, so it does not get a vote. A buffer of recent fixes must
  // agree with each other AND with wheel odometry over the same interval, which
  // is an independent source. That is what stops this becoming the third latch
  // bug in this file: it cannot fire on a drifting cluster of outliers, because
  // outliers do not track the encoder.
  //
  // Default OFF so the shipped path is byte identical.
  bool   gnss_reanchor_enabled = false;
  // Re-anchoring triggers on a windowed REJECTION RATE, not a consecutive count.
  //
  // A consecutive counter was tried first and never fired. Measured on
  // 2012-08-20, the recovery windows reject 81.2% of fixes, but the ~19% that are
  // accepted are interspersed, so runs of consecutive rejections stay short and
  // a threshold of 20 is never reached. The synthetic caught this before it ever
  // touched real data: with NCLT-grade fix noise it rejected 31 of 220 and fired
  // zero times. What actually characterises a stuck filter is the RATE.
  int    gnss_reanchor_window = 20;        // fixes to look back over
  double gnss_reanchor_reject_frac = 0.6;  // fraction of them rejected
  // SECOND trigger, for branch C. A high rejection rate cannot detect the case
  // where fixes are ACCEPTED and the filter is still wrong, which is what
  // 2012-09-28 does: median mahalanobis 0.526 against a 16.27 threshold, and the
  // error persists anyway because the heading it left the blackout with is wrong.
  // The synthetic reproduces it too, settling 18.9 m out after 120 s of good
  // fixes while rejecting only 15 of 220.
  //
  // The signature is a PERSISTENTLY ONE-SIDED innovation: every fix pulls the
  // filter the same way, which random noise does not do. Trigger when the mean
  // offset over the window exceeds this many metres and is consistent in
  // direction.
  // The persistent-bias trigger, branch C. DEFAULT OFF, and that is a measured
  // decision rather than caution. Ablated on NCLT 2026-10-18: with it on, 5 of 5
  // sequences improve over baseline but three are WORSE than with it off, and the
  // reject-rate trigger alone fires about half as often and lands better:
  //
  //   sequence     baseline   both triggers   rate trigger only
  //   2012-02-04    142.792     61.357 (14)      59.689  (7)
  //   2012-06-15     78.139     78.109  (1)      78.139  (0)
  //   2012-08-20    171.393     60.674  (6)      46.671  (4)
  //   2012-09-28     23.638     13.750  (4)      10.008  (2)
  //   2013-04-05     16.677     16.005  (5)      16.011  (3)
  //
  // The extra events the bias trigger adds are net harmful, by 23% on 2012-08-20
  // and 27% on 2012-09-28. What it buys is 0.04% on the two sequences where it
  // wins. Fewer re-anchors is better. See tools/benchmark_regression.md 2026-10-18.
  bool   gnss_reanchor_bias_trigger = false;
  double gnss_reanchor_bias_m = 8.0;
  // How many recent fixes must agree. Fewer than 3 cannot establish a track.
  int    gnss_reanchor_buffer_n = 5;
  // Each fix-to-fix displacement must match the odometry distance over the same
  // interval to within this, in metres. This is the independent check.
  double gnss_reanchor_odom_tol_m = 4.0;
  // Minimum speed, m/s, before the GNSS track is trusted as a heading source.
  // Below this the bearing between fixes is receiver noise, not a direction.
  // Position sigma to leave behind after re-anchoring, metres.
  double gnss_reanchor_sigma_xy = 5.0;
  // Yaw sigma to leave behind when heading is reset, radians.
  // TIME BOUND. No second re-anchor within this many seconds, and normal gating
  // resumes immediately afterwards because nothing here latches. A test asserts
  // that it does.
  double gnss_reanchor_cooldown_s = 20.0;
  // Floor for the P inflation, in metres of XY sigma. The inflation itself is
  // sized from the rejected innovation, because the error to be covered is
  // however far the dead reckoning went and no constant brackets that: 50 m is
  // fine after a 60 s outage and does nothing after eight minutes. Measured in
  // test_gnss_reacquire against 379 m of drift: at 50 m the filter still never
  // re-acquired (0 of 1501 fixes accepted), at 200 m it was back inside 0.4 m
  // within 5 s. Sizing from the innovation removes the guess.
  double gnss_p_inflate_sigma = 50.0;
};

// How often each outcome happened, and when it first and last did.
//
// A single "last reason" field is a snapshot and answers almost nothing. It
// cannot say whether a gate ever fired, how many times, or when it started,
// because every fix overwrites it. That gap is what made a whole run look
// healthy on 2026-09-06: every fix reported ACCEPTED while the chi2 gate sat 39x
// below its threshold and could not have rejected anything. Establishing that
// took a day of replaying bags and injecting synthetic spikes; a per-reason count
// would have said "CHI2_FAILED: 0 of 222" straight out of the recording.
//
// Timestamps are the filter clock, in seconds, and are -1.0 until the outcome
// has happened at least once.
struct OutcomeTally {
  int    count      = 0;
  double first_seen = -1.0;
  double last_seen  = -1.0;
};

// How heading was validated: tracked per filter run
enum class HeadingSource {
  NONE            = 0,  // no independent heading: lever arm disabled
  DUAL_ANTENNA    = 1,  // dual GNSS antenna heading received
  IMU_ORIENTATION = 2,  // AHRS/IMU published full orientation
  GPS_TRACK       = 3,  // robot moved enough for heading to be geometric
  MAGNETOMETER    = 4,  // raw magnetometer field fused directly
  GPS_ROTATION    = 5,  // GNSS antenna lever-arm arc swept during rotation
};

// ---------------------------------------------------------------------------
// Observability: what the filter can currently SEE, and what to drive to fix it.
//
// Most of this project's hardest open problems are observability problems wearing
// a filter problem's clothes. #150 is WZ + B_GZ sliding along a direction nothing
// measures. "Heading never fuses" was 0 bearings in 298 fixes. The GNSS lever arm
// sits inert until heading uncertainty drops under a threshold. The #67 rotation
// bootstrap declines unless the turn is brisk enough that the filter still knows
// the rotation it just made.
//
// In every one of those the filter was working as specified and the robot was never
// driven in a way that made the quantity observable. A user has no way to tell those
// two apart from the outside, so this says which it is, and names the manoeuvre.
// ---------------------------------------------------------------------------

enum class Observability {
  UNKNOWN      = 0,  // not enough data yet to judge
  UNOBSERVABLE = 1,  // nothing is constraining this; no amount of waiting fixes it
  MARGINAL     = 2,  // constrained, but not tightly enough to rely on
  OBSERVABLE   = 3,
};

// The motion that makes an unobservable quantity observable. Prescribing the motion
// is the whole point: hoping the robot happens to move usefully is what produced
// three open issues.
enum class ExcitationManoeuvre {
  NONE               = 0,  // nothing is missing
  DRIVE_STRAIGHT     = 1,  // GNSS track heading needs a straight run
  TURN_IN_PLACE_FAST = 2,  // rotation heading bootstrap, and it must be brisk
  FIGURE_EIGHT       = 3,  // both of the above, which also separates the gyro bias
  STOP_AND_WAIT      = 4,  // ZUPT, let the biases settle while stationary
};

struct ObservabilityReport {
  Observability heading     = Observability::UNKNOWN;
  Observability gyro_bias_z = Observability::UNKNOWN;
  Observability lever_arm   = Observability::UNKNOWN;

  double heading_sigma_deg  = 0.0;   // from P via the quaternion-to-yaw Jacobian
  double gyro_bias_z_sigma  = 0.0;   // rad/s, from P
  // Correlation between WZ and B_GZ. This is the #150 number. A gyro alone cannot
  // separate a rate from a bias on that rate, so as |r| approaches 1 the pair is
  // free to slide with no measurement cost, and anything integrating WZ alone
  // inherits the error. Measured at 1.000 for the B_GZ/B_EWZ pair, which is
  // structurally unidentifiable rather than merely poorly conditioned.
  double wz_bgz_correlation = 0.0;

  ExcitationManoeuvre next = ExcitationManoeuvre::NONE;
};

// Thresholds, in one place so the doc and the code cannot drift apart.
// heading: 10 deg is where the GNSS lever arm becomes worth applying on a 0.3 m arm
// against metre-scale GNSS noise; 30 deg is where a heading stops being a heading.
constexpr double kHeadingObservableDeg   = 10.0;
constexpr double kHeadingMarginalDeg     = 30.0;
// correlation: above this the rate and its bias are not separable in practice.
constexpr double kWzBgzCorrelationLimit  = 0.95;
// A low correlation is not enough on its own. At init P is diagonal, so the
// correlation is 0 while the bias sigma is sqrt(0.1) = 0.316 rad/s, which is 18 deg/s
// and not observable in any useful sense: nothing has constrained it yet, it is
// merely uncorrelated. A decent MEMS gyro bias is around 0.01 rad/s, so 0.02 is
// "constrained" and 0.05 is "nothing has pinned this down".
constexpr double kGyroBiasObservableSigma = 0.02;   // rad/s
constexpr double kGyroBiasMarginalSigma   = 0.05;   // rad/s

// Human-readable instruction for a manoeuvre. Defined in the cpp so the text lives
// next to the thresholds that decide which one is returned.
const char* excitation_instruction(ExcitationManoeuvre m);
const char* observability_name(Observability o);

// Why a GNSS fix was rejected (or ACCEPTED if it passed)
enum class GnssRejectionReason {
  NOT_PROCESSED   = 0,  // update_gnss not yet called
  ACCEPTED        = 1,
  FIX_TYPE_LOW    = 2,  // fix_type < min_fix_type
  HDOP_HIGH       = 3,  // hdop > max_hdop (dimensionless DOP path only)
  VDOP_HIGH       = 4,  // vdop > max_vdop (dimensionless DOP path only)
  MIN_SATS        = 5,  // satellites < min_satellites
  CHI2_FAILED     = 6,  // Mahalanobis distance > threshold
  DELAY_TOO_LARGE = 7,  // measurement older than max_measurement_delay
  IMPLAUSIBLE_JUMP = 8, // fix farther from prediction than max_speed*dt allows
  SIGMA_XY_HIGH   = 9,  // reported horizontal sigma in METRES > max_sigma_xy
  SIGMA_Z_HIGH    = 10, // reported vertical sigma in METRES > max_sigma_z
  CONTINUITY_BREAK = 11, // fix disagrees with the two fixes before it
  NOT_FINITE      = 12, // position or covariance contained NaN or infinity
  QUALITY_OTHER   = 13, // is_valid() refused it and no branch above explained why
};

// Why GPS track heading did or did not fuse on a given fix.
//
// Heading has no absolute source on a rover with no magnetometer, no dual antenna
// and an IMU that publishes orientation as invalid, so GPS track is the only thing
// that can bound yaw. When it silently declines to fire, yaw uncertainty grows
// without limit, and that single number then disables the lever arm, inflates the
// position covariance and drives NIS low enough that the chi2 outlier gate can no
// longer fire. Measured on the 2026-09-06 field run: yaw 1-sigma reached 101 deg,
// the lever arm was applied on 0 of 222 fixes, and the largest innovation of the
// whole run sat 39x below the rejection threshold. Two booleans already recorded
// part of this and were never published, so a bag could not say which gate was
// responsible. This enum covers every branch and is published.
enum class TrackHeadingState {
  NOT_ATTEMPTED    = 0,  // feature disabled, or no fix processed yet
  FUSED            = 1,  // a heading measurement was applied to the filter
  STRONGER_SOURCE  = 2,  // dual antenna / magnetometer / IMU orientation already owns heading
  MOTION_UNSUITABLE = 3, // too slow, or turning faster than track_heading_max_yaw_rate
  BASELINE_SHORT   = 4,  // displacement since the reference fix < track_heading_min_dist
  SIGMA_HIGH       = 5,  // sigma_xy/dist > track_heading_max_sigma, bearing too uncertain
  CHI2_FAILED      = 6,  // bearing computed but rejected as an outlier
  WINDOW_HAD_TURN  = 7,  // robot turned inside the window; bearing would cross the corner
};

// Sizes for the tally arrays, which are indexed by static_cast<int>(reason).
// The static_asserts below hold these to the enums, so adding a reason without
// bumping the count fails the build instead of silently going uncounted.
constexpr int GNSS_REJECTION_REASON_COUNT = 14;
constexpr int MAG_REJECTION_REASON_COUNT  = 5;

// Why an encoder measurement was rejected (or ACCEPTED if it passed).
//
// The encoder is the sensor nearly every ground robot has, and a rejected
// encoder update is a direct cause of the drift users report. It used to be
// discarded with nothing recorded but a counter that never left the core, so the
// only external symptom was a wrong estimate. See #124 for the audit of the
// other paths still in that state.
enum class EncoderRejectionReason {
  NOT_PROCESSED = 0,
  ACCEPTED      = 1,
  CHI2_FAILED   = 2,  // Mahalanobis distance > outlier_threshold_enc
  NOT_FINITE    = 3,  // a velocity or a variance was NaN or infinity
};

// Why an IMU update was rejected (or ACCEPTED if it passed).
//
// Three separate gates share imu_outliers_, so the count alone cannot say which
// channel fired. They fail for different reasons and point at different
// parameters: the rate gate at a noisy gyro or accelerometer, the roll/pitch
// gate at a tilted or vibrating mount, the orientation gate at a 9-axis IMU
// disagreeing with the filter's own attitude. Telling them apart is the whole
// point of recording a reason rather than a number. See #124.
enum class ImuRejectionReason {
  NOT_PROCESSED    = 0,
  ACCEPTED         = 1,
  CHI2_RATE        = 2,  // gyro + accel, outlier_threshold_imu
  CHI2_ROLL_PITCH  = 3,  // tilt from gravity, outlier_threshold_imu
  CHI2_ORIENTATION = 4,  // full quaternion, outlier_threshold_imu
  NOT_FINITE       = 5,  // a rate, acceleration, angle or variance was NaN or infinity
};

// Why a VSLAM pose update was rejected (or ACCEPTED if it passed).
enum class VslamRejectionReason {
  NOT_PROCESSED = 0,
  ACCEPTED      = 1,
  CHI2_FAILED   = 2,  // Mahalanobis distance > outlier_threshold_vslam
  NOT_FINITE    = 3,  // pose or its covariance contained NaN or infinity
};

// Why a GNSS heading update was rejected (or ACCEPTED if it passed).
enum class HeadingRejectionReason {
  NOT_PROCESSED = 0,
  ACCEPTED      = 1,
  CHI2_FAILED   = 2,  // Mahalanobis distance > outlier_threshold_hdg
  NOT_FINITE    = 3,  // heading or its accuracy was NaN or infinity
};

// Why a magnetometer reading was rejected (or ACCEPTED if it passed).
enum class MagRejectionReason {
  NOT_PROCESSED    = 0,
  ACCEPTED         = 1,
  CHI2_FAILED      = 2,  // Mahalanobis distance > threshold
  FIELD_MAGNITUDE  = 3,  // corrected field magnitude outside configured range
  NOT_FINITE       = 4,  // a field component was NaN or infinity
};

static_assert(static_cast<int>(GnssRejectionReason::QUALITY_OTHER) + 1 ==
              GNSS_REJECTION_REASON_COUNT,
              "GNSS_REJECTION_REASON_COUNT must match GnssRejectionReason");
static_assert(static_cast<int>(MagRejectionReason::NOT_FINITE) + 1 ==
              MAG_REJECTION_REASON_COUNT,
              "MAG_REJECTION_REASON_COUNT must match MagRejectionReason");

// Per-fix observability data: populated by update_gnss() on every call.
// Retrieve via get_gnss_debug() after update_gnss() returns.
struct GnssFixDebug {
  bool               accepted           = false;
  GnssRejectionReason reason            = GnssRejectionReason::NOT_PROCESSED;
  double             mahalanobis_sq     = -1.0;  // -1 = not computed (quality gate failed first)
  double             chi2_threshold     = 0.0;
  // Why GPS track heading did not fuse on this fix, when it did not.
  // Silent skipping is how the original problem stayed invisible: the user saw a
  // zig-zag path and had no way to tell which heading source caused it.
  bool               track_heading_skipped_stronger_source = false;
  bool               track_heading_skipped_motion          = false;
  // The same question answered completely, including the two cases the booleans
  // above never covered: baseline too short, and bearing sigma too high.
  TrackHeadingState  track_heading_state = TrackHeadingState::NOT_ATTEMPTED;
  // How far the bearing window thinks the robot has turned, degrees. #144 could
  // not be diagnosed from a bag because this number did not exist: the gate was
  // discarding 300 windows a run and nothing reported why. -1 when the angle gate
  // is disabled, so "off" is distinguishable from "zero turn measured".
  double             track_heading_window_turn_deg = -1.0;
  double             track_heading_baseline_m = 0.0;  // displacement since the reference fix
  double             track_heading_sigma_rad  = 0.0;  // sigma_xy/dist, -1 if not computed
  double             hdop               = 0.0;
  double             vdop               = 0.0;
  int                satellites         = 0;
  int                fix_type           = 0;
  bool               in_coast_mode      = false;
  int                consecutive_rejects = 0;
  double             position_sigma_x   = 0.0;
  double             position_sigma_y   = 0.0;
  // Lever arm observability
  bool               lever_arm_used     = false;  // was lever arm correction applied for this fix
  double             heading_sigma_deg  = 0.0;    // heading 1-sigma at time of this fix (degrees)
};

// Per-reading observability data: populated by update_magnetometer() on every call.
struct MagnetometerDebug {
  bool              accepted       = false;
  MagRejectionReason reason        = MagRejectionReason::NOT_PROCESSED;
  double            mahalanobis_sq = -1.0;
  double            chi2_threshold  = 0.0;
  double            measured_field  = 0.0;
};

enum class SensorHealth {
  OK,
  STALE,
  NOT_INIT
};

// ---------------------------------------------------------------------------
// Names for the public enums.
//
// These used to live only in the ROS node, so anyone using this library directly
// got an integer and had to read this header to learn that 8 means
// IMPLAUSIBLE_JUMP. Each returns the enumerator's own name, and "INVALID" for a
// value that is not an enumerator.
//
// The switches behind them have no default case and are compiled with -Wswitch
// as an error, so adding an enumerator without naming it fails the build. That
// has gone wrong before: three GNSS reasons were once missing from the node's
// table, and every fix those gates rejected was published as NOT_PROCESSED.
// to_string(sensors::GnssFixType) is declared in sensors/gnss.hpp.
// ---------------------------------------------------------------------------
const char* to_string(HeadingSource s);
const char* to_string(GnssRejectionReason r);
const char* to_string(TrackHeadingState s);
const char* to_string(EncoderRejectionReason r);
const char* to_string(ImuRejectionReason r);
const char* to_string(VslamRejectionReason r);
const char* to_string(HeadingRejectionReason r);
const char* to_string(MagRejectionReason r);
const char* to_string(SensorHealth h);

struct FusionCoreStatus {
  bool         initialized          = false;
  SensorHealth imu_health           = SensorHealth::NOT_INIT;
  SensorHealth encoder_health       = SensorHealth::NOT_INIT;
  SensorHealth gnss_health          = SensorHealth::NOT_INIT;
  double       position_uncertainty = 0.0;
  int          update_count         = 0;

  // True once the IMU and the wheel encoders have disagreed about the SIGN of the
  // yaw rate, consistently, while the robot was genuinely turning. One of the two
  // has a frame convention wrong. Latches: it describes the setup, not the moment.
  bool          yaw_rate_sign_conflict = false;
  double        yaw_rate_imu_mean      = 0.0;  // rad/s, over the samples that voted
  double        yaw_rate_encoder_mean  = 0.0;  // rad/s, same samples
  double        yaw_rate_disagree_frac = 0.0;  // of samples where BOTH were turning
  int           yaw_rate_turn_samples  = 0;    // how many that was

  // Heading observability
  bool          heading_validated   = false;
  HeadingSource heading_source      = HeadingSource::NONE;
  // 1-sigma of the last heading observation actually fused, radians. 0 if none.
  double        last_heading_sigma  = 0.0;
  // What the filter can currently see, and what to drive to fix what it cannot.
  ObservabilityReport observability;
  // Measured offset between the IMU and encoder clocks. Reported, never applied on
  // its own: set encoder.time_offset from it when you believe it.
  TimeOffsetEstimator::Result time_offset;
  // Outcome of the most recent encoder update, and how surprising it was against
  // the gate that judged it. chi2 is -1 when no encoder update has been gated.
  EncoderRejectionReason encoder_reason = EncoderRejectionReason::NOT_PROCESSED;
  double encoder_chi2           = -1.0;
  double encoder_chi2_threshold = 0.0;
  // Same treatment for the other gates: the reason that fired and how surprising
  // the measurement was, so a climbing outlier count can be explained instead of
  // guessed at. -1.0 chi2 means the gate did not run. See #124.
  ImuRejectionReason     imu_reason     = ImuRejectionReason::NOT_PROCESSED;
  double                 imu_chi2                 = -1.0;
  VslamRejectionReason   vslam_reason   = VslamRejectionReason::NOT_PROCESSED;
  double                 vslam_chi2               = -1.0;
  HeadingRejectionReason heading_reason = HeadingRejectionReason::NOT_PROCESSED;
  double                 heading_chi2             = -1.0;
  // Median of (filter yaw - GPS track bearing) in degrees over recent straight
  // segments, and how many segments went into it. Only populated while an
  // absolute heading source is in charge, which is when nothing else is checking
  // it. Positive means the heading in use points counter-clockwise of the
  // direction the robot is actually travelling. 0 samples means no opinion.
  // Fix-to-fix continuity limit actually in force, in metres. 0 means the gate
  // is not active yet, either because it is disabled or still learning.
  double continuity_limit_m     = 0.0;
  bool   continuity_learned     = false;
  // Accelerometer magnitude standard deviation over the last second (m/s^2),
  // and whether it is what stopped ZUPT firing. -1 until the window fills.
  double zupt_accel_std         = -1.0;
  bool   zupt_blocked_by_imu    = false;
  double heading_vs_track_deg   = 0.0;
  int    heading_vs_track_n     = 0;
  double        distance_traveled   = 0.0;

  // Outlier rejection counters: cumulative since init()
  int gnss_outliers  = 0;
  int imu_outliers   = 0;
  int enc_outliers   = 0;
  int hdg_outliers   = 0;
  int vslam_outliers = 0;
  int mag_outliers   = 0;

  SensorHealth vslam_health = SensorHealth::NOT_INIT;
  SensorHealth mag_health   = SensorHealth::NOT_INIT;

  // Innovation norms: magnitude of the last accepted measurement residual.
  // Zero until the first accepted update from that sensor.
  double gnss_innovation_norm    = 0.0;
  double imu_innovation_norm     = 0.0;
  double encoder_innovation_norm = 0.0;

  // Position 1-sigma uncertainty from the filter covariance (meters).
  double position_sigma_x = 0.0;
  double position_sigma_y = 0.0;
  double position_sigma_z = 0.0;

  // GPS coast mode state
  bool gnss_in_coast           = false;
  int  gnss_consecutive_rejects = 0;

  // Reason the most recent GNSS fix was rejected (NOT_PROCESSED until the first
  // rejection). Quality-gate rejects (HDOP/VDOP/fix-type/sats) and delay rejects
  // do NOT increment gnss_outliers, so this is the only place they are reported.
  // Largest Mahalanobis distance seen by the GNSS outlier gate, -1 before any
  // fix has been judged, alongside the threshold it is compared against and the
  // number of fixes behind it.
  // Observed IMU rate, and whether it disagrees with imu_fixed_rate_hz enough
  // that the filter is integrating the wrong amount of time per step.
  double imu_rate_observed_hz    = -1.0;
  bool   imu_fixed_rate_mismatch = false;
  // What the receiver was measured to be while the wheels confirmed the robot
  // was parked, and the inflation that measurement earned. -1 before enough
  // parked fixes have been seen.
  //
  //   sigma_observed vs sigma_declared: is the receiver as good as it claims?
  //   correlation:    lag-1 autocorrelation of the parked fixes. Near 0 means
  //                   consecutive fixes are independent and averaging them is
  //                   worth what the filter assumes. Near 1 means they are
  //                   nearly the same error repeated, so averaging N of them
  //                   buys far less than sqrt(N) and the filter is otherwise
  //                   over-converging on a stationary robot.
  //   inflation:      what was actually applied, horizontal, after the cap.
  double gnss_parked_sigma_observed = -1.0;
  double gnss_parked_sigma_declared = -1.0;
  double gnss_parked_correlation    = 0.0;
  double gnss_parked_inflation      = 1.0;
  // True when ZUPT says parked but the GNSS fixes are moving in a straight line,
  // which means the wheel odometry is lying. Published so it is visible in a bag
  // rather than only in a log line nobody was watching.
  bool   zupt_parked_but_moving     = false;
  // True when the #145 bias check stood the parked inflation down for this fix.
  bool   gnss_parked_bias_standdown = false;
  // #151: how many times the post-blackout recovery inflation has actually FIRED, and
  // the largest sigma it asked for. On NCLT 2012-08-20 raising gnss.p_inflate_sigma 40x
  // moved ATE by 0.001 m, which said the mechanism was inert and there was no field to
  // confirm it from a bag. A recovery that silently never runs looks exactly like one
  // that runs and does not help.
  long   gnss_recovery_inflations = 0;
  // Re-anchor events, so a nav stack can tell a corrected pose from a diverged one.
  // A re-anchor is a deliberate position discontinuity: on NCLT 2012-08-20 one moved
  // the estimate 787 m and took the error from 798 m to 16.8 m. A consumer that cannot
  // see it happen has to treat it as divergence and chase it, which is the opposite of
  // what it should do. jump_m is the distance the state moved. A re-anchor moves
  // POSITION ONLY, so a consumer never sees a heading discontinuity from one: the yaw
  // reset that used to sit beside it was removed on 2026-10-18, having shown no
  // measurable benefit on NCLT, which cannot score heading at all.
  long   gnss_reanchors = 0;
  double gnss_reanchor_last_t = 0.0;
  double gnss_reanchor_last_jump_m = 0.0;
  // #151: the two flags that decide whether recovery can run at all.
  bool   gnss_reject_after_gap = false;
  int    gnss_consecutive_rejects_now = 0;
  double gnss_recovery_last_sigma = 0.0;
  double zupt_parked_straightness   = 0.0;
  double gnss_chi2_max = -1.0;
  double gnss_chi2_threshold = 0.0;
  int    gnss_chi2_samples = 0;
  GnssRejectionReason gnss_last_rejection_reason = GnssRejectionReason::NOT_PROCESSED;
  MagRejectionReason mag_last_rejection_reason = MagRejectionReason::NOT_PROCESSED;

  // Stale-measurement rejections from inter-sensor clock skew: this sensor's
  // stamps run more than max_measurement_delay behind the filter clock while
  // another sensor's stamps drive it ahead (sensors not on a common time base).
  // A climbing counter here means that sensor is NOT being fused at all and the
  // sensor drivers' clocks need fixing. These are not outliers: the data may be
  // perfect, it is the timestamps that disagree.
  int imu_stale_rejects     = 0;
  int encoder_stale_rejects = 0;
  int mag_stale_rejects     = 0;
  int hdg_stale_rejects     = 0;
};

class FusionCore {
public:
  explicit FusionCore(const FusionCoreConfig& config = FusionCoreConfig{});

  void init(const State& initial_state, double timestamp_seconds);

  // Runtime updater for the IMU lever arm: the ROS wrapper calls this
  // after auto-resolving base_frame -> imu_frame from TF. Cheap (one
  // struct copy) and only touches config_.imu.lever_arm.
  void set_imu_lever_arm(const sensors::ImuLeverArm& lever_arm);

  // IMU raw update (gyro + accel)
  void update_imu(
    double timestamp_seconds,
    double wx, double wy, double wz,
    double ax, double ay, double az
  );

  // IMU orientation update: for IMUs that publish full orientation
  // (BNO08x, VectorNav, Xsens, etc.)
  // Calling this validates heading via HeadingSource::IMU_ORIENTATION
  void update_imu_orientation(
    double timestamp_seconds,
    double roll, double pitch, double yaw,
    const double orientation_cov[9] = nullptr
  );

  // Encoder update
  // var_vx, var_vy, var_wz: message covariance variances (m/s)²
  // Pass -1.0 to use config params for that axis
  void update_encoder(
    double timestamp_seconds,
    double vx, double vy, double wz,
    double var_vx = -1.0,
    double var_vy = -1.0,
    double var_wz = -1.0
  );

  // GNSS position update: ENU frame
  bool update_gnss(
    double timestamp_seconds,
    const sensors::GnssFix& fix
  );

  // VSLAM pose update: 6-DOF position + orientation in local ENU frame.
  // Ignores the twist component of nav_msgs/Odometry entirely.
  // Returns true if accepted, false if rejected by the outlier gate.
  bool update_pose(
    double timestamp_seconds,
    const sensors::VslamPose& pose
  );

  // Non-holonomic ground constraint: fuses VZ=0 as a pseudo-measurement.
  // Call this every encoder update to prevent altitude drift in the UKF.
  // Only applies to wheeled ground robots; do not call for aerial vehicles.
  void update_ground_constraint(double timestamp_seconds);

  // Zero-velocity update (ZUPT): fuses [VX=0, VY=0, WZ=0] with tight noise
  // when the robot is stationary. Prevents IMU drift from corrupting velocity
  // states during standstill. Call this when encoder velocity is near zero.
  // noise_sigma: velocity uncertainty in m/s (default 0.01: very tight)
  void update_zupt(double timestamp_seconds, double noise_sigma = 0.01);

  // GNSS dual antenna heading update
  // Calling this validates heading via HeadingSource::DUAL_ANTENNA
  bool update_gnss_heading(
    double timestamp_seconds,
    const sensors::GnssHeading& heading
  );

  // Raw magnetometer heading update.
  // Applies hard/soft iron correction, tilt-compensates using current filter
  // roll/pitch, then fuses the resulting yaw as a 1-DOF UKF measurement.
  // Call this from a sensor_msgs/MagneticField subscriber callback.
  // Returns true if the measurement was accepted (passed chi2 gate).
  bool update_magnetometer(
    double timestamp_seconds,
    double mx, double my, double mz
  );

  const State&       get_state()      const;

  // Diagnostic passthrough: metres the last measurement update moved position.
  // See UKF::last_position_correction().
  double last_position_correction() const { return ukf_.last_position_correction(); }
  // Diagnostics only: run the predict step up to t with no measurement, so the
  // update that follows at the same t predicts nothing and its position change is
  // the update's alone. hardware/replay.cpp uses it to split motion into predict
  // and update; replay with it on is byte-identical to replay without it.
  void predict_only(double t) { predict_to(t); }
  FusionCoreStatus   get_status()     const;

  // Per-outcome tallies, indexed by static_cast<int>(the reason enum).
  // Counts every fix, accepted included, so "the gate never fired" and
  // "no fix ever arrived" are distinguishable. Reset by init() and reset().
  const std::array<OutcomeTally, GNSS_REJECTION_REASON_COUNT>&
    gnss_outcome_tally() const { return gnss_tally_; }
  const std::array<OutcomeTally, MAG_REJECTION_REASON_COUNT>&
    mag_outcome_tally() const { return mag_tally_; }
  const GnssFixDebug& get_gnss_debug() const { return gnss_debug_; }

  // The adapted GNSS position noise, and the nominal it started from. Exposed
  // because "the fix was accepted but weighted at nothing" and "the fix was
  // rejected" are different failures with different fixes, and they are
  // indistinguishable from the outside without this. adapt_R has no ceiling on
  // this channel: on the IMU channel the same code was measured at 1723x nominal.
  // How many times the filter has been re-anchored. Exposed so a test can assert
  // that it fired, and that it did NOT fire while GNSS was healthy.
  long gnss_reanchor_count() const { return reanchor_count_; }

  double gnss_r_scale_xy() const {
    const double nom = R_gnss_floor_(0,0);
    return nom > 0.0 ? R_gnss_(0,0) / nom : 1.0;
  }
  const MagnetometerDebug& get_magnetometer_debug() const { return mag_debug_; }
  void               reset();
  bool               is_initialized()    const { return initialized_; }
  bool               is_heading_valid()  const { return heading_validated_; }

  // What the filter can currently observe, and the manoeuvre that would fix the
  // rest. Cheap: reads P and a few flags, no iteration.
  ObservabilityReport observability() const;
  HeadingSource      heading_source()    const { return heading_source_; }

private:
  FusionCoreConfig config_;
  UKF              ukf_;
  bool             initialized_       = false;

  double last_timestamp_    = 0.0;
  double last_imu_time_     = -1.0;
  double last_encoder_time_ = -1.0;
  double last_gnss_time_    = -1.0;
  // Fix-to-fix continuity: the last few ACCEPTED fixes, oldest first, used to
  // predict where the next one should land.
  //
  // Only accepted fixes go in, so a REJECTED spike can never become the
  // reference that makes the next good fix look like a break. That was never the
  // whole problem though. A spike small enough to pass the limit still gets in,
  // and with a two-point extrapolation (px = x1 + (x1 - x2) * r) an error in the
  // newest reference point lands in the prediction multiplied by about two. So a
  // 1.5 m spike passed a 3 m limit and then threw the NEXT good fix over it:
  // measured on the 2026-09-07 rover log, the gate accepted the spike and
  // rejected the good fix after it, which is worse than not gating at all.
  //
  // A least-squares line over CONT_HISTORY points fixes that by arithmetic. For
  // five evenly spaced points extrapolating one step, the weight on the newest
  // is 0.8 rather than 2.0, so a spike that passes the limit can only move the
  // next prediction by 0.8 of itself and can no longer reach the limit. Five is
  // the smallest history where that holds: four gives exactly 1.0, which is
  // borderline, and three gives 1.33, which is not enough.
  static constexpr int CONT_HISTORY = 5;
  std::array<double, CONT_HISTORY> cont_x_{}, cont_y_{}, cont_t_{};
  int cont_n_ = 0;
  double last_vslam_time_   = -1.0;
  double last_mag_time_     = -1.0;
  int    update_count_      = 0;

  // ─── Adaptive noise covariance ───────────────────────────────────────────
  // Tracks a sliding window of innovations per sensor.
  // Estimates actual noise from innovation sequence.
  // Slowly adjusts R toward estimated value.

  // Generic innovation window: stores squared innovations per dimension
  template <int z_dim>
  struct InnovationWindow {
    using ZMatrix = Eigen::Matrix<double, z_dim, z_dim>;
    std::deque<Eigen::Matrix<double, z_dim, 1>> innovations;
    int max_size = 50;

    void push(const Eigen::Matrix<double, z_dim, 1>& nu) {
      innovations.push_back(nu);
      if ((int)innovations.size() > max_size)
        innovations.pop_front();
    }

    bool ready() const { return (int)innovations.size() >= max_size / 2; }

    // Estimate covariance from innovation window.
    // Includes the bias term (mean^2) so systematic offsets (e.g. GPS multipath
    // pushing fixes consistently in one direction) inflate R, not just random scatter.
    ZMatrix estimate_covariance() const {
      Eigen::Matrix<double, z_dim, 1> mean = Eigen::Matrix<double, z_dim, 1>::Zero();
      for (const auto& nu : innovations)
        mean += nu;
      mean /= (double)innovations.size();

      ZMatrix C = ZMatrix::Zero();
      for (const auto& nu : innovations) {
        Eigen::Matrix<double, z_dim, 1> d = nu - mean;
        C += d * d.transpose();
      }
      C /= (double)innovations.size();
      C += mean * mean.transpose();  // systematic bias term
      return C;
    }
  };

  InnovationWindow<sensors::IMU_DIM>              imu_innovations_;
  InnovationWindow<sensors::ENCODER_DIM>          encoder_innovations_;
  InnovationWindow<sensors::GNSS_POS_DIM>         gnss_innovations_;
  InnovationWindow<sensors::IMU_ORIENTATION_DIM>  imu_orient_innovations_;
  InnovationWindow<sensors::VSLAM_POSE_DIM>       vslam_innovations_;
  InnovationWindow<1>                             vz_innovations_;
  InnovationWindow<1>                             az_innovations_;

  // Current adaptive R estimates: start at config values, drift toward truth
  sensors::ImuNoiseMatrix             R_imu_;
  sensors::EncoderNoiseMatrix         R_encoder_;
  sensors::GnssPosNoiseMatrix         R_gnss_;
  sensors::ImuOrientationNoiseMatrix  R_imu_orient_;
  sensors::VslamPoseNoiseMatrix       R_vslam_;
  Eigen::Matrix<double, 1, 1>         R_vz_;   // body-frame vertical velocity constraint
  Eigen::Matrix<double, 1, 1>         R_az_;   // body-frame vertical accel constraint

  // Minimum R floors: adaptive R must never drop below the initially configured value.
  // A constant innovation bias (e.g. sim gravity != WGS84 gravity) has zero variance
  // after mean-subtraction and would otherwise drive R toward 1e-9, causing
  // K[position, accel] to explode and Z to drift at m/s rates.
  sensors::ImuNoiseMatrix             R_imu_floor_;
  sensors::EncoderNoiseMatrix         R_encoder_floor_;
  sensors::GnssPosNoiseMatrix         R_gnss_floor_;
  sensors::ImuOrientationNoiseMatrix  R_imu_orient_floor_;
  sensors::VslamPoseNoiseMatrix       R_vslam_floor_;
  Eigen::Matrix<double, 1, 1>         R_vz_floor_;
  Eigen::Matrix<double, 1, 1>         R_az_floor_;

  bool adaptive_initialized_ = false;

  // Outlier rejection counters: for status reporting
  int gnss_outliers_   = 0;
  int imu_outliers_    = 0;
  int enc_outliers_    = 0;
  int hdg_outliers_    = 0;
  int vslam_outliers_  = 0;
  int mag_outliers_    = 0;

  // Per-fix observability: updated on every update_gnss() call
  GnssFixDebug gnss_debug_;
  MagnetometerDebug mag_debug_;

  // Last accepted innovation norms per sensor: updated on each accepted update
  double last_gnss_innovation_norm_    = 0.0;
  double last_imu_innovation_norm_     = 0.0;
  double last_encoder_innovation_norm_ = 0.0;

  // Inertial coast mode tracking
  int  gnss_consecutive_rejects_ = 0;
  bool gnss_in_coast_            = false;
  // True while update_zupt owns the position noise scale, so only it undoes it.
  bool zupt_holds_pos_noise_     = false;
  // Largest Mahalanobis distance the GNSS gate has seen, and how many fixes it
  // has judged. Compare against outlier_threshold_gnss: a large ratio means the
  // gate cannot fire, which is invisible in any per-fix field.
  // Drop every parked-fix statistic. Called on init, on reset, and the moment
  // the wheels report motion, because a spread measured while stationary says
  // nothing about a receiver that is moving.
  void reset_parked_gnss_evidence();

  // Which GNSS solution type the parked-evidence window is accumulating. The error
  // process differs per mode (standalone, SBAS, DGNSS, RTK float, RTK fixed, PPP), so
  // a window that spans a mode switch is averaging two different processes and the
  // lag-1 correlation it reports describes neither. Suggested by a Septentrio
  // integrator on the ROS Discourse thread this estimator came from.
  sensors::GnssFixType parked_fix_type_ = sensors::GnssFixType::NO_FIX;

  // GNSS fixes seen while the wheels confirm the robot is parked. All of them
  // sample the same physical point, so their spread and how strongly one fix
  // predicts the next are direct measurements of the receiver, not estimates.
  double parked_fix_n_ = 0.0;
  std::array<double, 3> parked_fix_s_{};       // sum
  std::array<double, 3> parked_fix_ss_{};      // sum of squares
  std::array<double, 3> parked_fix_slag_{};    // sum of consecutive products
  std::array<double, 3> parked_fix_prev_{};
  bool   parked_fix_has_prev_ = false;
  double gnss_parked_sigma_observed_ = -1.0;
  double gnss_parked_sigma_declared_ = -1.0;
  double gnss_parked_correlation_    = 0.0;
  // #145: true when the bias check stood the parked inflation down for the last fix.
  // Stamp of the last fix RECEIVED, accepted or not (#151). Distinct from
  // last_gnss_time_, which is the last ACCEPTED fix. The difference is the whole
  // discriminator between an outage and a spike: during a spike fixes keep arriving on
  // cadence while none is accepted, so the gap to the last ACCEPTED fix grows without
  // limit and wrongly looks like an outage. The gap to the last RECEIVED fix stays at
  // the cadence, which is the physical truth.
  double last_gnss_rx_time_ = -1.0;
  // Gap to the previous RECEIVED fix, computed once per fix at entry.
  double gnss_rx_gap_ = 0.0;
  bool   gnss_parked_bias_standdown_ = false;
  long   gnss_recovery_inflations_ = 0;
  double gnss_recovery_last_sigma_ = 0.0;
  double gnss_parked_inflation_      = 1.0;
  // Straightness check on the parked fixes, see zupt_parked_motion_m.
  double parked_ref_x_ = 0.0, parked_ref_y_ = 0.0;
  double parked_path_len_ = 0.0;
  int    parked_seg_n_ = 0;
  bool   parked_moving_detected_ = false;
  double gnss_parked_straightness_ = 0.0;
  double imu_rate_prev_stamp_    = -1.0;
  double imu_rate_observed_sum_  = 0.0;
  int    imu_rate_observed_n_    = 0;
  double gnss_chi2_max_          = -1.0;
  int    gnss_chi2_samples_      = 0;
  // Persists the reason of the last rejected GNSS fix, for status reporting.
  GnssRejectionReason last_gnss_rejection_reason_ = GnssRejectionReason::NOT_PROCESSED;
  // Persists the reason of the last rejected magnetometer reading.
  MagRejectionReason last_mag_rejection_reason_ = MagRejectionReason::NOT_PROCESSED;
  std::array<OutcomeTally, GNSS_REJECTION_REASON_COUNT> gnss_tally_{};
  std::array<OutcomeTally, MAG_REJECTION_REASON_COUNT>  mag_tally_{};
  // Record the outcome sitting in gnss_debug_/mag_debug_ and stamp it. Called at
  // every terminal point so accepted and rejected fixes are both counted.
  void note_gnss_outcome(double timestamp_seconds);
  // Decides, on the first fix of a rejection sequence, whether it follows a
  // GNSS gap. Called from every gate that can start such a sequence.
  void note_rejection_cascade_start(double timestamp_seconds);
  // Re-admit GNSS when the filter, not the receiver, is the thing that is wrong.
  // Called from every gate that counts a rejection (#120).
  void maybe_inflate_for_recovery(const sensors::GnssPosMeasurement& innovation_pre);
  void note_mag_outcome(double timestamp_seconds);

  // Inter-sensor clock-skew protection. Raw per-stream stamps (recorded whether
  // or not the measurement was accepted, unlike last_*_time_ which only tracks
  // fused updates) let reject_stale_from_skew() tell a sensor that lags the
  // filter clock (its own stream still advances: skew, reject) from a genuine
  // time-base reset (its own stream jumped backward too: fall through and let
  // predict_to re-base). -1 = no history yet.
  double last_imu_raw_stamp_    = -1.0;
  double last_orient_raw_stamp_ = -1.0;
  double last_enc_raw_stamp_    = -1.0;
  double last_mag_raw_stamp_    = -1.0;
  double last_hdg_raw_stamp_    = -1.0;
  int imu_stale_rejects_     = 0;   // update_imu + update_imu_orientation combined
  int enc_stale_rejects_     = 0;
  int mag_stale_rejects_     = 0;
  int hdg_stale_rejects_     = 0;
  bool reject_stale_from_skew(double timestamp_seconds,
                              double& last_raw_stamp,
                              int& stale_counter);
  // Whether the current rejection sequence began after a GPS gap. Captured at
  // the first rejection of a sequence and used to gate rejection-triggered
  // coast so a continuous outlier (spike) cannot inflate P to defeat the gate.
  bool reject_after_gap_         = false;

  // A GNSS outage is not over because one fix was accepted.
  //
  // reject_after_gap_ is decided from the gap to the last ACCEPTED fix, and
  // after a blackout the filter can accept a fix that happens to land near its
  // own drifted estimate. That fix corrects nothing but it refreshes the clock,
  // so every later rejection sequence looks like it followed no gap, recovery is
  // never armed again, and the filter sits hundreds of metres out with a healthy
  // receiver in front of it. Measured in OneAcceptedFixMustNotDisarmRecovery:
  // one decoy fix, then 1 accepted and 1999 rejected, 690 m out at the end.
  //
  // So an outage stays latched until GNSS is demonstrably back, meaning several
  // fixes accepted in a row rather than one. A sustained spike cannot abuse
  // this, because the latch is only ever SET by a real gap.
  bool post_outage_unconfirmed_   = false;

  // Re-anchor buffer: recent fixes with the odometry distance at each, so the
  // consistency test can use a source the filter does not influence.
  struct ReanchorSample { double t, x, y, z, odom, fx, fy, sigma; };
  std::deque<ReanchorSample> reanchor_buf_;
  double reanchor_last_t_ = -1e18;
  std::deque<bool> reanchor_recent_;   // true = rejected, most recent at the back
  long   reanchor_count_  = 0;
  double reanchor_last_jump_ = 0.0;
  bool   maybe_reanchor(double timestamp_seconds);
  int  gnss_consecutive_accepts_  = 0;
  // Recovery mode: after a timeout-triggered coast, accept the first returning
  // GPS fix unconditionally (bypass chi2 gate). After 7+ minutes blind, dead
  // reckoning error can be hundreds of meters, far outside the chi2 gate.
  // Without this, coast mode inflates P but can't grow sigma fast enough to
  // accept the recovery fix, causing permanent GPS rejection.
  bool gnss_in_recovery_         = false;

  // Mahalanobis distance test
  template <int z_dim>
  bool is_outlier(
    const Eigen::Matrix<double, z_dim, 1>& innovation,
    const Eigen::Matrix<double, z_dim, z_dim>& S,
    double threshold
  ) const;

  void init_adaptive_R();

  template <int z_dim>
  // hph is the filter's own contribution H*P*H' to the innovation covariance.
  // Pass a zero matrix when it is not available; the subtraction is then a no-op
  // and only the ceiling applies.
  void adapt_R(
    Eigen::Matrix<double, z_dim, z_dim>& R,
    const Eigen::Matrix<double, z_dim, z_dim>& R_floor,
    InnovationWindow<z_dim>& window,
    const Eigen::Matrix<double, z_dim, 1>& innovation,
    bool enabled,
    const Eigen::Matrix<double, z_dim, z_dim>* hph = nullptr
  );

  // ─── State snapshot for delay compensation
  struct StateSnapshot {
    double timestamp;
    State  state;
    double last_imu_time;
    double last_encoder_time;
    double last_gnss_time;
  };

  std::deque<StateSnapshot> snapshot_buffer_;

  // IMU message buffer for full replay retrodiction
  // Every raw IMU message is stored so that when a delayed GNSS arrives,
  // we replay all intermediate IMU updates instead of one big predict(dt).
  struct ImuBufferEntry {
    double timestamp;
    double wx, wy, wz;
    double ax, ay, az;
    sensors::ImuNoiseMatrix R;
  };
  std::deque<ImuBufferEntry> imu_buffer_;

  // ─── Yaw rate sign agreement ─────────────────────────────────────────────
  // A rover ran for months with its gyro yaw rate inverted: the BNO085 in
  // UART-RVC mode reports yaw increasing clockwise while REP-103 is
  // counterclockwise positive. Both sensors were healthy, the encoders were
  // right, and the filter watched them contradict each other every cycle
  // without comment. The disagreement was noticed twice and blamed on the
  // wheels both times. Because imu.gyro_noise defaults far tighter than
  // encoder.yaw_noise, the filter leans on the gyro for heading, which is
  // exactly the sensor that was wrong.
  //
  // Only samples taken while genuinely turning count, so noise around zero
  // cannot vote, and the verdict needs to persist rather than fire on one
  // sample.
  double yaw_sign_imu_wz_        = 0.0;    // most recent IMU yaw rate
  double yaw_sign_imu_stamp_     = -1.0;
  double yaw_sign_imu_sum_       = 0.0;   // summed over disagreeing samples only
  double yaw_sign_enc_sum_       = 0.0;
  int    yaw_sign_votes_         = 0;     // samples where BOTH were turning
  int    yaw_sign_disagree_      = 0;     // of those, how many disagreed in sign
  bool   yaw_sign_conflict_      = false;
  void note_yaw_rate_sign(double stamp, double enc_wz);

  // Heading observability tracking
  bool          heading_validated_ = false;
  HeadingSource heading_source_    = HeadingSource::NONE;

  // For GPS track heading observability
  double last_gnss_x_     = 0.0;
  double last_gnss_y_     = 0.0;
  bool   gnss_pos_set_    = false;
  double distance_traveled_ = 0.0;

  // Reference position for GPS track heading fusion.
  // Updated only when a heading fusion fires, so displacement accumulates
  // across multiple GPS fixes until the baseline is large enough to be reliable.
  double last_hdg_fix_x_  = 0.0;
  double last_hdg_fix_y_  = 0.0;
  bool   hdg_fix_set_     = false;

  // True after the first GPS track heading fusion has successfully fired.
  // The chi2 gate for subsequent fusions is only applied once this is true.
  // Without this guard, update_distance_traveled() sets heading_validated_=true
  // at 5m (before the 7.5m baseline needed for a reliable bearing), causing
  // the chi2 gate to reject the very first heading fusion when the initial
  // heading error exceeds ~75 degrees.
  bool   gps_track_hdg_fused_ = false;

  // True if |yaw_rate| exceeded gps_track_heading_max_yaw_rate at any point
  // since last_hdg_fix_x_/y_ was last set. The GPS-track heading fusion
  // computes its bearing as atan2(dy, dx) over that whole displacement --
  // valid only if the path between the two points was roughly straight. A
  // turn inside the window makes atan2 return the chord direction across the
  // curve, not the robot's actual heading, and (because sigma_hdg depends
  // only on GPS noise vs. distance, not on path curvature) that wrong bearing
  // can still look "confident" enough to collapse the filter's own yaw
  // covariance onto it. Set from update_distance_traveled()'s existing
  // yaw_rate check; consumed and cleared in apply_gnss_update()'s heading
  // fusion block.
  bool   hdg_window_had_turn_ = false;

  // Signed raw-gyro angle accumulated across the current bearing window, radians.
  // Signed deliberately: a wheel crossing a stone rocks the robot one way and
  // back, so those cancel, while a real corner accumulates monotonically. That is
  // the whole reason this discriminates where an instantaneous rate cannot.
  // Reset wherever hdg_window_had_turn_ is cleared, because both mean "the window
  // starts again from here". Only maintained when
  // gps_track_heading_max_window_turn_deg > 0.
  double hdg_window_turn_rad_ = 0.0;
  // Stamp of the last IMU sample folded into hdg_window_turn_rad_, for dt.
  double hdg_turn_prev_t_ = -1.0;

  // Rolling accelerometer magnitude window for the ZUPT stationarity check.
  // 100 samples is one second at the 100 Hz these IMUs run at.
  static constexpr int ACC_WIN = 100;
  double acc_mag_[ACC_WIN] = {0.0};
  int    acc_n_ = 0;
  int    acc_i_ = 0;
  bool   zupt_blocked_by_imu_ = false;
  double accel_magnitude_std() const;

  // Outcome of the most recent encoder update (see EncoderRejectionReason).
  EncoderRejectionReason encoder_reason_ = EncoderRejectionReason::NOT_PROCESSED;
  double encoder_chi2_ = -1.0;
  ImuRejectionReason     imu_reason_     = ImuRejectionReason::NOT_PROCESSED;
  double                 imu_chi2_       = -1.0;
  VslamRejectionReason   vslam_reason_   = VslamRejectionReason::NOT_PROCESSED;
  double                 vslam_chi2_     = -1.0;
  HeadingRejectionReason heading_reason_ = HeadingRejectionReason::NOT_PROCESSED;
  double                 heading_chi2_   = -1.0;

  // Continuity threshold learned from the receiver (see GnssParams::continuity_auto).
  //
  // 100, chosen by measurement rather than feel. At 1 Hz, which is what every
  // consumer receiver in this project's field logs actually runs at, this is 100
  // seconds before the gate can protect anything, so the number is a direct
  // trade between arming early and learning enough. Swept over six 2026-09 rover
  // logs, counting how many runs the gate ever armed on and how many good fixes
  // it then rejected:
  //
  //     N=40   5 of 6 logs armed, 2 good fixes rejected
  //     N=60   5 of 6 logs armed, 2 good fixes rejected
  //     N=100  5 of 6 logs armed, 0 rejected
  //     N=200  3 of 6 logs armed, 0 rejected
  //
  // 200 was the first guess and it left half the runs with no gate at all. Below
  // 100 the learning window can fall entirely inside a quiet stretch and set a
  // threshold the same receiver later exceeds honestly. The one log that never
  // arms at 100 is 41 fixes long, and nothing sensible would arm on that.
  static constexpr int CONT_LEARN_N = 100;

  // Fix-to-fix segments needed before the parked straightness figure means
  // anything. With one segment it is exactly 1.00 by construction: the
  // displacement and the path are the same line. See zupt_parked_motion_m.
  static constexpr int kParkedMotionMinSegments = 10;
  double cont_learn_max_ = 0.0;
  int    cont_learn_n_   = 0;
  double cont_learned_m_ = 0.0;   // 0 = not learned yet

  // GPS-track cross-check against whichever absolute heading source is in use.
  // Kept separate from the fusion path's reference above, because the two never
  // run at the same time and mixing their windows would compare a bearing to a
  // baseline that a different code path had already consumed.
  static constexpr int XCHK_HISTORY = 16;
  double xchk_ref_x_ = 0.0;
  double xchk_ref_y_ = 0.0;
  bool   xchk_ref_set_ = false;
  double xchk_diff_deg_[XCHK_HISTORY] = {0.0};
  int    xchk_n_ = 0;
  int    xchk_i_ = 0;
  double xchk_median_deg() const;

  // Returns heading 1-sigma in radians computed from P via quaternion-to-yaw Jacobian.
  double compute_heading_sigma_rad() const;

  void predict_to(double timestamp_seconds);
  bool apply_gnss_update(double timestamp_seconds, const sensors::GnssFix& fix);
  void save_snapshot();
  bool apply_delayed_measurement(
    double measurement_timestamp,
    const std::function<void()>& apply_fn
  );
  void update_distance_traveled(double x, double y, double pre_update_speed = -1.0);

  // Reference endpoint for the GNSS rotation heading bootstrap. yaw_sigma is stored
  // alongside yaw because the uncertainty of the window's delta_yaw is the filter's
  // own, not a constant.
  struct GpsRotationHeadingWindow {
    bool            set                = false;
    double          timestamp          = 0.0;
    double          fix_x              = 0.0;
    double          fix_y              = 0.0;
    Eigen::Matrix2d fix_cov            = Eigen::Matrix2d::Identity();
    double          yaw                = 0.0;
    double          yaw_sigma          = 0.0;
    double          encoder_distance   = 0.0;
  };

  // Has anything that CAN observe the yaw gyro bias actually fired?
  //
  // A tight prior is not an observation, and that distinction cost a wrong verdict
  // once already on heading. With a tight bias prior the bias barely moves, so there
  // is little covariance to correlate, and a correlation-only test reads that as
  // observability: measured r = -0.37 at a 1e-5 prior while the pair was still
  // structurally free. Only zupt_measurement_function (z = WZ, no bias term) and an
  // absolute heading can actually separate the pair, so this records whether one of
  // them has fused.
  bool                     gyro_bias_observed_ = false;

  TimeOffsetEstimator      time_offset_est_;
  TimeOffsetEstimator::Result time_offset_last_{};
  double                   time_offset_last_eval_ = -1.0;

  GpsRotationHeadingWindow gps_rotation_hdg_window_;
  bool   gps_rotation_hdg_fused_ = false;
  double last_heading_sigma_     = 0.0;

  // Path length integrated from the ENCODER, not from GNSS fix positions.
  // distance_traveled_ is fed fix.x/fix.y, so when the antenna sweeps an arc it
  // counts that arc as travel. The rotation bootstrap needs the opposite: it has
  // to know the base stayed put while the antenna moved, so it cannot use a
  // counter that the arc itself advances.
  double encoder_distance_ = 0.0;

  bool try_fuse_gps_rotation_heading(
    double timestamp_seconds, const sensors::GnssFix& fix,
    const sensors::GnssPosNoiseMatrix& R_meas);
  void reset_gps_rotation_heading_window(
    double timestamp_seconds, const sensors::GnssFix& fix,
    const sensors::GnssPosNoiseMatrix& R_meas);
};

} // namespace fusioncore
