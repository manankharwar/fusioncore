#include "fusioncore/fusioncore.hpp"
#include "fusioncore/sensors/imu.hpp"
#include <stdexcept>
#include <cmath>
#include <limits>
#include <algorithm>

namespace fusioncore {

namespace {
// Wrap to (-pi, pi]. UKF::normalize_angle is private, and this is the only place in
// this translation unit that needs it.
inline double wrap_pi(double a) { return std::atan2(std::sin(a), std::cos(a)); }
}  // namespace


// ─── Adaptive noise covariance implementation ─────────────────────────────

// ─── Mahalanobis outlier rejection ────────────────────────────────────────

template <int z_dim>
bool FusionCore::is_outlier(
  const Eigen::Matrix<double, z_dim, 1>& innovation,
  const Eigen::Matrix<double, z_dim, z_dim>& S,
  double threshold) const
{
  // Mahalanobis distance squared: d² = νᵀ · S⁻¹ · ν
  // Use LDLT decomposition: numerically stable when S is near-singular.
  double d2 = innovation.dot(S.ldlt().solve(innovation));
  return d2 > threshold;
}

// Explicit instantiations
template bool FusionCore::is_outlier<2>(
  const Eigen::Matrix<double, 2, 1>&,
  const Eigen::Matrix<double, 2, 2>&,
  double) const;

template bool FusionCore::is_outlier<1>(
  const Eigen::Matrix<double, 1, 1>&,
  const Eigen::Matrix<double, 1, 1>&,
  double) const;

template bool FusionCore::is_outlier<3>(
  const Eigen::Matrix<double, 3, 1>&,
  const Eigen::Matrix<double, 3, 3>&,
  double) const;

template bool FusionCore::is_outlier<6>(
  const Eigen::Matrix<double, 6, 1>&,
  const Eigen::Matrix<double, 6, 6>&,
  double) const;

void FusionCore::init_adaptive_R() {
  R_imu_         = sensors::imu_noise_matrix(config_.imu);
  R_encoder_     = sensors::encoder_noise_matrix(config_.encoder);
  R_gnss_        = sensors::GnssPosNoiseMatrix::Identity();  // will be set per-fix
  R_imu_orient_  = sensors::imu_orientation_noise_matrix(sensors::ImuOrientationParams{});
  R_vslam_       = sensors::vslam_pose_noise_matrix(config_.vslam, sensors::VslamPose{});

  R_vz_(0,0) = config_.ground_constraint_vz_sigma * config_.ground_constraint_vz_sigma;
  R_az_(0,0) = config_.ground_constraint_az_sigma * config_.ground_constraint_az_sigma;

  // Save floors: adaptive R must never drop below the initially configured sensor noise.
  R_imu_floor_        = R_imu_;
  R_encoder_floor_    = R_encoder_;
  R_gnss_floor_       = R_gnss_;
  R_imu_orient_floor_ = R_imu_orient_;
  R_vslam_floor_      = R_vslam_;
  R_vz_floor_         = R_vz_;
  R_az_floor_         = R_az_;

  imu_innovations_.max_size         = config_.adaptive_window;
  encoder_innovations_.max_size     = config_.adaptive_window;
  gnss_innovations_.max_size        = config_.adaptive_window;
  imu_orient_innovations_.max_size  = config_.adaptive_window;
  vslam_innovations_.max_size       = config_.adaptive_window;
  vz_innovations_.max_size          = config_.adaptive_window;
  az_innovations_.max_size          = config_.adaptive_window;

  adaptive_initialized_ = true;
}

template <int z_dim>
void FusionCore::adapt_R(
  Eigen::Matrix<double, z_dim, z_dim>& R,
  const Eigen::Matrix<double, z_dim, z_dim>& R_floor,
  InnovationWindow<z_dim>& window,
  const Eigen::Matrix<double, z_dim, 1>& innovation,
  bool enabled,
  const Eigen::Matrix<double, z_dim, z_dim>* hph)
{
  window.push(innovation);

  if (!enabled || !window.ready()) return;

  // Estimate actual noise covariance from innovation window
  auto C_hat = window.estimate_covariance();

  // The innovation covariance is H*P*H' + R, so the window on its own is NOT an
  // estimate of R. Assigning it straight in double counts the filter's own
  // uncertainty and makes a large P inflate R, which widens the gate, which keeps
  // P large. Subtract the filter's share when the caller can supply it.
  if (config_.adaptive_subtract_hph && hph != nullptr) {
    C_hat -= *hph;
  }

  // Slow exponential moving average toward estimated value
  // R_(k+1) = (1 - alpha) * R_k + alpha * C_hat
  R = (1.0 - config_.adaptive_alpha) * R + config_.adaptive_alpha * C_hat;

  // Guard: R must never drop below the initially configured sensor noise.
  // A constant innovation bias (e.g. sim gravity ≠ WGS84 gravity) has zero
  // variance after mean-subtraction and would otherwise drive R toward 1e-9,
  // causing K[position, accel] to explode and Z to drift at m/s rates.
  for (int i = 0; i < z_dim; ++i) {
    if (R(i,i) < R_floor(i,i)) R(i,i) = R_floor(i,i);
  }

  // Ceiling. Without one this is bounded below and unbounded above, so a wrong
  // filter grows its own R until the gate stops protecting it. Measured at 1723x
  // nominal on NCLT 2013-04-05. See FusionCoreConfig::adaptive_r_max_scale.
  if (config_.adaptive_r_max_scale > 0.0) {
    for (int i = 0; i < z_dim; ++i) {
      const double ceil_i = R_floor(i,i) * config_.adaptive_r_max_scale;
      if (R(i,i) > ceil_i) R(i,i) = ceil_i;
    }
  }
}

FusionCore::FusionCore(const FusionCoreConfig& config)
  : config_(config), ukf_(config.ukf)
{
  if (config.motion_model) {
    ukf_.set_motion_model(config.motion_model);
  }
}

void FusionCore::set_imu_lever_arm(const sensors::ImuLeverArm& lever_arm) {
  config_.imu.lever_arm = lever_arm;
}

void FusionCore::init(const State& initial_state, double timestamp_seconds) {
  ukf_.init(initial_state);
  last_timestamp_    = timestamp_seconds;
  last_imu_time_     = -1.0;
  last_encoder_time_ = -1.0;
  last_gnss_time_    = -1.0;
  last_mag_time_     = -1.0;
  update_count_      = 0;
  initialized_       = true;

  // Reset heading observability
  heading_validated_ = false;
  heading_source_    = HeadingSource::NONE;
  gnss_pos_set_      = false;
  distance_traveled_ = 0.0;
  encoder_distance_  = 0.0;
  last_gnss_x_       = 0.0;
  last_gnss_y_       = 0.0;
  hdg_fix_set_          = false;
  last_hdg_fix_x_       = 0.0;
  last_hdg_fix_y_       = 0.0;
  gps_track_hdg_fused_  = false;
  hdg_window_had_turn_  = false;
  hdg_window_turn_rad_  = 0.0;
  hdg_turn_prev_t_      = -1.0;
  xchk_ref_set_         = false;
  acc_n_                = 0;
  acc_i_                = 0;
  zupt_blocked_by_imu_  = false;
  post_outage_unconfirmed_ = false;
  gnss_consecutive_accepts_ = 0;
  encoder_reason_       = EncoderRejectionReason::NOT_PROCESSED;
  imu_reason_           = ImuRejectionReason::NOT_PROCESSED;
  imu_chi2_             = -1.0;
  vslam_reason_         = VslamRejectionReason::NOT_PROCESSED;
  vslam_chi2_           = -1.0;
  heading_reason_       = HeadingRejectionReason::NOT_PROCESSED;
  heading_chi2_         = -1.0;
  encoder_chi2_         = -1.0;
  cont_learn_max_       = 0.0;
  cont_learn_n_         = 0;
  cont_learned_m_       = 0.0;
  xchk_n_               = 0;
  xchk_i_               = 0;

  // Reset snapshot buffer
  snapshot_buffer_.clear();
  imu_buffer_.clear();

  // Reset coast mode state
  gnss_consecutive_rejects_ = 0;
  gnss_in_coast_            = false;
  gnss_in_recovery_         = false;
  reject_after_gap_         = false;
  last_gnss_rx_time_        = -1.0;
  gnss_rx_gap_              = 0.0;
  gnss_recovery_inflations_ = 0;
  gnss_recovery_last_sigma_ = 0.0;
  ukf_.set_position_noise_scale(1.0);
  ukf_.set_gyro_bias_noise_scale(1.0);

  // Reset observability state
  gnss_debug_                    = GnssFixDebug{};
  mag_debug_                     = MagnetometerDebug{};
  last_gnss_rejection_reason_    = GnssRejectionReason::NOT_PROCESSED;
  gnss_tally_.fill(OutcomeTally{});
  mag_tally_.fill(OutcomeTally{});
  zupt_holds_pos_noise_ = false;
  gnss_chi2_max_ = -1.0;
  gnss_chi2_samples_ = 0;
  imu_rate_observed_sum_ = 0.0;
  imu_rate_observed_n_ = 0;
  imu_rate_prev_stamp_ = -1.0;
  reset_parked_gnss_evidence();
  cont_n_ = 0;
  last_mag_rejection_reason_     = MagRejectionReason::NOT_PROCESSED;
  last_gnss_innovation_norm_     = 0.0;
  last_imu_innovation_norm_      = 0.0;
  last_encoder_innovation_norm_  = 0.0;

  // Reset clock-skew tracking
  last_imu_raw_stamp_    = -1.0;
  last_orient_raw_stamp_ = -1.0;
  last_enc_raw_stamp_    = -1.0;
  last_mag_raw_stamp_    = -1.0;
  last_hdg_raw_stamp_    = -1.0;
  imu_stale_rejects_ = 0;
  enc_stale_rejects_ = 0;
  mag_stale_rejects_ = 0;
  hdg_stale_rejects_ = 0;

  // Initialize adaptive noise matrices
  init_adaptive_R();
}

void FusionCore::reset_parked_gnss_evidence() {
  parked_fix_n_ = 0.0;
  parked_fix_s_.fill(0.0);
  parked_fix_ss_.fill(0.0);
  parked_fix_slag_.fill(0.0);
  parked_fix_prev_.fill(0.0);
  parked_fix_has_prev_ = false;
  gnss_parked_sigma_observed_ = -1.0;
  gnss_parked_sigma_declared_ = -1.0;
  gnss_parked_correlation_    = 0.0;
  gnss_parked_inflation_      = 1.0;
  parked_ref_x_ = parked_ref_y_ = 0.0;
  parked_path_len_ = 0.0;
  parked_fix_type_ = sensors::GnssFixType::NO_FIX;
  parked_seg_n_ = 0;
}

void FusionCore::reset() {
  initialized_       = false;
  last_timestamp_    = 0.0;
  last_imu_time_     = -1.0;
  last_encoder_time_ = -1.0;
  last_gnss_time_    = -1.0;
  last_vslam_time_   = -1.0;
  last_mag_time_     = -1.0;
  update_count_      = 0;
  heading_validated_ = false;
  heading_source_    = HeadingSource::NONE;
  gnss_pos_set_      = false;
  distance_traveled_ = 0.0;
  encoder_distance_  = 0.0;
  hdg_fix_set_          = false;
  last_hdg_fix_x_       = 0.0;
  last_hdg_fix_y_       = 0.0;
  gps_track_hdg_fused_  = false;
  hdg_window_had_turn_  = false;
  hdg_window_turn_rad_  = 0.0;
  hdg_turn_prev_t_      = -1.0;
  xchk_ref_set_         = false;
  acc_n_                = 0;
  acc_i_                = 0;
  zupt_blocked_by_imu_  = false;
  post_outage_unconfirmed_ = false;
  gnss_consecutive_accepts_ = 0;
  encoder_reason_       = EncoderRejectionReason::NOT_PROCESSED;
  imu_reason_           = ImuRejectionReason::NOT_PROCESSED;
  imu_chi2_             = -1.0;
  vslam_reason_         = VslamRejectionReason::NOT_PROCESSED;
  vslam_chi2_           = -1.0;
  heading_reason_       = HeadingRejectionReason::NOT_PROCESSED;
  heading_chi2_         = -1.0;
  encoder_chi2_         = -1.0;
  cont_learn_max_       = 0.0;
  cont_learn_n_         = 0;
  cont_learned_m_       = 0.0;
  xchk_n_               = 0;
  xchk_i_               = 0;
  snapshot_buffer_.clear();
  imu_buffer_.clear();
  gnss_consecutive_rejects_ = 0;
  gnss_in_coast_            = false;
  gnss_in_recovery_         = false;
  reject_after_gap_         = false;
  last_gnss_rx_time_        = -1.0;
  gnss_rx_gap_              = 0.0;
  gnss_recovery_inflations_ = 0;
  gnss_recovery_last_sigma_ = 0.0;
  ukf_.set_position_noise_scale(1.0);
  ukf_.set_gyro_bias_noise_scale(1.0);

  gnss_debug_                   = GnssFixDebug{};
  mag_debug_                    = MagnetometerDebug{};
  last_gnss_rejection_reason_   = GnssRejectionReason::NOT_PROCESSED;
  gnss_tally_.fill(OutcomeTally{});
  mag_tally_.fill(OutcomeTally{});
  zupt_holds_pos_noise_ = false;
  gnss_chi2_max_ = -1.0;
  gnss_chi2_samples_ = 0;
  imu_rate_observed_sum_ = 0.0;
  imu_rate_observed_n_ = 0;
  imu_rate_prev_stamp_ = -1.0;
  reset_parked_gnss_evidence();
  cont_n_ = 0;
  last_mag_rejection_reason_    = MagRejectionReason::NOT_PROCESSED;
  last_gnss_innovation_norm_    = 0.0;
  last_imu_innovation_norm_     = 0.0;
  last_encoder_innovation_norm_ = 0.0;

  last_imu_raw_stamp_    = -1.0;
  last_orient_raw_stamp_ = -1.0;
  last_enc_raw_stamp_    = -1.0;
  last_mag_raw_stamp_    = -1.0;
  last_hdg_raw_stamp_    = -1.0;
  imu_stale_rejects_ = 0;
  enc_stale_rejects_ = 0;
  mag_stale_rejects_ = 0;
  hdg_stale_rejects_ = 0;
}

void FusionCore::save_snapshot() {
  StateSnapshot snap;
  snap.timestamp        = last_timestamp_;
  snap.state            = ukf_.state();
  snap.last_imu_time    = last_imu_time_;
  snap.last_encoder_time = last_encoder_time_;
  snap.last_gnss_time   = last_gnss_time_;

  snapshot_buffer_.push_back(snap);

  // Keep buffer bounded
  while ((int)snapshot_buffer_.size() > config_.snapshot_buffer_size) {
    snapshot_buffer_.pop_front();
  }
}

// Apply a measurement that arrived late.
// Finds the closest snapshot before measurement_timestamp,
// restores that state, calls apply_fn (which does predict_to + update),
// then re-predicts forward to the current time.
//
// Returns false if the measurement is too old or no snapshots exist.
bool FusionCore::apply_delayed_measurement(
  double measurement_timestamp,
  const std::function<void()>& apply_fn
) {
  if (snapshot_buffer_.empty()) return false;

  double delay = last_timestamp_ - measurement_timestamp;

  // Too old: drop it
  if (delay > config_.max_measurement_delay) return false;

  // Not actually delayed: apply normally
  if (delay <= 0.0) {
    apply_fn();
    return true;
  }

  // Fix 7: copy snapshot by value: raw pointer into std::deque is invalidated
  // by any push_back/pop_front between pointer capture and use.
  StateSnapshot best_snap;
  bool found = false;
  for (auto it = snapshot_buffer_.rbegin(); it != snapshot_buffer_.rend(); ++it) {
    if (it->timestamp <= measurement_timestamp) {
      best_snap = *it;
      found = true;
      break;
    }
  }
  if (!found) {
    best_snap = snapshot_buffer_.front();
  }

  // Save current state to restore after re-prediction
  double current_time     = last_timestamp_;
  double current_imu      = last_imu_time_;
  double current_encoder  = last_encoder_time_;
  double current_gnss     = last_gnss_time_;

  // Roll back to snapshot
  ukf_.init(best_snap.state);
  last_timestamp_     = best_snap.timestamp;
  last_imu_time_      = best_snap.last_imu_time;
  last_encoder_time_  = best_snap.last_encoder_time;
  last_gnss_time_     = best_snap.last_gnss_time;

  // Apply the delayed measurement (predict_to inside apply_fn handles timing)
  apply_fn();

  // ── Full IMU replay retrodiction ──────────────────────────────────────────
  // Instead of one big predict(dt), replay every buffered IMU message
  // between the snapshot time and current_time in chronological order.
  // This correctly evolves the state through all intermediate dynamics.
  double replay_start = last_timestamp_;
  bool replayed_any   = false;

  for (const auto& imu : imu_buffer_) {
    if (imu.timestamp <= replay_start) continue;
    if (imu.timestamp >  current_time) break;

    double dt = imu.timestamp - last_timestamp_;
    if (dt > config_.min_dt && dt <= config_.max_dt) {
      ukf_.predict(dt);
      last_timestamp_ = imu.timestamp;

      // Re-apply the IMU measurement so the filter sees the real dynamics.
      // Pick the same measurement function as update_imu() to keep the
      // replay consistent with the original update (lever-arm aware when
      // the IMU is offset from base_link).
      sensors::ImuMeasurement z;
      z[0] = imu.wx; z[1] = imu.wy; z[2] = imu.wz;
      z[3] = imu.ax; z[4] = imu.ay; z[5] = imu.az;
      auto h_imu_replay = !config_.imu.lever_arm.is_zero()
        ? sensors::imu_measurement_function_with_lever_arm(config_.imu.lever_arm)
        : std::function<sensors::ImuMeasurement(const StateVector&)>(
            sensors::imu_measurement_function);
      ukf_.update<sensors::IMU_DIM>(z, h_imu_replay, imu.R);
      replayed_any = true;
    }
  }

  // If no IMU messages were in the buffer, fall back to single predict step
  if (!replayed_any) {
    double dt = current_time - last_timestamp_;
    if (dt > config_.min_dt && dt <= config_.max_dt) {
      ukf_.predict(dt);
    }
  }

  last_timestamp_    = current_time;
  last_imu_time_     = current_imu;
  last_encoder_time_ = current_encoder;
  last_gnss_time_    = current_gnss;

  return true;
}

const char* excitation_instruction(ExcitationManoeuvre m) {
  switch (m) {
    case ExcitationManoeuvre::NONE:
      return "nothing needed: heading, gyro bias and lever arm are all observable";
    case ExcitationManoeuvre::DRIVE_STRAIGHT:
      return "drive straight for 10 m or more at over 0.2 m/s without turning. GNSS "
             "track heading is the bearing between two fixes, so its uncertainty is "
             "roughly (GNSS sigma / distance travelled): at a 3 m sigma, 5 m of "
             "travel is more than a radian and 7.5 m is where it first becomes usable";
    case ExcitationManoeuvre::TURN_IN_PLACE_FAST:
      return "turn in place through at least 60 degrees at 1 rad/s or more, without "
             "translating. It must be BRISK: yaw 1-sigma grows about 0.2 rad/s while "
             "turning with an IMU feeding and 0.3 rad/s on encoder alone, so a slow "
             "turn loses track of its own rotation before it has swept enough arc, "
             "and the bootstrap correctly declines. Needs a non-zero GNSS lever arm "
             "and an RTK-grade receiver";
    case ExcitationManoeuvre::FIGURE_EIGHT:
      return "drive two figure-eights, each loop 5 m or wider, at 0.5 m/s or more, "
             "STOPPING for a few seconds at each crossing. The straight segments give "
             "GNSS track heading and the stops are what make the gyro bias observable. "
             "The turns themselves do NOT separate the yaw rate from its bias: that "
             "was measured, and a figure-eight driven without stopping leaves the bias "
             "exactly as wrong as driving in a circle does";
    case ExcitationManoeuvre::STOP_AND_WAIT:
      return "stop completely with the wheels still. Two seconds is enough and ten is "
             "comfortable. This is the ONLY thing that makes the yaw gyro bias "
             "observable: ZUPT asserts WZ = 0 with no bias term, which turns the gyro "
             "reading into a direct measurement of the bias. Measured on a true rate "
             "of 0.6 rad/s with a true bias of 0.05: without a stop the filter splits "
             "them 0.50 / 0.15 and yaw integrates at 85% of truth, and after a stop it "
             "recovers 0.60 / 0.05 exactly and yaw reaches 100.1%";
  }
  return "unknown manoeuvre";
}

const char* observability_name(Observability o) {
  switch (o) {
    case Observability::UNKNOWN:      return "UNKNOWN";
    case Observability::UNOBSERVABLE: return "UNOBSERVABLE";
    case Observability::MARGINAL:     return "MARGINAL";
    case Observability::OBSERVABLE:   return "OBSERVABLE";
  }
  return "?";
}

// ---------------------------------------------------------------------------
// Names for the public enums. See the declarations in fusioncore.hpp.
//
// No switch here has a default case, and -Wswitch is an error for this block, so
// an enumerator added without a name stops the build instead of being reported
// under the fallback. The fallback is only reachable with a value that is not an
// enumerator at all, e.g. one cast from a corrupted integer.
// ---------------------------------------------------------------------------
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wswitch"
#endif

namespace sensors {
const char* to_string(GnssFixType t) {
  switch (t) {
    case GnssFixType::NO_FIX:    return "NO_FIX";
    case GnssFixType::GPS_FIX:   return "GPS_FIX";
    case GnssFixType::DGPS_FIX:  return "DGPS_FIX";
    case GnssFixType::RTK_FLOAT: return "RTK_FLOAT";
    case GnssFixType::RTK_FIXED: return "RTK_FIXED";
  }
  return "INVALID";
}
}  // namespace sensors

const char* to_string(HeadingSource s) {
  switch (s) {
    case HeadingSource::NONE:            return "NONE";
    case HeadingSource::DUAL_ANTENNA:    return "DUAL_ANTENNA";
    case HeadingSource::IMU_ORIENTATION: return "IMU_ORIENTATION";
    case HeadingSource::GPS_TRACK:       return "GPS_TRACK";
    case HeadingSource::MAGNETOMETER:    return "MAGNETOMETER";
    case HeadingSource::GPS_ROTATION:    return "GPS_ROTATION";
  }
  return "INVALID";
}

const char* to_string(GnssRejectionReason r) {
  switch (r) {
    case GnssRejectionReason::NOT_PROCESSED:    return "NOT_PROCESSED";
    case GnssRejectionReason::ACCEPTED:         return "ACCEPTED";
    case GnssRejectionReason::FIX_TYPE_LOW:     return "FIX_TYPE_LOW";
    case GnssRejectionReason::HDOP_HIGH:        return "HDOP_HIGH";
    case GnssRejectionReason::VDOP_HIGH:        return "VDOP_HIGH";
    case GnssRejectionReason::MIN_SATS:         return "MIN_SATS";
    case GnssRejectionReason::CHI2_FAILED:      return "CHI2_FAILED";
    case GnssRejectionReason::DELAY_TOO_LARGE:  return "DELAY_TOO_LARGE";
    case GnssRejectionReason::IMPLAUSIBLE_JUMP: return "IMPLAUSIBLE_JUMP";
    case GnssRejectionReason::SIGMA_XY_HIGH:    return "SIGMA_XY_HIGH";
    case GnssRejectionReason::SIGMA_Z_HIGH:     return "SIGMA_Z_HIGH";
    case GnssRejectionReason::CONTINUITY_BREAK: return "CONTINUITY_BREAK";
    case GnssRejectionReason::NOT_FINITE:       return "NOT_FINITE";
    case GnssRejectionReason::QUALITY_OTHER:    return "QUALITY_OTHER";
  }
  return "INVALID";
}

const char* to_string(TrackHeadingState s) {
  switch (s) {
    case TrackHeadingState::NOT_ATTEMPTED:     return "NOT_ATTEMPTED";
    case TrackHeadingState::FUSED:             return "FUSED";
    case TrackHeadingState::STRONGER_SOURCE:   return "STRONGER_SOURCE";
    case TrackHeadingState::MOTION_UNSUITABLE: return "MOTION_UNSUITABLE";
    case TrackHeadingState::BASELINE_SHORT:    return "BASELINE_SHORT";
    case TrackHeadingState::SIGMA_HIGH:        return "SIGMA_HIGH";
    case TrackHeadingState::CHI2_FAILED:       return "CHI2_FAILED";
    case TrackHeadingState::WINDOW_HAD_TURN:   return "WINDOW_HAD_TURN";
  }
  return "INVALID";
}

const char* to_string(EncoderRejectionReason r) {
  switch (r) {
    case EncoderRejectionReason::NOT_PROCESSED: return "NOT_PROCESSED";
    case EncoderRejectionReason::ACCEPTED:      return "ACCEPTED";
    case EncoderRejectionReason::CHI2_FAILED:   return "CHI2_FAILED";
    case EncoderRejectionReason::NOT_FINITE:    return "NOT_FINITE";
  }
  return "INVALID";
}

const char* to_string(ImuRejectionReason r) {
  switch (r) {
    case ImuRejectionReason::NOT_PROCESSED:    return "NOT_PROCESSED";
    case ImuRejectionReason::ACCEPTED:         return "ACCEPTED";
    case ImuRejectionReason::CHI2_RATE:        return "CHI2_RATE";
    case ImuRejectionReason::CHI2_ROLL_PITCH:  return "CHI2_ROLL_PITCH";
    case ImuRejectionReason::CHI2_ORIENTATION: return "CHI2_ORIENTATION";
    case ImuRejectionReason::NOT_FINITE:       return "NOT_FINITE";
  }
  return "INVALID";
}

const char* to_string(VslamRejectionReason r) {
  switch (r) {
    case VslamRejectionReason::NOT_PROCESSED: return "NOT_PROCESSED";
    case VslamRejectionReason::ACCEPTED:      return "ACCEPTED";
    case VslamRejectionReason::CHI2_FAILED:   return "CHI2_FAILED";
    case VslamRejectionReason::NOT_FINITE:    return "NOT_FINITE";
  }
  return "INVALID";
}

const char* to_string(HeadingRejectionReason r) {
  switch (r) {
    case HeadingRejectionReason::NOT_PROCESSED: return "NOT_PROCESSED";
    case HeadingRejectionReason::ACCEPTED:      return "ACCEPTED";
    case HeadingRejectionReason::CHI2_FAILED:   return "CHI2_FAILED";
    case HeadingRejectionReason::NOT_FINITE:    return "NOT_FINITE";
  }
  return "INVALID";
}

const char* to_string(MagRejectionReason r) {
  switch (r) {
    case MagRejectionReason::NOT_PROCESSED:   return "NOT_PROCESSED";
    case MagRejectionReason::ACCEPTED:        return "ACCEPTED";
    case MagRejectionReason::CHI2_FAILED:     return "CHI2_FAILED";
    case MagRejectionReason::FIELD_MAGNITUDE: return "FIELD_MAGNITUDE";
    case MagRejectionReason::NOT_FINITE:      return "NOT_FINITE";
  }
  return "INVALID";
}

const char* to_string(SensorHealth h) {
  switch (h) {
    case SensorHealth::OK:       return "OK";
    case SensorHealth::STALE:    return "STALE";
    case SensorHealth::NOT_INIT: return "NOT_INIT";
  }
  return "INVALID";
}

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

ObservabilityReport FusionCore::observability() const {
  ObservabilityReport r;
  if (!initialized_) return r;             // everything stays UNKNOWN

  const State& s = ukf_.state();

  // ---- heading ----
  r.heading_sigma_deg = compute_heading_sigma_rad() * 180.0 / M_PI;
  if (!heading_validated_) {
    // Not "uncertain" but "nothing has ever constrained it". Worth separating,
    // because waiting does not fix this one and driving does.
    r.heading = Observability::UNOBSERVABLE;
  } else if (r.heading_sigma_deg <= kHeadingObservableDeg) {
    r.heading = Observability::OBSERVABLE;
  } else if (r.heading_sigma_deg <= kHeadingMarginalDeg) {
    r.heading = Observability::MARGINAL;
  } else {
    // heading_validated_ flips on distance travelled alone, so it can be true while
    // carrying 100 degrees of uncertainty. Measured on the rover 2026-09-06.
    r.heading = Observability::UNOBSERVABLE;
  }

  // ---- yaw gyro bias: the #150 pair ----
  //
  // A gyro alone cannot separate a rate from a bias on that rate. The two enter the
  // measurement identically, so the pair can slide along WZ + B_GZ = const at zero
  // measurement cost, and yaw integrates WZ alone and inherits the error. Measured
  // on a 1.8 s in-place spin at a true 0.6 rad/s: WZ = 0.4800 and B_GZ = 0.1200,
  // summing to exactly 0.6000 while neither half is right, and yaw reaching 81.6%
  // of truth. Correlation is the right indicator because it is near 1 exactly when
  // the pair is free.
  const double var_wz  = std::max(s.P(WZ, WZ), 0.0);
  const double var_bgz = std::max(s.P(B_GZ, B_GZ), 0.0);
  r.gyro_bias_z_sigma = std::sqrt(var_bgz);
  if (var_wz > 1e-18 && var_bgz > 1e-18) {
    r.wz_bgz_correlation = s.P(WZ, B_GZ) / std::sqrt(var_wz * var_bgz);
  }
  // A TIGHT PRIOR IS NOT AN OBSERVATION. This is the same distinction heading needs,
  // and getting it wrong here produced a false OK: with a 1e-5 bias prior the bias
  // barely moves, so there is little covariance to correlate and r fell to -0.37
  // while the pair was still structurally free. Correlation measures whether the
  // bias is currently moving WITH WZ, not whether anything has pinned it down.
  //
  // Only two measurements can separate the pair: zupt_measurement_function, which
  // observes z = WZ with no bias term, and an absolute heading, which anchors the
  // yaw that WZ integrates. Until one of those has fused, the answer is
  // UNOBSERVABLE whatever the covariance looks like.
  const double abs_r = std::abs(r.wz_bgz_correlation);
  if (var_bgz <= 1e-18) {
    r.gyro_bias_z = Observability::UNKNOWN;     // no prior at all
  } else if (!gyro_bias_observed_) {
    r.gyro_bias_z = Observability::UNOBSERVABLE;
  } else if (abs_r >= kWzBgzCorrelationLimit ||
             r.gyro_bias_z_sigma > kGyroBiasMarginalSigma) {
    r.gyro_bias_z = Observability::UNOBSERVABLE;
  } else if (abs_r >= 0.8 || r.gyro_bias_z_sigma > kGyroBiasObservableSigma) {
    r.gyro_bias_z = Observability::MARGINAL;
  } else {
    r.gyro_bias_z = Observability::OBSERVABLE;
  }

  // ---- GNSS lever arm ----
  // It is not estimated, it is configured; what varies is whether the filter is
  // allowed to USE it, which is gated on heading uncertainty. Rotating a lever arm
  // by a heading you do not know adds more position error than it removes.
  if (r.heading == Observability::UNKNOWN) {
    r.lever_arm = Observability::UNKNOWN;
  } else if (config_.gnss.apply_lever_arm_pre_heading) {
    r.lever_arm = Observability::OBSERVABLE;    // user opted in deliberately
  } else if (r.heading_sigma_deg <= config_.gnss_lever_arm_max_heading_sigma_deg) {
    r.lever_arm = Observability::OBSERVABLE;
  } else {
    r.lever_arm = Observability::UNOBSERVABLE;
  }

  // ---- what to drive ----
  //
  // Ordered by what unblocks the most. Heading first, because the lever arm gate and
  // every bearing-derived quantity hang off it. A figure-eight is the general answer
  // when the bias is the problem, because reversing the turn direction is what stops
  // a constant bias from looking like a constant rate.
  if (r.gyro_bias_z == Observability::UNOBSERVABLE) {
    // STOP, do not drive. Measured 2026-10-06, and it corrects an earlier version of
    // this function that asked for a figure-eight:
    //
    //   spin one way only           B_GZ err +0.1000   r = -0.9997
    //   figure-eight, never stops   B_GZ err +0.1000   r = -0.9978
    //   figure-eight WITH stops     B_GZ err  0.0000   r = -0.1069
    //
    // A figure-eight does nothing. The gyro reads WZ + B_GZ at every instant
    // whichever way the robot turns, so the degeneracy lives in the measurement
    // Jacobian and no path through space adds an independent equation. What breaks
    // it is a different MEASUREMENT: zupt_measurement_function observes z = WZ with
    // no bias term, so while stationary WZ is pinned to zero and the gyro reading
    // becomes a direct observation of B_GZ.
    r.next = ExcitationManoeuvre::STOP_AND_WAIT;
  } else if (r.heading == Observability::UNOBSERVABLE ||
             r.heading == Observability::MARGINAL) {
    r.next = config_.gps_rotation_heading_enabled
               ? ExcitationManoeuvre::TURN_IN_PLACE_FAST
               : ExcitationManoeuvre::DRIVE_STRAIGHT;
  } else {
    r.next = ExcitationManoeuvre::NONE;
  }
  return r;
}

double FusionCore::compute_heading_sigma_rad() const {
  const State& s = ukf_.state();
  const double qw = s.x[QW], qx = s.x[QX], qy = s.x[QY], qz = s.x[QZ];

  // d(yaw)/d(qw,qx,qy,qz): row 2 of the quaternion-to-Euler Jacobian
  const double t3 = 2.0 * (qw*qz + qx*qy);
  const double t4 = 1.0 - 2.0 * (qy*qy + qz*qz);
  const double safe_denom = std::max(t3*t3 + t4*t4, 1e-12);

  Eigen::Matrix<double, 1, 4> J;
  J(0,0) = 2.0*qz*t4 / safe_denom;
  J(0,1) = 2.0*qy*t4 / safe_denom;
  J(0,2) = (2.0*qx*t4 + 4.0*qy*t3) / safe_denom;
  J(0,3) = (2.0*qw*t4 + 4.0*qz*t3) / safe_denom;

  static constexpr int qi[4] = {QW, QX, QY, QZ};
  Eigen::Matrix4d P_quat;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j)
      P_quat(i,j) = s.P(qi[i], qi[j]);

  double yaw_var = (J * P_quat * J.transpose())(0,0);
  return std::sqrt(std::max(yaw_var, 0.0));
}

void FusionCore::reset_gps_rotation_heading_window(
  double timestamp_seconds, const sensors::GnssFix& fix,
  const sensors::GnssPosNoiseMatrix& R_meas)
{
  gps_rotation_hdg_window_.set               = true;
  gps_rotation_hdg_window_.timestamp         = timestamp_seconds;
  gps_rotation_hdg_window_.fix_x             = fix.x;
  gps_rotation_hdg_window_.fix_y             = fix.y;
  gps_rotation_hdg_window_.fix_cov           = R_meas.topLeftCorner<2, 2>();
  gps_rotation_hdg_window_.yaw               = ukf_.state().yaw();
  gps_rotation_hdg_window_.yaw_sigma         = compute_heading_sigma_rad();
  gps_rotation_hdg_window_.encoder_distance  = encoder_distance_;
}

// Absolute heading from the arc the antenna sweeps when the robot rotates.
//
// With the antenna at a lever arm from base_link, a rotation of delta_yaw moves the
// antenna by  R(yaw_start) * (R(delta_yaw) - I) * lever  in the world frame. The
// predicted body-frame arc is known from the lever arm and delta_yaw, GNSS observes
// the world-frame displacement, so the rotation between them is yaw_start:
//
//   yaw_start = atan2(observed) - atan2(arc_body)
//
// Only the ANGLE of the observed displacement carries heading. Its LENGTH is a
// validity test, and this checks it: a displacement of the wrong size was not
// produced by rotation about the lever arm, so its angle means nothing.
//
// Original design by Jakub Kaflik (#67), on an OpenMower with an offset RTK antenna.
bool FusionCore::try_fuse_gps_rotation_heading(
  double timestamp_seconds, const sensors::GnssFix& fix,
  const sensors::GnssPosNoiseMatrix& R_meas)
{
  if (!config_.gps_rotation_heading_enabled || fix.lever_arm.is_zero()) return false;

  // Only bootstrap while nothing stronger owns heading, and only once.
  if (heading_validated_ &&
      heading_source_ != HeadingSource::GPS_TRACK &&
      heading_source_ != HeadingSource::GPS_ROTATION) {
    return false;
  }
  if (heading_validated_ &&
      heading_source_ == HeadingSource::GPS_ROTATION &&
      gps_rotation_hdg_fused_) {
    return false;
  }

  const Eigen::Vector2d lever(fix.lever_arm.x, fix.lever_arm.y);
  if (lever.norm() < 1e-6) return false;   // arc is in the horizontal plane only

  if (!gps_rotation_hdg_window_.set) {
    reset_gps_rotation_heading_window(timestamp_seconds, fix, R_meas);
    return false;
  }

  if (config_.gps_rotation_heading_max_window_s > 0.0 &&
      timestamp_seconds - gps_rotation_hdg_window_.timestamp >
        config_.gps_rotation_heading_max_window_s) {
    reset_gps_rotation_heading_window(timestamp_seconds, fix, R_meas);
    return false;
  }

  // The base itself must stay put, or the displacement is translation, not arc.
  const double base_translation =
    encoder_distance_ - gps_rotation_hdg_window_.encoder_distance;
  if (base_translation > config_.gps_rotation_heading_max_base_translation) {
    reset_gps_rotation_heading_window(timestamp_seconds, fix, R_meas);
    return false;
  }

  const double current_yaw = ukf_.state().yaw();
  const double delta_yaw =
    wrap_pi(current_yaw - gps_rotation_hdg_window_.yaw);
  if (std::abs(delta_yaw) < config_.gps_rotation_heading_min_yaw_delta) return false;

  // delta_yaw is a difference of two of the filter's own yaw estimates, so its
  // uncertainty belongs to the filter, not to a config constant. #67 used a flat
  // 0.03 rad, which asserts the filter knows its yaw to 1.7 degrees over a window
  // of up to 10 s. Issue #150 is precisely where that is false.
  //
  // The quantity wanted is Var(yaw2 - yaw1), not Var(yaw1) + Var(yaw2). Summing
  // the two absolute variances double counts everything the two endpoints have in
  // common, which is most of it: measured on a 1.8 s in-place spin that gave
  // 0.618 rad, enough to block a bootstrap whose geometry was exact. For a yaw
  // that accumulates as a random walk over the window,
  //
  //   Var(yaw2) = Var(yaw1) + Var(dyaw)   so   Var(dyaw) = Var(yaw2) - Var(yaw1)
  //
  // so the variance ADDED across the window is the honest figure. It is also the
  // right signal for #150: it is large exactly when Q is pumping energy into the
  // unobservable WZ + B_GZ direction, and small when yaw is merely offset by a
  // constant the filter has never been able to observe, which does not corrupt a
  // relative rotation. gps_rotation_heading_delta_yaw_sigma is now a floor.
  //
  // If a heading measurement landed inside the window the variance can fall, and
  // the difference clamps at zero and falls back to the floor. That is mildly
  // optimistic and the alternative, the absolute sigma, is wrong by a factor that
  // blocks the feature outright.
  const double dys = config_.gps_rotation_heading_delta_yaw_sigma;
  const double yaw_sigma_now = compute_heading_sigma_rad();
  const double yaw_var_added = std::max(
    0.0,
    yaw_sigma_now * yaw_sigma_now -
      gps_rotation_hdg_window_.yaw_sigma * gps_rotation_hdg_window_.yaw_sigma);
  const double delta_yaw_sigma = std::sqrt(yaw_var_added + dys * dys);

  // Predicted arc in the body frame: (R(delta_yaw) - I) * lever
  const double c = std::cos(delta_yaw);
  const double s = std::sin(delta_yaw);
  const Eigen::Vector2d arc_body(
    (c - 1.0) * lever.x() - s * lever.y(),
     s * lever.x() + (c - 1.0) * lever.y());
  const double arc_len = arc_body.norm();
  if (arc_len < config_.gps_rotation_heading_min_arc_baseline) return false;

  const Eigen::Vector2d observed(
    fix.x - gps_rotation_hdg_window_.fix_x,
    fix.y - gps_rotation_hdg_window_.fix_y);
  const double observed_len = observed.norm();
  if (observed_len < 1e-6) return false;

  // Summing both endpoint covariances is conservative: short-baseline differencing
  // cancels most of the correlated error, so the true displacement noise is smaller.
  const Eigen::Matrix2d C_delta =
    gps_rotation_hdg_window_.fix_cov + R_meas.topLeftCorner<2, 2>();

  // Length residual. arc_len = 2*|lever|*|sin(delta_yaw/2)|, so its own sigma is
  // |lever| * |cos(delta_yaw/2)| * delta_yaw_sigma. Encoders already bound base
  // translation above, but they slip; this tests the GNSS displacement directly.
  const Eigen::Vector2d u_along(observed.x() / observed_len, observed.y() / observed_len);
  const double along_var = std::max(0.0, (u_along.transpose() * C_delta * u_along)(0, 0));
  const double arc_len_sigma =
    lever.norm() * std::abs(std::cos(0.5 * delta_yaw)) * delta_yaw_sigma;
  const double len_sigma = std::sqrt(along_var + arc_len_sigma * arc_len_sigma);
  if (len_sigma > 0.0 &&
      std::abs(observed_len - arc_len) >
        config_.gps_rotation_heading_max_len_residual_sigma * len_sigma) {
    reset_gps_rotation_heading_window(timestamp_seconds, fix, R_meas);
    return false;
  }

  // A lateral error of e on a baseline of length L is an angle error of e/L.
  const Eigen::Vector2d u_perp(-observed.y() / observed_len, observed.x() / observed_len);
  const double lateral_var = std::max(0.0, (u_perp.transpose() * C_delta * u_perp)(0, 0));
  const double sigma_floor = config_.gps_rotation_heading_sigma_floor;
  const double sigma_hdg = std::sqrt(
    lateral_var / (arc_len * arc_len) +
    delta_yaw_sigma * delta_yaw_sigma +
    sigma_floor * sigma_floor);

  if (!std::isfinite(sigma_hdg) || sigma_hdg > config_.gps_rotation_heading_max_sigma) {
    return false;   // keep the window; the next fix may be tighter
  }

  const double yaw_start_est =
    std::atan2(observed.y(), observed.x()) - std::atan2(arc_body.y(), arc_body.x());
  const double yaw_current_est = wrap_pi(yaw_start_est + delta_yaw);

  sensors::GnssHdgMeasurement z_hdg;
  z_hdg[0] = yaw_current_est;

  sensors::GnssHdgNoiseMatrix R_hdg;
  R_hdg(0, 0) = sigma_hdg * sigma_hdg;

  constexpr unsigned int HDG_ANGLE_DIMS = 0b1;

  // Same reasoning as the track-heading gate: the first fusion cannot be gated
  // against a heading nothing has established yet. The length residual above is
  // what protects that first one.
  bool fuse = true;
  if (config_.outlier_rejection && gps_rotation_hdg_fused_) {
    sensors::GnssHdgMeasurement innov_pre;
    sensors::GnssHdgNoiseMatrix S_pre;
    ukf_.predict_measurement<sensors::GNSS_HDG_DIM>(
      z_hdg, sensors::gnss_hdg_measurement_function, R_hdg, innov_pre, S_pre,
      HDG_ANGLE_DIMS);
    fuse = !is_outlier<sensors::GNSS_HDG_DIM>(
      innov_pre, S_pre, config_.outlier_threshold_hdg);
  }

  if (!fuse) {
    ++hdg_outliers_;
    reset_gps_rotation_heading_window(timestamp_seconds, fix, R_meas);
    return false;
  }

  ukf_.update<sensors::GNSS_HDG_DIM>(
    z_hdg, sensors::gnss_hdg_measurement_function, R_hdg, HDG_ANGLE_DIMS);

  gps_rotation_hdg_fused_ = true;
  last_heading_sigma_     = sigma_hdg;

  if (!heading_validated_ ||
      heading_source_ == HeadingSource::GPS_TRACK ||
      heading_source_ == HeadingSource::GPS_ROTATION) {
    heading_validated_ = true;
    heading_source_    = HeadingSource::GPS_ROTATION;
  }

  reset_gps_rotation_heading_window(timestamp_seconds, fix, R_meas);
  return true;
}

// Inter-sensor clock-skew guard for the direct (non-retrodicted) update paths.
//
// When one sensor's stamps run far ahead of another's (an IMU driver stamping
// with a skewed companion-board clock, two machines without NTP), the filter
// clock rides the leading sensor. Every message from the lagging sensor then
// arrives more than max_measurement_delay behind last_timestamp_. Before this
// guard, predict_to() treated that as a time-base reset and re-based the clock
// BACKWARD, after which the leading sensor's next message re-integrated the
// whole offset window forward through the motion model again, at its full
// rate. A 3 s offset re-integrated 50 times per second turns a 0.4 m/s robot
// into ~10 m/s of position divergence (issue #73: perfect wheel odometry in,
// runaway fusion out).
//
// The discriminator between the two legitimate interpretations is the sensor's
// OWN stream:
//   - Its own stamps still advance monotonically -> the sensor is simply on a
//     clock that lags the one driving the filter. Fusing is impossible without
//     corrupting the clock, so REJECT the measurement as stale and count it
//     loudly (the data may be perfect; the timestamps disagree).
//   - Its own stamps jumped backward too -> a genuine time-base reset (bag
//     replay restart, clock correction). Fall through and let predict_to()
//     re-base, which is the ff16c65 behavior and stays correct because after a
//     real reset EVERY stream arrives on the new base and no oscillation forms.
// A stream with no history yet is treated as skew (reject): its clock is
// unproven, and committing a re-base on it is what created the oscillation.
bool FusionCore::reject_stale_from_skew(double timestamp_seconds,
                                        double& last_raw_stamp,
                                        int& stale_counter)
{
  double behind = last_timestamp_ - timestamp_seconds;
  bool own_stream_advancing =
    (last_raw_stamp < 0.0) || (timestamp_seconds > last_raw_stamp);
  if (behind > config_.max_measurement_delay && own_stream_advancing) {
    ++stale_counter;
    last_raw_stamp = timestamp_seconds;
    return true;
  }
  last_raw_stamp = timestamp_seconds;
  return false;
}

void FusionCore::predict_to(double timestamp_seconds) {
  // Enter coast mode on GPS timeout: receiver went silent (mode=2, tunnel,
  // power loss) rather than publishing rejectable fixes. Consecutive-reject
  // coast mode won't fire in this case because there are no fixes to reject.
  if (config_.gnss_coast_timeout_s > 0.0 &&
      config_.gnss_coast_n > 0 &&
      last_gnss_time_ >= 0.0 &&
      !gnss_in_coast_ &&
      (timestamp_seconds - last_gnss_time_) > config_.gnss_coast_timeout_s)
  {
    gnss_in_coast_ = true;
    ukf_.set_position_noise_scale(config_.gnss_coast_q_factor);
    ukf_.set_gyro_bias_noise_scale(config_.gnss_coast_q_bias_factor);
  }

  // Relax the sigma-point rotation bound as GNSS stays silent. FusionCore owns this
  // rather than the UKF because the UKF has no idea what a GNSS fix is. See
  // UKFParams::max_sigma_rotation_relax_s for the mechanism and the prediction it
  // makes. With relax_s at 0 the scale is always 1.0 and behaviour is unchanged.
  if (config_.ukf.max_sigma_rotation_deg > 0.0 &&
      config_.ukf.max_sigma_rotation_relax_s > 0.0)
  {
    // Before the first fix there is nothing to be silent about, so hold the bound.
    const double silent_s = (last_gnss_time_ >= 0.0)
                              ? std::max(0.0, timestamp_seconds - last_gnss_time_)
                              : 0.0;
    ukf_.set_sigma_rotation_scale(1.0 + silent_s / config_.ukf.max_sigma_rotation_relax_s);
  }

  double dt = timestamp_seconds - last_timestamp_;
  // Large backward time jump (clock reset, badly out-of-order timestamps,
  // bag-replay clock corruption on WSL2): re-sync the clock to the new time
  // base instead of freezing last_timestamp_ in the future. If we just returned,
  // last_timestamp_ would stay ahead and every following measurement would skip
  // its predict (dt stays negative) while still running its update, so P shrinks
  // with no Q injected until it goes non-PSD and the Cholesky factorization
  // fails. Small backward steps (delayed measurements within the delay window)
  // are still handled by the retrodiction path; this only catches jumps beyond
  // that window. We do not fold in the spurious measurement here: just re-base.
  if (dt < -config_.max_measurement_delay) {
    last_timestamp_ = timestamp_seconds;
    return;
  }
  if (dt < config_.min_dt) return;
  if (dt > config_.max_dt) {
    // Gap too large for a single step (sensor dropout, startup lag, etc.).
    // Step through in max_dt chunks so P accumulates Q proportionally to the
    // actual elapsed time: keeps uncertainty calibrated over long dropouts.
    double t = last_timestamp_;
    while (t + config_.max_dt < timestamp_seconds) {
      ukf_.predict(config_.max_dt);
      t += config_.max_dt;
    }
    // Fix 4: predict the remaining partial chunk: state was only propagated to t, not timestamp_seconds
    double dt_remaining = timestamp_seconds - t;
    if (dt_remaining > config_.min_dt) {
      ukf_.predict(dt_remaining);
    }
    last_timestamp_ = timestamp_seconds;
    return;
  }
  ukf_.predict(dt);
  last_timestamp_ = timestamp_seconds;
}

void FusionCore::update_distance_traveled(double x, double y, double pre_update_speed) {
  // Turn detection for the GPS-track heading fusion's displacement window
  // (see hdg_window_had_turn_ declaration). Checked unconditionally, before
  // the MIN_STEP early-return below: an in-place spin barely moves the GNSS
  // antenna (dist stays near zero), so gating this on dist would miss
  // exactly the case it exists to catch.
  // Skipped when the angle gate is running, for the same reason as in
  // update_imu(): the two gates are alternatives, not layers.
  if (config_.gps_track_heading_max_window_turn_deg <= 0.0 &&
      std::abs(ukf_.state().x[WZ]) > config_.gps_track_heading_max_yaw_rate) {
    hdg_window_had_turn_ = true;
  }

  if (!gnss_pos_set_) {
    last_gnss_x_  = x;
    last_gnss_y_  = y;
    gnss_pos_set_ = true;
    return;
  }

  double dx = x - last_gnss_x_;
  double dy = y - last_gnss_y_;
  double dist = std::sqrt(dx*dx + dy*dy);

  // Minimum step size to filter GPS jitter: ignore sub-centimeter moves
  // This prevents GPS noise from accumulating fake distance
  const double MIN_STEP = 0.05;  // 5cm
  if (dist < MIN_STEP) return;

  // Fix 8: use pre-update speed captured before apply_gnss_update().
  // Post-update velocity is already GNSS-corrected and not representative of
  // motion during the GPS step. Fall back to current state if not provided.
  double state_speed = (pre_update_speed >= 0.0)
    ? pre_update_speed
    : std::sqrt(ukf_.state().x[VX] * ukf_.state().x[VX] +
                ukf_.state().x[VY] * ukf_.state().x[VY]);

  double yaw_rate = std::abs(ukf_.state().x[WZ]);

  bool motion_is_valid = (state_speed >= config_.gps_track_heading_min_speed) &&
                         (yaw_rate    <= config_.gps_track_heading_max_yaw_rate);

  if (motion_is_valid) {
    distance_traveled_ += dist;
  }

  last_gnss_x_ = x;
  last_gnss_y_ = y;

  // Only validate heading from GPS track when motion quality is confirmed
  if (!heading_validated_ &&
      distance_traveled_ >= config_.heading_observable_distance) {
    heading_validated_ = true;
    heading_source_    = HeadingSource::GPS_TRACK;
  }
}

void FusionCore::update_imu(
  double timestamp_seconds,
  double wx, double wy, double wz,
  double ax, double ay, double az
) {
  if (!initialized_)
    throw std::runtime_error("FusionCore: update_imu() called before init()");

  // Feed the time-offset estimator with the RAW stamp, before any gate. A gate that
  // drops late messages would bias the very offset that caused them to be late.
  if (config_.time_offset_estimate_interval_s > 0.0 && std::isfinite(wz))
    time_offset_est_.add_imu(timestamp_seconds, wz);

  // Observe the real arrival rate BEFORE the stale gate, because a wrong
  // nominal rate is exactly what makes the clock run away from the stamps and
  // start rejecting IMU messages. Measuring only survivors would bias the very
  // number that is supposed to detect the problem.
  if (imu_rate_prev_stamp_ >= 0.0) {
    const double observed = timestamp_seconds - imu_rate_prev_stamp_;
    if (observed > 0.0 && observed < 1.0) {
      imu_rate_observed_sum_ += observed;
      ++imu_rate_observed_n_;
    }
  }
  imu_rate_prev_stamp_ = timestamp_seconds;

  // A sample carrying NaN or infinity, rejected before anything reads it. The
  // chi2 gate below cannot do this job: a NaN innovation compares false against
  // the threshold, so it passes the gate instead of failing it, and a NaN that
  // reaches the state is never recovered from. See GnssFix::is_finite(). Only
  // the arrival-rate sample above runs first, because it reads the stamp alone
  // and is meant to count every message that arrives.
  if (!(std::isfinite(wx) && std::isfinite(wy) && std::isfinite(wz) &&
        std::isfinite(ax) && std::isfinite(ay) && std::isfinite(az))) {
    imu_reason_ = ImuRejectionReason::NOT_FINITE;
    return;
  }

  if (reject_stale_from_skew(timestamp_seconds, last_imu_raw_stamp_, imu_stale_rejects_))
    return;

  yaw_sign_imu_wz_    = wz;
  yaw_sign_imu_stamp_ = timestamp_seconds;

  // Nominal dt: advance by exactly 1/rate rather than by the gap between two
  // stamps, so stamp jitter cannot reach the integrator. Track what the stamps
  // actually say anyway, because a configured rate that does not match reality
  // makes this systematically wrong rather than merely noisy.
  if (config_.imu_fixed_rate_hz > 0.0) {
    // Nominal on EVERY step including the first. Letting the first message
    // through on its raw stamp seeded a small difference that this filter's
    // yaw amplified to 76 degrees over 20 s in test_fixed_dt, which is the same
    // sensitivity that made a 1 microsecond stamp shift move yaw by 109 degrees.
    // Partial immunity is not immunity.
    const double nominal = 1.0 / config_.imu_fixed_rate_hz;
    // The filter clock stays ON the nominal grid, it is not re-based to the
    // incoming stamp. Re-basing looks harmless but is not: last_timestamp_ then
    // carries the jitter, (last_timestamp_ + nominal) - last_timestamp_ rounds
    // differently every step, and this filter is chaotic enough that ANY
    // nonzero difference saturates. Measured: re-basing left 2.4 degrees of
    // jitter sensitivity where staying on the grid leaves none.
    //
    // The cost is that the clock drifts from real time at exactly the rate
    // error, which is why imu_fixed_rate_mismatch exists: at a correct rate
    // there is no drift, and at a wrong one you are told.
    predict_to(last_timestamp_ + nominal);
  } else {
    predict_to(timestamp_seconds);
  }

  sensors::ImuMeasurement z;
  z[0] = wx; z[1] = wy; z[2] = wz;
  z[3] = ax; z[4] = ay; z[5] = az;

  // Use adaptive R if initialized, else config default
  sensors::ImuNoiseMatrix R = adaptive_initialized_ ? R_imu_ : sensors::imu_noise_matrix(config_.imu);

  // During GPS coast mode, inflate R[WZ,WZ] so the encoder WZ dominates heading
  // rate estimation instead of the biased IMU gyro. The IMU still contributes to
  // all other states (roll, pitch, accel, bias); only the yaw rate channel is
  // de-weighted. This matches RL-EKF behavior: heading from odometry, not IMU.
  if (gnss_in_coast_ && config_.gnss_coast_imu_wz_scale > 1.0) {
    R(2, 2) *= config_.gnss_coast_imu_wz_scale;
  }

  // Pick the measurement function: plain if IMU is at base_link origin,
  // else the lever-arm-aware variant that adds ω×(ω×r) centripetal to the
  // predicted accel. Both produce identical output when lever_arm == 0, so
  // we could always use the lambda; the explicit fork avoids the lambda
  // allocation on the hot path when no lever arm is configured.
  const bool use_imu_lever_arm = !config_.imu.lever_arm.is_zero();
  auto h_imu = use_imu_lever_arm
    ? sensors::imu_measurement_function_with_lever_arm(config_.imu.lever_arm)
    : std::function<sensors::ImuMeasurement(const StateVector&)>(
        sensors::imu_measurement_function);

  // Mahalanobis outlier rejection for IMU
  if (config_.outlier_rejection) {
    sensors::ImuMeasurement innovation_pre;
    sensors::ImuNoiseMatrix S;
    ukf_.predict_measurement<sensors::IMU_DIM>(z, h_imu, R, innovation_pre, S);
    imu_chi2_ = innovation_pre.dot(S.ldlt().solve(innovation_pre));
    if (is_outlier<sensors::IMU_DIM>(innovation_pre, S, config_.outlier_threshold_imu)) {
      ++imu_outliers_;
      imu_reason_ = ImuRejectionReason::CHI2_RATE;
      last_imu_time_ = timestamp_seconds;
      return;
    }
  }

  imu_reason_ = ImuRejectionReason::ACCEPTED;
  auto innovation = ukf_.update<sensors::IMU_DIM>(z, h_imu, R);

  last_imu_innovation_norm_ = innovation.norm();

  // Track innovation for adaptive noise estimation
  adapt_R<sensors::IMU_DIM>(R_imu_, R_imu_floor_, imu_innovations_, innovation, config_.adaptive_imu);

  if (gnss_in_coast_ && config_.gnss_coast_hold_accel_sigma > 0.0) {
    const Eigen::Matrix<double, 3, 1> z_zero = Eigen::Matrix<double, 3, 1>::Zero();
    const double s2 = config_.gnss_coast_hold_accel_sigma * config_.gnss_coast_hold_accel_sigma;
    const Eigen::Matrix<double, 3, 3> R_hold = Eigen::Matrix<double, 3, 3>::Identity() * s2;
    ukf_.update<3>(z_zero, [](const StateVector& x) {
      Eigen::Matrix<double, 3, 1> h; h << x[AX], x[AY], x[AZ]; return h;
    }, R_hold);
  }

  // Save snapshot for delay compensation
  save_snapshot();

  // Save IMU message for full replay retrodiction
  ImuBufferEntry entry;
  entry.timestamp = timestamp_seconds;
  entry.wx = wx; entry.wy = wy; entry.wz = wz;
  entry.ax = ax; entry.ay = ay; entry.az = az;
  entry.R  = R;
  imu_buffer_.push_back(entry);
  while ((int)imu_buffer_.size() > config_.imu_buffer_size)
    imu_buffer_.pop_front();

  // Turn detection for the GPS-track heading window, sampled HERE because this
  // is where the yaw rate actually arrives.
  //
  // It used to be checked only inside update_distance_traveled(), which on a
  // GNSS-only robot runs once per fix. That is 1 Hz on most receivers, so a turn
  // that started and finished between two fixes was invisible and the bearing
  // was then measured straight across the corner. Reproduced in
  // TurnBetweenTwoFixesIsStillCaught: 0.8 rad/s for 0.6 s inside a 1 s gap turns
  // the robot 27.5 degrees, and the window was not discarded.
  //
  // Read from the filtered state rather than the raw gyro argument, so the
  // threshold still compares against an estimated, bias-corrected rate exactly
  // as the fix-rate check does. That check stays where it is: it also covers the
  // VSLAM pose path, which never reaches this function.
  //
  // Unless the ANGLE gate is enabled, in which case it replaces this entirely.
  // Both cannot run: the rate check is what discards 300 windows a run, so
  // leaving it armed alongside the angle gate would change nothing at all. See
  // gps_track_heading_max_window_turn_deg for the measurements.
  if (config_.gps_track_heading_max_window_turn_deg > 0.0) {
    // Integrate the RAW gyro, not x[WZ] and not the yaw estimate. The header
    // records why each of those was tried and rejected.
    if (hdg_turn_prev_t_ >= 0.0) {
      const double dt_turn = timestamp_seconds - hdg_turn_prev_t_;
      // Same window a plain dt sanity check would use. A gap longer than a second
      // means samples were dropped, and integrating across it would attribute a
      // second of unobserved rotation to one step.
      if (dt_turn > 0.0 && dt_turn < 1.0) {
        hdg_window_turn_rad_ += wz * dt_turn;
      }
    }
    hdg_turn_prev_t_ = timestamp_seconds;

    const double turned_deg = std::abs(hdg_window_turn_rad_) * 180.0 / M_PI;
    gnss_debug_.track_heading_window_turn_deg = turned_deg;
    if (turned_deg > config_.gps_track_heading_max_window_turn_deg) {
      hdg_window_had_turn_ = true;
      // Reset here as well as on window restart. Without this the accumulator
      // stays over threshold and latches every subsequent sample, so the window
      // could never accumulate again even after a legitimate restart.
      hdg_window_turn_rad_ = 0.0;
    }
  } else if (std::abs(ukf_.state().x[WZ]) > config_.gps_track_heading_max_yaw_rate) {
    hdg_window_had_turn_ = true;
  }

  // Accelerometer magnitude for the ZUPT stationarity check. Magnitude rather
  // than per-axis so it works whether or not gravity has been removed, and the
  // standard deviation removes the DC term either way.
  acc_mag_[acc_i_] = std::sqrt(ax * ax + ay * ay + az * az);
  acc_i_ = (acc_i_ + 1) % ACC_WIN;
  if (acc_n_ < ACC_WIN) ++acc_n_;

  last_imu_time_ = timestamp_seconds;
  ++update_count_;
}

void FusionCore::update_imu_orientation(
  double timestamp_seconds,
  double roll, double pitch, double yaw,
  const double orientation_cov[9]
) {
  if (!initialized_)
    throw std::runtime_error("FusionCore: update_imu_orientation() called before init()");

  // Same guard as update_imu(), on the angles and on the three variances R can
  // be built from. A NaN variance falls back to the defaults, but an infinite
  // one passes the > 0 test and becomes R.
  if (!(std::isfinite(roll) && std::isfinite(pitch) && std::isfinite(yaw)) ||
      (orientation_cov != nullptr &&
       !(std::isfinite(orientation_cov[0]) && std::isfinite(orientation_cov[4]) &&
         std::isfinite(orientation_cov[8])))) {
    imu_reason_ = ImuRejectionReason::NOT_FINITE;
    return;
  }

  // Counts into the IMU stale counter: the node feeds this from the same
  // message (and therefore the same clock) as update_imu().
  if (reject_stale_from_skew(timestamp_seconds, last_orient_raw_stamp_, imu_stale_rejects_))
    return;

  predict_to(timestamp_seconds);

  sensors::ImuOrientationMeasurement z;
  z[0] = roll;
  z[1] = pitch;
  z[2] = yaw;
  // A 9-axis IMU's yaw is referenced to MAGNETIC north. Convert it to true north
  // with the same convention as the raw-field path in magnetometer.hpp: subtract
  // the east-positive declination. A 6-axis yaw is never used as heading, so it is
  // left alone.
  if (config_.imu_has_magnetometer && config_.mag.declination_rad != 0.0) {
    const double y = yaw - config_.mag.declination_rad;
    z[2] = std::atan2(std::sin(y), std::cos(y));
  }

  sensors::ImuOrientationParams fallback;

  if (!config_.imu_has_magnetometer) {
    // 6-axis IMU: fuse roll and pitch only. Yaw is omitted (not estimated from gyro integral).
    // A 3D update with R(yaw)=1e6 would still couple roll/pitch corrections into QZ
    // via the Kalman cross-covariance; a 2D update eliminates the channel entirely.
    sensors::ImuRPNoiseMatrix R_rp;
    if (orientation_cov != nullptr) {
      R_rp(0,0) = (orientation_cov[0] > 0.0) ? orientation_cov[0] : fallback.roll_noise  * fallback.roll_noise;
      R_rp(1,1) = (orientation_cov[4] > 0.0) ? orientation_cov[4] : fallback.pitch_noise * fallback.pitch_noise;
      R_rp(0,1) = R_rp(1,0) = 0.0;
    } else {
      R_rp = sensors::imu_rp_noise_matrix(fallback);
    }

    sensors::ImuRPMeasurement z_rp;
    z_rp[0] = roll;
    z_rp[1] = pitch;

    if (config_.outlier_rejection) {
      sensors::ImuRPMeasurement innovation_pre;
      sensors::ImuRPNoiseMatrix  S;
      ukf_.predict_measurement<sensors::IMU_RP_DIM>(
        z_rp, sensors::imu_rp_measurement_function, R_rp, innovation_pre, S);
      imu_chi2_ = innovation_pre.dot(S.ldlt().solve(innovation_pre));
      if (is_outlier<sensors::IMU_RP_DIM>(innovation_pre, S, config_.outlier_threshold_imu)) {
        ++imu_outliers_;
        imu_reason_ = ImuRejectionReason::CHI2_ROLL_PITCH;
        last_imu_time_ = timestamp_seconds;
        return;
      }
    }

    imu_reason_ = ImuRejectionReason::ACCEPTED;
    ukf_.update<sensors::IMU_RP_DIM>(z_rp, sensors::imu_rp_measurement_function, R_rp);

  } else {
    // 9-axis IMU with magnetometer: fuse roll, pitch, and yaw.
    sensors::ImuOrientationNoiseMatrix R;
    if (orientation_cov != nullptr) {
      R = sensors::imu_orientation_noise_from_covariance(orientation_cov, fallback);
    } else {
      R = adaptive_initialized_ ? R_imu_orient_ : sensors::imu_orientation_noise_matrix(fallback);
    }

    if (config_.outlier_rejection) {
      sensors::ImuOrientationMeasurement innovation_pre;
      sensors::ImuOrientationNoiseMatrix S;
      ukf_.predict_measurement<sensors::IMU_ORIENTATION_DIM>(
        z, sensors::imu_orientation_measurement_function, R, innovation_pre, S);
      imu_chi2_ = innovation_pre.dot(S.ldlt().solve(innovation_pre));
      if (is_outlier<sensors::IMU_ORIENTATION_DIM>(innovation_pre, S, config_.outlier_threshold_imu)) {
        ++imu_outliers_;
        imu_reason_ = ImuRejectionReason::CHI2_ORIENTATION;
        last_imu_time_ = timestamp_seconds;
        return;
      }
    }

    constexpr unsigned int IMU_ORIENT_ANGLE_DIMS = 0b100;  // bit 2 = yaw
    imu_reason_ = ImuRejectionReason::ACCEPTED;
    auto imu_orient_innovation = ukf_.update<sensors::IMU_ORIENTATION_DIM>(
      z, sensors::imu_orientation_measurement_function, R, IMU_ORIENT_ANGLE_DIMS);

    adapt_R<sensors::IMU_ORIENTATION_DIM>(
      R_imu_orient_, R_imu_orient_floor_, imu_orient_innovations_, imu_orient_innovation, config_.adaptive_imu);
  }

  // IMU orientation validates heading ONLY if the IMU has a magnetometer.
  // 6-axis IMUs integrate gyro for yaw: this drifts and is not a valid
  // heading reference.
  // peci1 fix: don't blindly trust IMU orientation as heading source.
  //
  // CORRECTION 2026-10-19: this comment used to end "9-axis IMUs with magnetometer
  // give true heading". They do not. They give MAGNETIC heading, and the difference
  // is the local declination: about 7 degrees in Michigan, over 15 in parts of the
  // US west coast, and it is a constant bias straight into yaw.
  //
  // `mag.declination_rad` exists and is applied in exactly one place,
  // magnetometer.hpp computing yaw from a raw field. Nothing applies it on THIS
  // path, where the IMU hands us an orientation quaternion that is already
  // magnetic-referenced, so a user with a 9-axis IMU and a true-north map carries
  // the declination as heading bias with nothing saying so.
  //
  // FIXED 2026-10-22: update_imu_orientation now subtracts mag.declination_rad from
  // the IMU's yaw when has_magnetometer is true (test: NineAxisYawCorrectedFor
  // Declination). At the default 0.0 nothing changes. The heading_vs_track_deg
  // cross-check on /fusion/debug/gnss_status still surfaces a wrong value.
  //
  // No NCLT result is affected: that config sets imu.has_magnetometer false and
  // takes yaw from GPS track only, so this branch never runs there.
  if (config_.imu_has_magnetometer) {
    if (!heading_validated_ ||
        heading_source_ == HeadingSource::GPS_TRACK) {
      heading_validated_ = true;
      heading_source_    = HeadingSource::IMU_ORIENTATION;
    }
  }
  // If no magnetometer: orientation still fused for roll/pitch accuracy,
  // but heading_validated_ is NOT set: lever arm stays inactive.

  last_imu_time_ = timestamp_seconds;
  ++update_count_;
}

void FusionCore::update_encoder(
  double timestamp_seconds,
  double vx, double vy, double wz,
  double var_vx,
  double var_vy,
  double var_wz
) {
  if (!initialized_)
    throw std::runtime_error("FusionCore: update_encoder() called before init()");

  // Same guard as update_imu(), and it has to come first here: the ZUPT
  // hand-back just below already reads vx and vy. A variance counts as well,
  // since an infinite one passes the > 0 test and becomes R.
  if (!(std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz) &&
        std::isfinite(var_vx) && std::isfinite(var_vy) && std::isfinite(var_wz))) {
    encoder_reason_ = EncoderRejectionReason::NOT_FINITE;
    return;
  }

  // Apply a measured clock offset before anything else uses the stamp. Zero by
  // default, so this is inert until someone sets it from the reported estimate.
  timestamp_seconds += config_.encoder_time_offset;

  if (config_.time_offset_estimate_interval_s > 0.0) {
    time_offset_est_.add_encoder(timestamp_seconds, wz);
    // Throttled here rather than in get_status(), which is const. Feeding the
    // estimator is a deque push, but the correlation search is O(samples * lag
    // steps) and has no business running on every status call. The encoder path is
    // also the stream the offset is applied to, so this is where it is wanted.
    if (time_offset_last_eval_ < 0.0 ||
        timestamp_seconds - time_offset_last_eval_ >=
          config_.time_offset_estimate_interval_s) {
      time_offset_last_eval_ = timestamp_seconds;
      time_offset_last_ = time_offset_est_.estimate();
    }
  }

  if (last_enc_raw_stamp_ >= 0.0 && timestamp_seconds > last_enc_raw_stamp_) {
    const double dt_enc = timestamp_seconds - last_enc_raw_stamp_;
    encoder_distance_ += std::sqrt(vx * vx + vy * vy) * dt_enc;
  }

  // Moving again: hand the position noise scale back. Only ever undoes what
  // update_zupt set, so a coast-inflated scale is left alone.
  if (zupt_holds_pos_noise_ &&
      std::sqrt(vx * vx + vy * vy) > config_.zupt_velocity_threshold) {
    ukf_.set_position_noise_scale(1.0);
    zupt_holds_pos_noise_ = false;
    // Clear the parked-fix evidence: those samples described a stationary
    // receiver and say nothing about a moving one.
    reset_parked_gnss_evidence();
  }

  if (reject_stale_from_skew(timestamp_seconds, last_enc_raw_stamp_, enc_stale_rejects_))
    return;

  note_yaw_rate_sign(timestamp_seconds, wz);

  predict_to(timestamp_seconds);

  sensors::EncoderMeasurement z;
  z[0] = vx; z[1] = vy; z[2] = wz;

  // Use message covariance when provided, else adaptive R, else config default
  sensors::EncoderNoiseMatrix R = adaptive_initialized_ ? R_encoder_ : sensors::encoder_noise_matrix(config_.encoder);
  if (var_vx > 0.0) R(0,0) = var_vx;
  if (var_vy > 0.0) R(1,1) = var_vy;
  if (var_wz > 0.0) R(2,2) = var_wz;
  if (gnss_in_coast_ && config_.gnss_coast_encoder_wz_scale > 1.0)
    R(2,2) *= config_.gnss_coast_encoder_wz_scale;

  // Mahalanobis outlier rejection for encoder
  if (config_.outlier_rejection) {
    sensors::EncoderMeasurement innovation_pre;
    sensors::EncoderNoiseMatrix S;
    ukf_.predict_measurement<sensors::ENCODER_DIM>(z, (config_.encoder_yaw_scale_model ? sensors::encoder_scale_measurement_function : sensors::encoder_measurement_function), R, innovation_pre, S);
    // Same quantity is_outlier() tests, computed once here so the number can be
    // published rather than only compared. Without it a user sees a rejection
    // count and has no way to tell a marginal reject from a wild one.
    encoder_chi2_ = innovation_pre.dot(S.ldlt().solve(innovation_pre));
    if (encoder_chi2_ > config_.outlier_threshold_enc) {
      ++enc_outliers_;
      encoder_reason_ = EncoderRejectionReason::CHI2_FAILED;
      last_encoder_time_ = timestamp_seconds;
      return;
    }
  }
  encoder_reason_ = EncoderRejectionReason::ACCEPTED;

  auto innovation = ukf_.update<sensors::ENCODER_DIM>(z, (config_.encoder_yaw_scale_model ? sensors::encoder_scale_measurement_function : sensors::encoder_measurement_function), R);

  last_encoder_innovation_norm_ = innovation.norm();

  // Track innovation for adaptive noise estimation
  // Only adapt axes where message covariance was not provided
  if (var_vx <= 0.0 && var_vy <= 0.0 && var_wz <= 0.0) {
    adapt_R<sensors::ENCODER_DIM>(R_encoder_, R_encoder_floor_, encoder_innovations_, innovation, config_.adaptive_encoder);
  }

  if (config_.nhc_ay_sigma > 0.0) {
    const Eigen::Matrix<double, 1, 1> z0 = Eigen::Matrix<double, 1, 1>::Zero();
    Eigen::Matrix<double, 1, 1> R_ay;
    R_ay(0, 0) = config_.nhc_ay_sigma * config_.nhc_ay_sigma;
    ukf_.update<1>(z0, [](const StateVector& x) {
      Eigen::Matrix<double, 1, 1> h; h(0, 0) = x[AY] - x[VX] * x[WZ]; return h;
    }, R_ay);
  }

  last_encoder_time_ = timestamp_seconds;
  ++update_count_;
}

void FusionCore::update_ground_constraint(double timestamp_seconds) {
  if (!initialized_) return;

  // Force a minimal predict step so Q is injected into P before this update.
  // This prevents Cholesky failure when called back-to-back with update_encoder
  // at the same timestamp (where predict_to would be a no-op and P gets two
  // consecutive reductions with no covariance recovery between them).
  // Do NOT update last_timestamp_ here: advancing it would cause every
  // subsequent GNSS message to be misclassified as delayed (triggering the
  // retrodiction path). The 1µs UKF time mismatch is negligible.
  ukf_.predict(config_.min_dt);

  // ── VZ = 0: body-frame vertical velocity must be zero for ground robots ──
  sensors::GroundConstraintMeasurement z;
  z[0] = 0.0;

  // Use adaptive R if initialized, else fall back to config value.
  // On rough terrain, VZ innovations grow and R_vz_ inflates automatically.
  // On flat ground, it relaxes back to the floor (config value) over ~1 second.
  Eigen::Matrix<double, 1, 1> R_vz;
  R_vz(0,0) = adaptive_initialized_
    ? R_vz_(0,0)
    : (config_.ground_constraint_vz_sigma * config_.ground_constraint_vz_sigma);

  auto vz_innovation = ukf_.update<sensors::GROUND_CONSTRAINT_DIM>(
    z, sensors::ground_constraint_measurement_function, R_vz);
  adapt_R<1>(R_vz_, R_vz_floor_, vz_innovations_, vz_innovation,
             config_.adaptive_ground_constraint);

  // ── AZ = 0: body-frame vertical acceleration must be zero for ground robots.
  // Without this, a mismatch between the IMU's local gravity and the WGS84
  // constant (9.80665) leaks into the AZ state. Because q_acceleration is
  // large (1.0), AZ absorbs the residual instead of B_AZ. AZ then integrates
  // into VZ via the motion model (VZ += AZ*dt), and the VZ=0 constraint above
  // cannot fully compensate because it only fires at encoder rate (~50Hz)
  // while IMU predict runs at ~100Hz. The net effect is continuous Z drift.
  // Constraining AZ directly eliminates the source of the leak.
  Eigen::Matrix<double, 1, 1> z_az;
  z_az[0] = 0.0;

  Eigen::Matrix<double, 1, 1> R_az;
  R_az(0,0) = adaptive_initialized_
    ? R_az_(0,0)
    : (config_.ground_constraint_az_sigma * config_.ground_constraint_az_sigma);

  auto h_az = [](const StateVector& x) -> Eigen::Matrix<double, 1, 1> {
    Eigen::Matrix<double, 1, 1> m;
    m[0] = x[AZ];
    return m;
  };
  auto az_innovation = ukf_.update<1>(z_az, h_az, R_az);
  adapt_R<1>(R_az_, R_az_floor_, az_innovations_, az_innovation,
             config_.adaptive_ground_constraint);

  // ── Z position = 0: flat-terrain pseudo-measurement ─────────────────────
  // When enabled, tells the filter the robot's altitude above its starting
  // reference is ~0. Sigma of 0.3m beats GPS altitude noise (5m std dev on
  // NCLT) and prevents GPS-altitude oscillations from accumulating. Only
  // enable when terrain is genuinely flat (campus, parking lots, warehouses).
  if (config_.ground_z_position_sigma > 0.0) {
    Eigen::Matrix<double, 1, 1> z_pos;
    z_pos[0] = 0.0;
    Eigen::Matrix<double, 1, 1> R_zpos;
    R_zpos(0,0) = config_.ground_z_position_sigma * config_.ground_z_position_sigma;
    auto h_zpos = [](const StateVector& x) -> Eigen::Matrix<double, 1, 1> {
      Eigen::Matrix<double, 1, 1> m;
      m[0] = x[Z];
      return m;
    };
    ukf_.update<1>(z_pos, h_zpos, R_zpos);
  }
}

void FusionCore::update_zupt(double timestamp_seconds, double noise_sigma) {
  if (!initialized_) return;

  // Once the GNSS has caught the wheels lying (see zupt_parked_motion_m), stop
  // believing them at all. Releasing the covariance suppression alone is not
  // enough: ZUPT itself pins velocity to zero, so it keeps fighting the GNSS
  // that is trying to pull the estimate along. Measured on a synthetic dead
  // encoder driving 20 m, releasing only the suppression recovered 7.4 m of it.
  if (parked_moving_detected_) return;

  // The wheels saying stopped is not evidence the robot is stopped. Ask the
  // accelerometer, which cannot be fooled by a dead encoder. See
  // zupt_accel_std_threshold for the measured separation and its limits.
  zupt_blocked_by_imu_ = false;
  if (config_.zupt_accel_std_threshold > 0.0) {
    const double astd = accel_magnitude_std();
    if (astd >= 0.0 && astd > config_.zupt_accel_std_threshold) {
      zupt_blocked_by_imu_ = true;
      return;
    }
  }

  // ZUPT is an opportunistic pseudo-measurement triggered by another sensor's
  // stamp. If that stamp lags the filter clock (inter-sensor skew), skip it
  // rather than let predict_to re-base the clock backward.
  if ((last_timestamp_ - timestamp_seconds) > config_.max_measurement_delay)
    return;

  predict_to(timestamp_seconds);

  // Fuse [VX=0, VY=0, WZ=0] using the encoder measurement function.
  // This is a pseudo-measurement: the robot asserts it is not moving.
  // Outlier rejection is intentionally skipped: ZUPT is only called when
  // the encoder already confirms near-zero velocity, so rejection would
  // fight against the one thing we know is true.
  sensors::EncoderMeasurement z = sensors::EncoderMeasurement::Zero();

  sensors::EncoderNoiseMatrix R = sensors::EncoderNoiseMatrix::Zero();
  double var = noise_sigma * noise_sigma;
  R(0,0) = var;
  R(1,1) = var;
  R(2,2) = var;

  ukf_.update<sensors::ENCODER_DIM>(z, sensors::zupt_measurement_function, R);
  // zupt_measurement_function observes z = WZ with NO bias term, which pins the rate
  // and turns the gyro reading into a direct measurement of the bias. This is the
  // only thing besides an absolute heading that separates the pair. See #150.
  gyro_bias_observed_ = true;

  // Hold the position covariance down while the robot is known to be still.
  // Deliberately NOT applied while coasting: coast inflation exists so the
  // filter can re-admit GNSS after a blackout, and quietly cancelling it here
  // would change a behaviour this function has nothing to do with.
  if (config_.zupt_position_noise_scale != 1.0 && !gnss_in_coast_) {
    ukf_.set_position_noise_scale(config_.zupt_position_noise_scale);
    zupt_holds_pos_noise_ = true;
  }
}


// Standard deviation of accelerometer magnitude over the last second, or -1
// while the window is still filling. See zupt_accel_std_threshold.
double FusionCore::accel_magnitude_std() const {
  if (acc_n_ < ACC_WIN) return -1.0;
  double mean = 0.0;
  for (int i = 0; i < acc_n_; ++i) mean += acc_mag_[i];
  mean /= acc_n_;
  double ss = 0.0;
  for (int i = 0; i < acc_n_; ++i) {
    const double d = acc_mag_[i] - mean;
    ss += d * d;
  }
  return std::sqrt(ss / (acc_n_ - 1));
}

// Median of the recent (filter yaw - GPS track bearing) samples, in degrees.
// Median rather than mean: one bearing taken over a slightly curved stretch is a
// large outlier, and the whole point is to report a SUSTAINED disagreement.
double FusionCore::xchk_median_deg() const {
  if (xchk_n_ <= 0) return 0.0;
  double v[XCHK_HISTORY];
  for (int i = 0; i < xchk_n_; ++i) v[i] = xchk_diff_deg_[i];
  std::sort(v, v + xchk_n_);
  return (xchk_n_ % 2) ? v[xchk_n_ / 2]
                       : 0.5 * (v[xchk_n_ / 2 - 1] + v[xchk_n_ / 2]);
}

// Re-admit GNSS after the filter has dead-reckoned far enough that its own
// estimate, not the receiver, is the thing that is wrong.
//
// Called from EVERY gate that counts a rejection, not just chi2. It used to live
// inside the chi2 branch, which meant any gate running earlier returned first and
// the counter climbed past every trigger while the code that acts on it was
// unreachable. Measured on NCLT 2012-06-15 with the continuity gate armed: the
// rejection sequence after the blackout ran 7 IMPLAUSIBLE_JUMP, 5 CHI2_FAILED,
// then 18 CONTINUITY_BREAK to the end of the run, and the filter finished 112 m
// out instead of 13 m. See issue #120.
//
// IMPLAUSIBLE_JUMP deliberately does NOT call this: that gate rejects on physics
// and must never be able to inflate P, or an outlier could talk its way in.

// Move the filter to where several mutually consistent fixes say it is, when the
// gate has been refusing them for long enough that it clearly will not come round.
//
// The whole safety of this rests on WHAT COUNTS AS EVIDENCE. Agreement with the
// filter is worthless here, because the filter is the thing in doubt. What is used
// instead is agreement among the fixes themselves AND agreement with wheel
// odometry, which the GNSS does not influence. A cluster of outliers can be
// internally consistent; it cannot also track the encoder.
//
// Returns true if it re-anchored.
bool FusionCore::maybe_reanchor(double timestamp_seconds)
{
  if (!config_.gnss_reanchor_enabled) return false;
  const int need = std::max(3, config_.gnss_reanchor_buffer_n);
  if ((int)reanchor_buf_.size() < need) return false;
  // Trigger 1, branch A: the gate is refusing most of what arrives.
  const int win = std::max(5, config_.gnss_reanchor_window);
  bool trigger_reject = false;
  if ((int)reanchor_recent_.size() >= win) {
    int rej = 0;
    for (bool r : reanchor_recent_) if (r) ++rej;
    trigger_reject =
      (double)rej / reanchor_recent_.size() >= config_.gnss_reanchor_reject_frac;
  }

  // Trigger 2, branch C: the fixes are being accepted and the filter is still
  // wrong, which shows up as an offset that keeps pointing the same way. Random
  // noise cancels over a buffer; a real offset does not.
  double mx = 0.0, my = 0.0;
  for (const auto& r : reanchor_buf_) { mx += r.x - r.fx; my += r.y - r.fy; }
  mx /= reanchor_buf_.size(); my /= reanchor_buf_.size();
  double spread = 0.0;
  for (const auto& r : reanchor_buf_)
    spread += std::hypot((r.x - r.fx) - mx, (r.y - r.fy) - my);
  spread /= reanchor_buf_.size();
  const double bias = std::hypot(mx, my);
  const bool trigger_bias =
    config_.gnss_reanchor_bias_trigger &&
    bias >= config_.gnss_reanchor_bias_m && bias > spread;

  if (!trigger_reject && !trigger_bias) return false;
  // Time bound. Nothing latches, so normal gating is already back; this only stops
  // a re-anchor storm while the filter settles.
  if (timestamp_seconds - reanchor_last_t_ < config_.gnss_reanchor_cooldown_s) return false;

  // Consistency: every fix-to-fix displacement must match the odometry distance
  // over the same interval. This is the test an outlier cluster fails.
  // The tolerance has to know about the receiver's own noise. A fixed 4 m was
  // tried and never fired on anything realistic: at 1 Hz with sigma 3 m fixes the
  // displacement between two consecutive fixes carries about 4.2 m of noise on
  // roughly 1 m of motion, so the check failed on healthy data. Scale it.
  for (size_t i = 1; i < reanchor_buf_.size(); ++i) {
    const auto& a = reanchor_buf_[i-1];
    const auto& b = reanchor_buf_[i];
    const double d_fix  = std::hypot(b.x - a.x, b.y - a.y);
    const double d_odom = std::abs(b.odom - a.odom);
    const double noise  = 3.0 * std::hypot(a.sigma, b.sigma);
    if (std::abs(d_fix - d_odom) > config_.gnss_reanchor_odom_tol_m + noise) return false;
  }
  // The NET displacement across the whole buffer is the stronger test: noise
  // averages down over the span while a real disagreement does not.
  const double net_fix = std::hypot(reanchor_buf_.back().x - reanchor_buf_.front().x,
                                    reanchor_buf_.back().y - reanchor_buf_.front().y);
  const double net_odom = std::abs(reanchor_buf_.back().odom - reanchor_buf_.front().odom);
  const double net_noise = 3.0 * std::hypot(reanchor_buf_.front().sigma,
                                            reanchor_buf_.back().sigma);
  if (std::abs(net_fix - net_odom) > config_.gnss_reanchor_odom_tol_m + net_noise)
    return false;

  const auto& last  = reanchor_buf_.back();
  const auto& first = reanchor_buf_.front();
  if (last.t - first.t <= 1e-6) return false;
  (void)first;

  const double pre_x = ukf_.state().x[X];
  const double pre_y = ukf_.state().x[Y];
  ukf_.reanchor_position(last.x, last.y, last.z,
                         config_.gnss_reanchor_sigma_xy,
                         config_.gnss_reanchor_sigma_xy * 2.0);

  // NO HEADING RESET. A re-anchor moves position only, and that is a measured
  // decision rather than an omission.
  //
  // There was a yaw reset here, taking heading from the bearing between the first
  // and last buffered fix. The comment beside it claimed position alone does not
  // fix 2012-09-28, whose fixes are accepted at a median mahalanobis of 0.526
  // while the error persists, and that the heading it left the gap with is why.
  // WITHDRAWN 2026-10-18. Disabling the reset moved 2012-09-28 from 13.750 to
  // 13.748, and with the bias trigger off, which is now the default, position RMSE
  // was unchanged to three decimals on all five sequences.
  //
  // Be precise about what that does and does not show, because the first version of
  // this comment said "bit-identical on all five" and that was wrong. Four of the
  // five ARE bit-identical. On 2012-08-20 the trajectories diverge from t=1345508586:
  // position by up to 0.798 m and a quaternion component by 0.934, which is a large
  // rotation, while the position RMSE lands on 46.671 either way. So the reset was
  // not inert in the STATE, it was inert in the position metric.
  //
  // And NCLT cannot settle it either way: ground_truth.tum carries an exactly
  // identity quaternion on every row, so the dataset has no heading to score against.
  // Removed because there is no evidence it helps and it is one more thing to be
  // wrong, not because it was proven to do nothing.
  //
  // Keeping position-only also means a re-anchor cannot rotate the estimate, so a
  // consumer sees a translation and never a heading discontinuity. UKF::reanchor_yaw
  // still exists and is still tested; nothing calls it. test_gnss_reanchor.cpp
  // asserts that a re-anchor leaves the quaternion untouched, so if a future
  // sequence needs heading the evidence for adding it has to be produced, not
  // assumed.
  reanchor_last_jump_ = std::hypot(ukf_.state().x[X] - pre_x,
                                   ukf_.state().x[Y] - pre_y);

  reanchor_last_t_ = timestamp_seconds;
  ++reanchor_count_;
  gnss_consecutive_rejects_ = 0;
  reanchor_buf_.clear();
  reanchor_recent_.clear();   // start the rate window fresh, so one re-anchor
                              // cannot immediately justify the next
  return true;
}

void FusionCore::maybe_inflate_for_recovery(
  const sensors::GnssPosMeasurement& innovation_pre)
{
  if (!reject_after_gap_) return;
  if (config_.gnss_recovery_rejection_n <= 0) return;
  if (gnss_consecutive_rejects_ % config_.gnss_recovery_rejection_n != 0) return;

  // Size the inflation from what the receiver is actually saying rather than
  // from a fixed constant. After a blackout the filter's error is whatever its
  // dead reckoning accumulated, and no constant brackets that: the old fixed
  // 50 m covers a short outage and does nothing after several minutes, which is
  // the case this exists for. Measured against 379 m of drift, the 50 m
  // inflation changed nothing and 1501 consecutive fixes were rejected.
  //
  // The vertical term is sized separately, because the gate is 3-DOF and an
  // altitude error the inflation never reaches can hold it shut on its own.
  const double innov_xy = std::hypot(innovation_pre[0], innovation_pre[1]);
  const double s2 = std::max(
      config_.gnss_p_inflate_sigma * config_.gnss_p_inflate_sigma,
      innov_xy * innov_xy);
  const double innov_z = std::abs(innovation_pre[2]);
  ukf_.inflate_position_covariance(s2, innov_z * innov_z);
  ++gnss_recovery_inflations_;
  gnss_recovery_last_sigma_ = std::sqrt(s2);
}

// At the start of a rejection sequence, decide whether GNSS was continuous (a
// persistent outlier like a multipath spike) or is returning after a gap (the
// filter may have dead-reckoned away from truth while blind). Only the latter
// justifies relaxing anything: see gnss_coast_min_gap_s. last_gnss_time_ is the
// last ACCEPTED fix, so the gap to it is small during a continuous spike and
// large after an outage. No-op once a cascade is already running, so the
// decision is made on its first fix and not revised by later ones.
void FusionCore::note_rejection_cascade_start(double timestamp_seconds) {
  const double gap = (last_gnss_time_ < 0.0)
                       ? std::numeric_limits<double>::infinity()
                       : (timestamp_seconds - last_gnss_time_);

  // The threshold has to be relative to how fast this receiver actually
  // publishes, not an absolute number of seconds. "A gap" means the receiver
  // missed an epoch it owed us, and at 1 Hz the healthy spacing between fixes IS
  // gnss_coast_min_gap_s, so an absolute 1.0 s test calls every single fix "after
  // a gap" and the protection it provides disappears exactly where it is needed.
  //
  // That is not a hypothetical rate. Six 2026-09 rover logs all run at a median
  // 1.00 s with no dropouts, and measured in SustainedSpikeAtOneHertz, a 120 s
  // sustained 300 m spike is rejected 600 times out of 600 at 5 Hz and dragged
  // the filter 301 m off at 1 Hz.
  //
  // cont_t_ holds the last few ACCEPTED fixes and is maintained whatever the
  // continuity gate is set to, so it is a clean reference: during a spike nothing
  // is accepted, so it still describes the cadence from before the trouble began.
  double min_gap = config_.gnss_coast_min_gap_s;
  if (cont_n_ >= 2) {
    const double mean_dt = (cont_t_[cont_n_ - 1] - cont_t_[0]) / (cont_n_ - 1);
    if (mean_dt > 1e-6) min_gap = std::max(min_gap, 2.0 * mean_dt);
  }
  const bool after_gap = (gap >= min_gap);

  // Re-decide on a GENUINE GAP even when a cascade is already running (#151).
  //
  // This used to return immediately whenever gnss_consecutive_rejects_ was non-zero, so
  // the decision was made on a cascade's first fix and never revised. The intent was
  // right: a sustained multipath spike must not be reclassified as an outage by its own
  // later fixes, which is what gnss_coast_min_gap_s exists to prevent.
  //
  // But it also meant a cascade that was ALREADY RUNNING when a blackout began kept the
  // decision it made before the blackout, and that decision is false. Measured on NCLT
  // 2012-08-20: at the end of the 246 s blackout the reject counter stood at 327, so the
  // "was there a gap" question had been answered 327 rejections earlier, when there was
  // no gap. reject_after_gap_ was latched false, so maybe_inflate_for_recovery could
  // never fire, so the filter could not re-acquire, so the cascade never ended, so the
  // counter never reset and the decision was never re-made. Self-perpetuating.
  //
  // The cost: the recovery inflation fired ONCE in a run with seven GNSS gaps, raising
  // gnss.p_inflate_sigma 40x changed ATE by 0.001 m, and the filter sat locked out for
  // 32 s discarding 161 fixes while its position covariance crawled from 38 to 48 m
  // against a 140 m innovation.
  //
  // A 246 s gap is not "a later fix in the same spike". It is a new physical event and
  // the cascade counter is bookkeeping, so the bookkeeping must not veto the physics.
  // Without a gap the original rule stands untouched.
  // Re-arm ONLY on a genuine hole in the received stream, not on a long run of
  // rejections. During a sustained spike fixes keep arriving at cadence, so rx_gap stays
  // small and the original rule is untouched: that is what
  // BlackoutDoesNotUnlockRecoveryForALaterSpike and SustainedSpikeStaysRejected check,
  // and a first attempt at this fix broke both by keying off the accepted-fix gap, which
  // never advances during a lockout and therefore looks like a permanent outage.
  if (gnss_consecutive_rejects_ != 0 && !(gnss_rx_gap_ >= min_gap)) return;

  if (after_gap) post_outage_unconfirmed_ = true;
  // Latched: an outage counts as ongoing until GNSS is demonstrably back, not
  // merely until one fix slipped through. See post_outage_unconfirmed_.
  reject_after_gap_ = after_gap || post_outage_unconfirmed_;
}

// Record the outcome currently in gnss_debug_ and stamp it. See OutcomeTally in
// fusioncore.hpp for why a single "last reason" field was not enough.
void FusionCore::note_gnss_outcome(double timestamp_seconds)
{
  // last_gnss_rejection_reason_ is documented as sticky: it names the most
  // recent REJECTED fix and survives later accepted ones, so a user who finds
  // GPS quiet can still see what dropped it. An accepted fix must not wipe it.
  // The tally below counts ACCEPTED anyway, which is how "the gate never fired"
  // stays distinguishable from "no fix ever arrived".
  if (gnss_debug_.reason != GnssRejectionReason::ACCEPTED)
    last_gnss_rejection_reason_ = gnss_debug_.reason;
  const int i = static_cast<int>(gnss_debug_.reason);
  if (i < 0 || i >= GNSS_REJECTION_REASON_COUNT) return;
  OutcomeTally& t = gnss_tally_[i];
  if (t.count == 0) t.first_seen = timestamp_seconds;
  t.last_seen = timestamp_seconds;
  ++t.count;
}

void FusionCore::note_mag_outcome(double timestamp_seconds)
{
  if (mag_debug_.reason != MagRejectionReason::ACCEPTED)
    last_mag_rejection_reason_ = mag_debug_.reason;
  const int i = static_cast<int>(mag_debug_.reason);
  if (i < 0 || i >= MAG_REJECTION_REASON_COUNT) return;
  OutcomeTally& t = mag_tally_[i];
  if (t.count == 0) t.first_seen = timestamp_seconds;
  t.last_seen = timestamp_seconds;
  ++t.count;
}

bool FusionCore::update_gnss(
  double timestamp_seconds,
  const sensors::GnssFix& fix
) {
  if (!initialized_)
    throw std::runtime_error("FusionCore: update_gnss() called before init()");

  // Gap to the previous RECEIVED fix, computed before the stamp is advanced, so it is
  // available to every gate below. See last_gnss_rx_time_ for why this and the gap to
  // the last ACCEPTED fix are different questions (#151).
  gnss_rx_gap_ = (last_gnss_rx_time_ < 0.0)
                   ? std::numeric_limits<double>::infinity()
                   : (timestamp_seconds - last_gnss_rx_time_);
  last_gnss_rx_time_ = timestamp_seconds;

  // Always populate what we know from the fix before any gate check
  gnss_debug_.hdop               = fix.hdop;
  gnss_debug_.vdop               = fix.vdop;
  gnss_debug_.satellites         = fix.satellites;
  gnss_debug_.fix_type           = static_cast<int>(fix.fix_type);
  gnss_debug_.chi2_threshold     = config_.outlier_threshold_gnss;
  gnss_debug_.in_coast_mode      = gnss_in_coast_;
  gnss_debug_.consecutive_rejects = gnss_consecutive_rejects_;

  // Record every RECEIVED fix with the odometry distance at that moment, before any
  // gate runs. The buffer has to describe the receiver, not the subset the filter
  // agreed with, or the consistency test is circular.
  if (config_.gnss_reanchor_enabled) {
    reanchor_buf_.push_back({timestamp_seconds, fix.x, fix.y, fix.z,
                             distance_traveled_,
                             ukf_.state().x[X], ukf_.state().x[Y],
                             fix.sigma_xy > 0.0 ? fix.sigma_xy : fix.hdop});
    const size_t cap = (size_t)std::max(3, config_.gnss_reanchor_buffer_n);
    while (reanchor_buf_.size() > cap) reanchor_buf_.pop_front();

    // Record the PREVIOUS fix's outcome here rather than at each of the many
    // return points, so there is exactly one place that can get it wrong.
    // NOT_PROCESSED only appears before the first fix, which is correctly skipped.
    if (gnss_debug_.reason != GnssRejectionReason::NOT_PROCESSED) {
      reanchor_recent_.push_back(gnss_debug_.reason != GnssRejectionReason::ACCEPTED);
      const size_t wcap = (size_t)std::max(5, config_.gnss_reanchor_window);
      while (reanchor_recent_.size() > wcap) reanchor_recent_.pop_front();
    }

    // Evaluate once per RECEIVED fix, here, rather than only on the rejection
    // paths. Branch C is the case where fixes are being ACCEPTED and the filter
    // is still wrong, so a rejection-only call site can never see it: the
    // synthetic reproduced that failure and fired zero times until this moved.
    maybe_reanchor(timestamp_seconds);
  }

  const StateMatrix& P_now = ukf_.state().P;
  gnss_debug_.position_sigma_x   = std::sqrt(std::max(P_now(X, X), 0.0));
  gnss_debug_.position_sigma_y   = std::sqrt(std::max(P_now(Y, Y), 0.0));

  if (!fix.is_valid(config_.gnss)) {
    gnss_debug_.accepted       = false;
    gnss_debug_.mahalanobis_sq = -1.0;
    // Order matches is_valid() so the reported reason is the gate that
    // actually fired. Naming the wrong gate sends people tuning a parameter
    // that was never involved, which is what happened on issue #73.
    if (!fix.is_finite())
      gnss_debug_.reason = GnssRejectionReason::NOT_FINITE;
    else if (fix.fix_type < config_.gnss.min_fix_type)
      gnss_debug_.reason = GnssRejectionReason::FIX_TYPE_LOW;
    else if (fix.satellites < config_.gnss.min_satellites)
      gnss_debug_.reason = GnssRejectionReason::MIN_SATS;
    else if (fix.has_sigma() && fix.sigma_xy > config_.gnss.max_sigma_xy)
      gnss_debug_.reason = GnssRejectionReason::SIGMA_XY_HIGH;
    else if (fix.has_sigma() && fix.sigma_z > config_.gnss.max_sigma_z)
      gnss_debug_.reason = GnssRejectionReason::SIGMA_Z_HIGH;
    // Skip the DOP branch when the DOP was invented rather than reported: see
    // GnssFix::dop_is_synthetic. Gating on a constant cannot separate a good fix
    // from a bad one, it can only reject all of them or none of them.
    else if (!fix.has_sigma() && !fix.dop_is_synthetic && fix.hdop > config_.gnss.max_hdop)
      gnss_debug_.reason = GnssRejectionReason::HDOP_HIGH;
    else if (!fix.has_sigma() && !fix.dop_is_synthetic && fix.vdop > config_.gnss.max_vdop)
      gnss_debug_.reason = GnssRejectionReason::VDOP_HIGH;
    else
      // is_valid() refused it and none of the branches above matched, which
      // means this chain has drifted out of step with is_valid(). Reporting
      // MIN_SATS here, as it used to, sends the user to tune a parameter that
      // was never involved: the exact failure the comment above warns about.
      gnss_debug_.reason = GnssRejectionReason::QUALITY_OTHER;
    note_gnss_outcome(timestamp_seconds);
    return false;
  }

  // Check if this measurement is delayed
  bool is_delayed = (last_timestamp_ - timestamp_seconds) > config_.min_dt;

  if (is_delayed) {
    bool gnss_fused = false;
    double pre_update_speed_delayed = 0.0;
    bool applied = apply_delayed_measurement(timestamp_seconds, [&]() {
      predict_to(timestamp_seconds);
      pre_update_speed_delayed = std::sqrt(
        ukf_.state().x[VX] * ukf_.state().x[VX] +
        ukf_.state().x[VY] * ukf_.state().x[VY]);
      gnss_fused = apply_gnss_update(timestamp_seconds, fix);
    });
    if (!applied) {
      // apply_delayed_measurement only returns false before running the update,
      // so this is the one rejection apply_gnss_update never got to record.
      gnss_debug_.accepted = false;
      gnss_debug_.reason   = GnssRejectionReason::DELAY_TOO_LARGE;
      note_gnss_outcome(timestamp_seconds);
    }
    if (!applied || !gnss_fused) return false;
    update_distance_traveled(fix.x, fix.y, pre_update_speed_delayed);
    last_gnss_time_ = timestamp_seconds;
    ++update_count_;
    return true;
  }

  predict_to(timestamp_seconds);
  double pre_update_speed = std::sqrt(
    ukf_.state().x[VX] * ukf_.state().x[VX] +
    ukf_.state().x[VY] * ukf_.state().x[VY]);
  if (!apply_gnss_update(timestamp_seconds, fix)) return false;
  update_distance_traveled(fix.x, fix.y, pre_update_speed);
  last_gnss_time_ = timestamp_seconds;
  ++update_count_;
  return true;
}

bool FusionCore::apply_gnss_update(
  double timestamp_seconds,
  const sensors::GnssFix& fix)
{
  sensors::GnssPosMeasurement z;
  z[0] = fix.x;
  z[1] = fix.y;
  z[2] = fix.z;

  // Start with message covariance or HDOP-based estimate
  sensors::GnssPosNoiseMatrix R = sensors::gnss_pos_noise_matrix(config_.gnss, fix);

  // Keep a copy of the raw measurement noise before adaptive inflation.
  // Adaptive R captures temporal bias in GPS position (multipath, foliage) and
  // is used to reduce Kalman gain when GPS is unreliable. But sigma_hdg for GPS
  // track heading fusion is a geometric question (is the displacement long enough
  // relative to GPS noise?), which should use the per-fix measurement noise, not
  // the inflated adaptive noise. Using inflated R here would cause high-multipath
  // sequences to stop fusing GPS heading entirely, leaving encoder WZ bias
  // uncorrected for the rest of the mission.
  sensors::GnssPosNoiseMatrix R_meas = R;

  // Inflate R toward the adaptive estimate once the window has enough data.
  // Only inflate: if GPS is actually good, R_gnss_ stays near message R and max() is a no-op.
  // When GPS is consistently biased (multipath, foliage), R_gnss_ reflects the true error
  // magnitude and Kalman gain shrinks accordingly. Full-covariance fixes are left untouched:
  // the receiver already knows its own noise.
  if (adaptive_initialized_ && config_.adaptive_gnss && !fix.has_full_covariance && gnss_innovations_.ready()) {
    for (int i = 0; i < 3; ++i)
      R(i,i) = std::max(R(i,i), R_gnss_(i,i));
  }

  // While the wheels say the robot is parked, measure what the receiver actually
  // is and correct R by that, per axis. See zupt_gnss_noise_scale in the header
  // for why there are two factors and why the correlation one usually dominates.
  //
  // Applied to the update only, never to R_meas, so the GPS track-heading gate
  // keeps judging geometry on the receiver's real reported noise.
  // Is the robot actually parked, or has the wheel odometry died?
  //
  // Encoders that lose power report ZERO, not silence, so ZUPT fires and the
  // suppression below kicks in while the robot drives away. Net displacement
  // alone cannot separate the two: a genuinely parked receiver wandered 12.85 m
  // over 57 s on the 2026-09-07 log. Straightness can. That window measured
  // 0.37, because a parked receiver wanders and comes back, while a driving
  // robot goes one way and approaches 1.0.
  if (zupt_holds_pos_noise_ && config_.zupt_parked_motion_m > 0.0 &&
      !parked_moving_detected_) {
    if (!parked_fix_has_prev_) {
      parked_ref_x_ = fix.x; parked_ref_y_ = fix.y; parked_path_len_ = 0.0;
      parked_seg_n_ = 0;
    } else {
      parked_path_len_ += std::hypot(fix.x - parked_fix_prev_[0],
                                     fix.y - parked_fix_prev_[1]);
      ++parked_seg_n_;
    }
    const double disp = std::hypot(fix.x - parked_ref_x_, fix.y - parked_ref_y_);
    gnss_parked_straightness_ =
      (parked_path_len_ > 1e-6) ? disp / parked_path_len_ : 0.0;

    // Straightness cannot carry this decision on its own, and the numbers in
    // zupt_parked_motion_straightness say why: it runs on every prefix of the
    // parked window, not on the whole window the threshold was calibrated
    // against, and a short prefix of genuinely parked fixes reaches 0.902. So
    // ask the accelerometer too. A dead encoder reports zero, but it cannot
    // fake the vibration of a robot that is actually rolling, and that
    // separation is about 100x where straightness overlaps outright.
    const double astd = accel_magnitude_std();
    const bool imu_says_moving = (config_.zupt_accel_std_threshold <= 0.0)
      ? true   // the user turned the accelerometer check off, straightness alone
      : (astd > config_.zupt_accel_std_threshold);

    if (disp >= config_.zupt_parked_motion_m &&
        parked_seg_n_ >= kParkedMotionMinSegments &&
        gnss_parked_straightness_ >= config_.zupt_parked_motion_straightness &&
        imu_says_moving) {
      // The wheels are lying. Hand back everything the ZUPT suppression took so
      // GNSS can pull the estimate along instead of being drowned out.
      parked_moving_detected_ = true;
      ukf_.set_position_noise_scale(1.0);
      zupt_holds_pos_noise_ = false;
      reset_parked_gnss_evidence();
    }
  }

  if (zupt_holds_pos_noise_ && config_.zupt_gnss_noise_scale > 1.0) {
    // A window that spans a solution-type change is averaging two different error
    // processes. Standalone, SBAS, DGNSS, RTK float and RTK fixed each have their own
    // magnitude AND their own correlation time, so the r measured across a switch
    // describes neither side of it. Start again rather than carry it over.
    //
    // This is not hypothetical on the rover: the same receiver measured 160x more
    // smoothed than it declared on one pass and 13.6x more optimistic than it
    // declared after it picked up SBAS later the same day.
    if (parked_fix_n_ > 0.0 && fix.fix_type != parked_fix_type_) {
      reset_parked_gnss_evidence();
    }
    parked_fix_type_ = fix.fix_type;

    const std::array<double, 3> z{fix.x, fix.y, fix.z};
    parked_fix_n_ += 1.0;
    for (int k = 0; k < 3; ++k) {
      parked_fix_s_[k]  += z[k];
      parked_fix_ss_[k] += z[k] * z[k];
      if (parked_fix_has_prev_) parked_fix_slag_[k] += z[k] * parked_fix_prev_[k];
      parked_fix_prev_[k] = z[k];
    }
    parked_fix_has_prev_ = true;

    const double n = parked_fix_n_;
    if (n >= std::max(config_.zupt_gnss_min_samples, 3) ) {
      std::array<double, 3> scale{1.0, 1.0, 1.0};
      double obs_xy = 0.0, decl_xy = 0.0, corr_xy = 0.0;

      for (int k = 0; k < 3; ++k) {
        const double mean = parked_fix_s_[k] / n;
        // Bessel-corrected: at 5 samples the naive variance is 20% low and would
        // systematically under-correct a receiver that deserves correcting.
        const double var =
          std::max(parked_fix_ss_[k] - parked_fix_s_[k] * mean, 0.0) / (n - 1.0);
        const double observed = std::sqrt(var);
        const double declared = std::sqrt(std::max(R_meas(k, k), 1e-12));

        // How much worse the receiver measurably is than it says it is.
        const double ratio     = observed / declared;
        const double magnitude = std::max(ratio * ratio, 1.0);

        // How much of each fix the previous fix already told us. Clamped below
        // at 0 because a negative sample correlation on a short window is noise,
        // not evidence that the receiver is better than white, and above at 0.99
        // so a near-frozen receiver produces a large number rather than infinity.
        double correlation = 1.0;
        if (var > 1e-12) {
          const double r = std::clamp(
            (parked_fix_slag_[k] / (n - 1.0) - mean * mean) / var, 0.0, 0.99);
          correlation = (1.0 + r) / (1.0 - r);
          if (k < 2) corr_xy += 0.5 * r;
        }

        scale[k] = std::clamp(magnitude * correlation,
                              1.0, config_.zupt_gnss_noise_scale);
        if (k < 2) { obs_xy += 0.5 * observed; decl_xy += 0.5 * declared; }
      }

      // #145: stand down when the fix is further away than the scatter can explain.
      //
      // Everything above measures how much the RECEIVER repeats itself. None of it can
      // tell a receiver repeating a correlated error from a filter that is simply
      // biased, and it responds to both by refusing the correction. On
      // fc_field_20260926_1755 that froze an 8.20 m error across 150 accepted fixes,
      // moving the estimate 0.279 m in total.
      //
      // The position innovation is the discriminator and it is free here: the GNSS
      // position measurement function IS the state position, so the offset is the plain
      // difference. It is compared against the scatter the receiver has actually shown
      // while parked, never against what it claims.
      if (config_.zupt_gnss_bias_ratio > 0.0 && obs_xy > 1e-6) {
        const double innov_xy = std::hypot(fix.x - ukf_.state().x[X],
                                           fix.y - ukf_.state().x[Y]);
        gnss_parked_bias_standdown_ =
          innov_xy > config_.zupt_gnss_bias_ratio * obs_xy;
        if (gnss_parked_bias_standdown_) {
          scale[0] = scale[1] = scale[2] = 1.0;
        }
      } else {
        gnss_parked_bias_standdown_ = false;
      }

      // R' = D R D with D = diag(sqrt(scale)) inflates each axis by its own
      // evidence while preserving the receiver's reported X/Y correlation, which
      // a single scalar multiply would also do but a per-axis one would not.
      const Eigen::Vector3d d(std::sqrt(scale[0]), std::sqrt(scale[1]),
                              std::sqrt(scale[2]));
      R = d.asDiagonal() * R * d.asDiagonal();

      gnss_parked_sigma_observed_ = obs_xy;
      gnss_parked_sigma_declared_ = decl_xy;
      gnss_parked_correlation_    = corr_xy;
      gnss_parked_inflation_      = 0.5 * (scale[0] + scale[1]);
    }
  }

  // Captured BEFORE the position update, because the GPS track-heading gates
  // below must judge the motion the robot was actually doing over the baseline,
  // not the velocity that this very fix just corrected. Same reasoning as Fix 8
  // in update_distance_traveled().
  const double pre_speed_for_hdg = std::sqrt(
      ukf_.state().x[VX] * ukf_.state().x[VX] +
      ukf_.state().x[VY] * ukf_.state().x[VY]);
  const double pre_yaw_rate_for_hdg = std::abs(ukf_.state().x[WZ]);

  double heading_sigma_rad = compute_heading_sigma_rad();
  double heading_sigma_deg = heading_sigma_rad * 180.0 / M_PI;
  gnss_debug_.heading_sigma_deg = heading_sigma_deg;

  bool heading_reliable = heading_validated_ &&
    (heading_sigma_deg <= config_.gnss_lever_arm_max_heading_sigma_deg);
  // Apply the antenna lever arm when heading is reliable (validated + sigma within
  // bounds) OR when the user opted in to applying it pre-heading-validation.
  // The pre-heading option turns GPS into an active yaw observation from startup,
  // safe when Mahalanobis gating is on and fixes are RTK-grade.
  bool use_lever_arm = !fix.lever_arm.is_zero()
                       && (heading_reliable || config_.gnss.apply_lever_arm_pre_heading);
  gnss_debug_.lever_arm_used = use_lever_arm;

  auto h_gnss = use_lever_arm
    ? sensors::gnss_pos_measurement_function_with_lever_arm(fix.lever_arm)
    : std::function<sensors::GnssPosMeasurement(const StateVector&)>(
        sensors::gnss_pos_measurement_function);

  // Fix-to-fix continuity, checked BEFORE chi2 because it is the test that can
  // actually see a metre-scale spike. chi2 compares a fix against the filter, so
  // its scale is S = H P H' + R and nothing under about 25 m looks surprising on
  // a consumer receiver. This compares a fix against the two before it, which
  // never involves P at all. See GnssParams::continuity_max_m.
  const bool cont_explicit = (config_.gnss.continuity_max_m > 0.0);
  const bool cont_learning  = (!cont_explicit && config_.gnss.continuity_auto &&
                               cont_learned_m_ <= 0.0);
  const double cont_limit   = cont_explicit ? config_.gnss.continuity_max_m
                                            : cont_learned_m_;
  if ((cont_explicit || config_.gnss.continuity_auto) && cont_n_ == CONT_HISTORY) {
    const double span = cont_t_[CONT_HISTORY - 1] - cont_t_[0];
    const double mean_dt = span / (CONT_HISTORY - 1);
    const double dt_new  = timestamp_seconds - cont_t_[CONT_HISTORY - 1];
    // Only while the fixes keep their cadence. Across a gap the receiver has
    // really travelled, and rejecting the first fix after an outage is exactly
    // the failure gnss_coast_min_gap_s exists to avoid.
    if (mean_dt > 1e-6 && dt_new > 1e-6 &&
        dt_new <= 2.0 * mean_dt && dt_new >= 0.5 * mean_dt) {
      // Least-squares line through the history, evaluated at the new stamp.
      // Time is measured from the history mean so the normal equations stay
      // well conditioned whatever the epoch.
      double t_bar = 0.0;
      for (int i = 0; i < CONT_HISTORY; ++i) t_bar += cont_t_[i];
      t_bar /= CONT_HISTORY;

      double sxx = 0.0, sx_x = 0.0, sx_y = 0.0, mx = 0.0, my = 0.0;
      for (int i = 0; i < CONT_HISTORY; ++i) {
        const double d = cont_t_[i] - t_bar;
        sxx  += d * d;
        sx_x += d * cont_x_[i];
        sx_y += d * cont_y_[i];
        mx   += cont_x_[i];
        my   += cont_y_[i];
      }
      mx /= CONT_HISTORY;
      my /= CONT_HISTORY;

      if (sxx > 1e-12) {
        const double d  = timestamp_seconds - t_bar;
        const double px = mx + (sx_x / sxx) * d;
        const double py = my + (sx_y / sxx) * d;
        const double resid = std::hypot(fix.x - px, fix.y - py);

        // Learn the receiver's own fix-to-fix scatter before gating on it.
        //
        // The alternative was shipping this off, which is what it did, and the
        // out-of-box filter then had no gate capable of seeing a metre-scale
        // spike at all: chi2 tests a fix against the FILTER, so its scale is
        // S = HPH' + R, and on the 2026-09-06 rover log a spike had to exceed
        // 29 m before it was rejected. The right threshold is a property of the
        // receiver, the receiver is right here, so measure it instead of asking
        // the user to read a header and run a tool over a bag.
        //
        // Margin: 1.5x the largest residual seen while learning. On the six
        // 2026-09 rover logs the largest residual across 1287 fixes was 3.81 m,
        // so this lands near 5.7 m, which would have rejected NOTHING on that
        // clean data. A hand-picked 4.0 caught injected spikes from 4 m up; this
        // is deliberately looser than that, because rejecting good fixes is the
        // failure that has cost this project most and an accepted 3 m spike
        // moves the trajectory about 0.25 m.
        //
        // Learned once and then held. A sliding estimate would be dragged upward
        // by exactly the spike train it is supposed to catch. The cost is that a
        // receiver calibrated under open sky carries that threshold into canopy,
        // where its honest scatter is larger; the 1.5x margin is the headroom for
        // that, and a run that starts rejecting shows up in the outcome tally.
        if (cont_learning) {
          if (resid > cont_learn_max_) cont_learn_max_ = resid;
          if (++cont_learn_n_ >= CONT_LEARN_N) {
            cont_learned_m_ = std::min(std::max(1.5 * cont_learn_max_, 2.0), 25.0);
          }
        } else if (cont_limit > 0.0 && resid > cont_limit) {
          gnss_debug_.accepted = false;
          gnss_debug_.reason   = GnssRejectionReason::CONTINUITY_BREAK;
          note_gnss_outcome(timestamp_seconds);
          ++gnss_outliers_;
          // This path increments the same counter the chi2 path uses to decide
          // whether a rejection sequence is a returning receiver or a spike, so
          // it has to answer that question too. Without this the chi2 block
          // below sees a non-zero counter, skips its own evaluation, and reuses
          // whatever reject_after_gap_ was left from an earlier cascade: a spike
          // during normal driving could inherit "this follows a gap" from a
          // genuine outage minutes earlier and unlock the recovery inflation.
          // A continuity rejection can only happen while fixes keep their
          // cadence (see the dt_new test above), so the answer here is normally
          // false, which is exactly the protection wanted.
          note_rejection_cascade_start(timestamp_seconds);
          gnss_consecutive_accepts_ = 0;
          ++gnss_consecutive_rejects_;
          // This gate runs BEFORE chi2 and returns, so without reaching the
          // recovery decision here a continuity cascade counts its way past every
          // trigger while nothing acts on it (#120). The innovation is not
          // computed yet on this path, so compute it, and only when the trigger
          // is actually due rather than on every rejection.
          if (reject_after_gap_ && config_.gnss_recovery_rejection_n > 0 &&
              gnss_consecutive_rejects_ % config_.gnss_recovery_rejection_n == 0) {
            sensors::GnssPosMeasurement innov_c;
            sensors::GnssPosNoiseMatrix S_c;
            ukf_.predict_measurement<sensors::GNSS_POS_DIM>(
              z, h_gnss, R, innov_c, S_c);
            maybe_inflate_for_recovery(innov_c);
            maybe_reanchor(timestamp_seconds);
          }
          return false;
        }
      }
    }
  }

  if (config_.outlier_rejection) {
    sensors::GnssPosMeasurement innovation_pre;
    sensors::GnssPosNoiseMatrix S;
    // Gate on SHORT-TERM consistency when the user has measured it, not on the
    // receiver's absolute accuracy. See GnssParams::outlier_sigma_xy for why the
    // two differ by a factor of tens and what that costs. The update below still
    // uses the full R: only the gate's view of the world changes here.
    sensors::GnssPosNoiseMatrix R_gate = R;
    if (config_.gnss.outlier_sigma_xy > 0.0) {
      const double v = config_.gnss.outlier_sigma_xy * config_.gnss.outlier_sigma_xy;
      R_gate.setZero();
      R_gate(0, 0) = v;
      R_gate(1, 1) = v;
      // Vertical is left on the receiver's own figure: height error is genuinely
      // worse than horizontal and is not what a multipath jump shows up in.
      R_gate(2, 2) = R(2, 2);
    }
    ukf_.predict_measurement<sensors::GNSS_POS_DIM>(z, h_gnss, R_gate, innovation_pre, S);

    // Compute Mahalanobis distance squared inline so it can be surfaced for observability.
    // This avoids calling is_outlier() which would run a second LDLT internally.
    double d2 = innovation_pre.dot(S.ldlt().solve(innovation_pre));
    gnss_debug_.mahalanobis_sq = d2;
    // Running maximum, so a whole run can be judged rather than a single fix.
    // A gate whose LARGEST innovation all run sits far below its threshold has
    // not been passing fixes, it has been unable to reject any. On a 2026-09-06
    // rover log the biggest of 222 fixes was 39x below firing while every fix
    // reported ACCEPTED, which reads exactly like a healthy run.
    if (d2 > gnss_chi2_max_) gnss_chi2_max_ = d2;
    ++gnss_chi2_samples_;

    // Physical plausibility gate: the fix cannot be farther from the predicted
    // position than the robot could have moved or drifted since the last accepted
    // fix (dead-reckoning error <= distance traveled <= max_speed * dt). This
    // catches an adversarial outlier cluster at a blackout boundary that a
    // coast-relaxed chi2 gate would admit. It is checked filter-vs-fix (not
    // GPS-to-GPS) so it scales with the gap and is immune to the cluster being
    // internally self-consistent. Rejected fixes do NOT count toward coast, so
    // an outlier can never inflate P and relax the gate.
    if (config_.gnss_max_speed > 0.0 && last_gnss_time_ >= 0.0) {
      double gap_s = timestamp_seconds - last_gnss_time_;
      double offset_xy = std::sqrt(innovation_pre[0]*innovation_pre[0] +
                                   innovation_pre[1]*innovation_pre[1]);
      // Three terms, and each one is a different thing the offset can legitimately
      // contain: how far the robot could physically have moved, a fixed allowance
      // for prediction error, and the receiver's own noise. The last term is what
      // was missing: without it the bound is pure absolute metres and cannot tell
      // an impossible jump from ordinary noise on a receiver whose sigma happens
      // to be comparable to the bound. See the config comment for the numbers.
      const double sigma_term = fix.has_sigma()
        ? config_.gnss_max_speed_sigma_k * fix.sigma_xy
        : 0.0;
      // How uncertain the PREDICTION is. Without this the bound assumes the
      // prediction is as trustworthy as the robot's own motion, which stops
      // being true the moment GPS goes away: after a blackout the filter's
      // drift, not the robot's speed, is what puts the fix far from the
      // prediction. Rejecting on that basis discards the one measurement that
      // would fix the drift, and the filter never re-acquires. See the config
      // comment for the measured NCLT case.
      const StateMatrix& P_now = ukf_.state().P;
      const double pred_sigma_xy = std::sqrt(
          std::max(P_now(X, X), 0.0) + std::max(P_now(Y, Y), 0.0));
      const double drift_term = config_.gnss_max_speed_drift_k * pred_sigma_xy;

      double max_offset = config_.gnss_max_speed * std::max(gap_s, 0.0) +
                          config_.gnss_max_speed_margin +
                          sigma_term +
                          drift_term;
      if (offset_xy > max_offset) {
        ++gnss_outliers_;
        gnss_debug_.accepted = false;
        gnss_debug_.reason   = GnssRejectionReason::IMPLAUSIBLE_JUMP;
        // Record it for get_status() too, not just the per-fix debug struct.
        // Without this the status topic reports NOT_PROCESSED, the enum's
        // initial value, so a user watching gnss_last_reject_reason sees a fix
        // vanish for no stated reason. On the 2026-08-03 field run this hid 158
        // rejections behind a meaningless label while the outlier counter rose.
        note_gnss_outcome(timestamp_seconds);
        return false;  // do not touch the coast counters: an outlier must not relax the gate
      }
    }

    if (d2 > config_.outlier_threshold_gnss) {
      ++gnss_outliers_;
      gnss_debug_.accepted = false;
      gnss_debug_.reason   = GnssRejectionReason::CHI2_FAILED;
      note_gnss_outcome(timestamp_seconds);

      if (config_.gnss_coast_n > 0) {
        // At the start of a rejection sequence, decide whether GPS was
        // continuous (a persistent outlier like a multipath spike) or is
        // returning after a gap (the filter may have drifted blind). Only the
        // latter justifies inflating P to re-admit GPS. last_gnss_time_ is the
        // last ACCEPTED fix, so the gap to it is small during a continuous
        // spike and large after an outage.
        note_rejection_cascade_start(timestamp_seconds);
        gnss_consecutive_accepts_ = 0;
        ++gnss_consecutive_rejects_;
        gnss_debug_.consecutive_rejects = gnss_consecutive_rejects_;
        if (reject_after_gap_ &&
            gnss_consecutive_rejects_ >= config_.gnss_coast_n && !gnss_in_coast_) {
          gnss_in_coast_ = true;
          gnss_debug_.in_coast_mode = true;
          ukf_.set_position_noise_scale(config_.gnss_coast_q_factor);
          ukf_.set_gyro_bias_noise_scale(config_.gnss_coast_q_bias_factor);
        }
        maybe_inflate_for_recovery(innovation_pre);
        // Widening P is not enough on its own: measured, the gate still rejects
        // 81% of fixes during recovery. This moves the filter when the fixes
        // agree with each other and with odometry.
        maybe_reanchor(timestamp_seconds);
      }
      return false;
    }
  } else {
    gnss_debug_.mahalanobis_sq = -1.0;
  }

  // Only accepted fixes become the continuity reference, so a rejected spike can
  // never poison the baseline that judges the next fix.
  // Newest at the end, oldest dropped off the front once it is full.
  // Never let the history span a GNSS gap. If it does, every statistic drawn
  // from it is nonsense, including the one used to decide whether it is
  // trustworthy: mean_dt becomes the average of a two-minute hole, the cadence
  // guard then accepts an equally huge dt_new as "normal", and the gate runs a
  // least-squares fit through the outage.
  //
  // Measured on NCLT 2012-06-15 with the gate armed, from the rejection itself:
  //   resid=236.3  limit=2.0  span=462.38  dt_new=144.79  mean_dt=115.60
  // 0.5*115.6 = 57.8 and 2.0*115.6 = 231.2, so dt_new=144.8 sat inside the
  // window and the check ran. 607 consecutive rejections, and since only
  // ACCEPTED fixes refresh the history it could never clear itself.
  if (cont_n_ >= 2) {
    const double buf_mean_dt =
        (cont_t_[cont_n_ - 1] - cont_t_[0]) / (cont_n_ - 1);
    if (buf_mean_dt > 1e-6 &&
        (timestamp_seconds - cont_t_[cont_n_ - 1]) > 2.0 * buf_mean_dt) {
      cont_n_ = 0;   // start a fresh track from this fix
    }
  }

  if (cont_n_ < CONT_HISTORY) {
    cont_x_[cont_n_] = fix.x;
    cont_y_[cont_n_] = fix.y;
    cont_t_[cont_n_] = timestamp_seconds;
    ++cont_n_;
  } else {
    for (int i = 0; i + 1 < CONT_HISTORY; ++i) {
      cont_x_[i] = cont_x_[i + 1];
      cont_y_[i] = cont_y_[i + 1];
      cont_t_[i] = cont_t_[i + 1];
    }
    cont_x_[CONT_HISTORY - 1] = fix.x;
    cont_y_[CONT_HISTORY - 1] = fix.y;
    cont_t_[CONT_HISTORY - 1] = timestamp_seconds;
  }

  // GPS accepted normally: exit coast mode and reset counter
  if (gnss_in_coast_) {
    gnss_in_coast_ = false;
    ukf_.set_position_noise_scale(1.0);
    ukf_.set_gyro_bias_noise_scale(1.0);
  }
  gnss_consecutive_rejects_ = 0;
  // Several in a row, not one. One fix landing near a drifted estimate proves
  // nothing, so the outage stays latched until the receiver has demonstrably
  // come back (see post_outage_unconfirmed_).
  // Zero disables confirmation and clears the latch on the first accepted fix.
  // The counter is still incremented when it does, so the two paths cannot
  // disagree about how many fixes have landed.
  ++gnss_consecutive_accepts_;
  if (config_.gnss_reacquire_confirm_fixes <= 0 ||
      gnss_consecutive_accepts_ >= config_.gnss_reacquire_confirm_fixes)
    post_outage_unconfirmed_ = false;

  Eigen::Matrix<double, sensors::GNSS_POS_DIM, 1> innovation =
    ukf_.update<sensors::GNSS_POS_DIM>(z, h_gnss, R);

  // Update observability state for accepted fix
  gnss_debug_.accepted           = true;
  gnss_debug_.reason             = GnssRejectionReason::ACCEPTED;
  note_gnss_outcome(timestamp_seconds);
  gnss_debug_.in_coast_mode      = false;
  gnss_debug_.consecutive_rejects = 0;
  last_gnss_innovation_norm_     = innovation.norm();

  // Track innovation for adaptive GNSS noise estimation
  adapt_R<sensors::GNSS_POS_DIM>(R_gnss_, R_gnss_floor_, gnss_innovations_, innovation, config_.adaptive_gnss);

  // GPS track heading fusion: fuse the displacement bearing as a yaw update.
  // This is the same mechanism navsat_transform uses for RL-EKF and directly
  // corrects heading from GPS geometry rather than relying on gyro bias estimation.
  // Displacement accumulates across multiple GPS fixes (using a separate reference
  // position that only advances when a heading fusion fires) so the baseline is
  // always large enough for the uncertainty to be meaningful.
  // Two guards before any of this runs.
  //
  // (a) A stronger absolute heading source makes this one harmful, not merely
  //     redundant. GPS track heading is course over ground, so on any curved
  //     path it differs from body heading by a real bias, and a biased
  //     measurement pulls the estimate wrong no matter how honest its R is.
  //     A dual antenna, a magnetometer, or a 9-axis IMU orientation all beat
  //     it outright, and the heading_source_ ladder already ranks them.
  //     Reported on issue #73: a Nav2 path that was straight without GPS became
  //     a zig-zag with it, on a robot with a perfectly good magnetometer.
  //
  // (b) The min_speed / max_yaw_rate parameters have always been documented as
  //     guarding track heading, but they only ever gated distance_traveled_ and
  //     the heading_validated_ flag in update_distance_traveled(). The fusion
  //     itself ran unguarded, so a slow turning robot fused its turn radius as
  //     a heading. Applying them here is what those parameters already promise.
  const bool have_stronger_heading =
      heading_validated_ && (heading_source_ == HeadingSource::DUAL_ANTENNA ||
                             heading_source_ == HeadingSource::MAGNETOMETER ||
                             heading_source_ == HeadingSource::IMU_ORIENTATION);
  const bool motion_suits_track_heading =
      (pre_speed_for_hdg    >= config_.gps_track_heading_min_speed) &&
      (pre_yaw_rate_for_hdg <= config_.gps_track_heading_max_yaw_rate);

  gnss_debug_.track_heading_skipped_stronger_source = have_stronger_heading;
  gnss_debug_.track_heading_skipped_motion          =
      !have_stronger_heading && !motion_suits_track_heading;

  gnss_debug_.track_heading_sigma_rad = -1.0;
  if (!config_.gps_track_heading_enabled) {
    gnss_debug_.track_heading_state = TrackHeadingState::NOT_ATTEMPTED;
  } else if (have_stronger_heading) {
    gnss_debug_.track_heading_state = TrackHeadingState::STRONGER_SOURCE;
  } else if (!motion_suits_track_heading) {
    gnss_debug_.track_heading_state = TrackHeadingState::MOTION_UNSUITABLE;
  }

  // An absolute heading source is in charge, so track heading does not fuse.
  // Check it anyway. The bearing between two accepted fixes is an independent
  // measurement of where the robot actually went, and it is the only thing here
  // capable of catching an absolute source that is confidently wrong. See
  // gps_track_heading_cross_check_deg for the case that prompted this.
  if (config_.gps_track_heading_enabled &&
      have_stronger_heading &&
      config_.gps_track_heading_cross_check_deg > 0.0) {
    if (!xchk_ref_set_) {
      xchk_ref_x_ = fix.x;
      xchk_ref_y_ = fix.y;
      xchk_ref_set_ = true;
      hdg_window_had_turn_ = false;
      hdg_window_turn_rad_ = 0.0;
    } else if (!motion_suits_track_heading || hdg_window_had_turn_) {
      // Same admissibility rules the fusion path uses. A bearing measured across
      // a turn, or at a crawl, describes the path and not the heading, so it
      // would manufacture a disagreement that is not there. Restart the window.
      xchk_ref_x_ = fix.x;
      xchk_ref_y_ = fix.y;
      hdg_window_had_turn_ = false;
      hdg_window_turn_rad_ = 0.0;
    } else {
      const double dx = fix.x - xchk_ref_x_;
      const double dy = fix.y - xchk_ref_y_;
      const double dist = std::hypot(dx, dy);
      if (dist >= config_.gps_track_heading_min_dist) {
        const double sigma_xy = std::sqrt((R_meas(0,0) + R_meas(1,1)) * 0.5);
        if (sigma_xy / dist <= config_.gps_track_heading_max_sigma) {
          double roll_s, pitch_s, yaw_s;
          const auto& st = ukf_.state();
          quat_to_euler(st.x[QW], st.x[QX], st.x[QY], st.x[QZ], roll_s, pitch_s, yaw_s);
          double d = yaw_s - std::atan2(dy, dx);
          while (d >  M_PI) d -= 2.0 * M_PI;
          while (d < -M_PI) d += 2.0 * M_PI;
          xchk_diff_deg_[xchk_i_] = d * 180.0 / M_PI;
          xchk_i_ = (xchk_i_ + 1) % XCHK_HISTORY;
          if (xchk_n_ < XCHK_HISTORY) ++xchk_n_;
        }
        xchk_ref_x_ = fix.x;
        xchk_ref_y_ = fix.y;
      }
    }
  }

  if (config_.gps_track_heading_enabled &&
      !have_stronger_heading &&
      motion_suits_track_heading) {
    if (!hdg_fix_set_) {
      // Initialize reference on first accepted fix; no heading yet.
      last_hdg_fix_x_ = fix.x;
      last_hdg_fix_y_ = fix.y;
      hdg_fix_set_    = true;
    } else if (hdg_window_had_turn_) {
      // A turn happened somewhere between last_hdg_fix_x_/y_ and this fix.
      // atan2(dy, dx) over that displacement would return the chord direction
      // across the turn, not the robot's actual heading -- and since
      // sigma_hdg below only reflects GPS noise vs. distance (not path
      // curvature), that wrong bearing could still look "confident" enough
      // to collapse the filter's own yaw covariance onto it (see
      // hdg_window_had_turn_'s declaration). Discard this window instead of
      // fusing: reset the reference to the current fix and start accumulating
      // a fresh, hopefully-straight baseline from here.
      // Publish it. Without this the branch assigns nothing, and because
      // gnss_debug_ is only cleared in init() and reset(), both fields carry the
      // previous fix's values into the bag: a discard reads as whatever gate
      // spoke last, with a baseline measured somewhere else entirely. The one
      // question this field exists to answer is then exactly the one it cannot.
      gnss_debug_.track_heading_state = TrackHeadingState::WINDOW_HAD_TURN;
      gnss_debug_.track_heading_baseline_m =
          std::hypot(fix.x - last_hdg_fix_x_, fix.y - last_hdg_fix_y_);
      last_hdg_fix_x_      = fix.x;
      last_hdg_fix_y_      = fix.y;
      hdg_window_had_turn_ = false;
      hdg_window_turn_rad_ = 0.0;
    } else {
      double dx   = fix.x - last_hdg_fix_x_;
      double dy   = fix.y - last_hdg_fix_y_;
      double dist = std::sqrt(dx*dx + dy*dy);

      gnss_debug_.track_heading_baseline_m = dist;

      if (dist < config_.gps_track_heading_min_dist) {
        gnss_debug_.track_heading_state = TrackHeadingState::BASELINE_SHORT;
      }

      if (dist >= config_.gps_track_heading_min_dist) {
        double sigma_xy  = std::sqrt((R_meas(0,0) + R_meas(1,1)) * 0.5);
        double sigma_hdg = sigma_xy / dist;
        gnss_debug_.track_heading_sigma_rad = sigma_hdg;

        if (sigma_hdg > config_.gps_track_heading_max_sigma) {
          gnss_debug_.track_heading_state = TrackHeadingState::SIGMA_HIGH;
        }

        if (sigma_hdg <= config_.gps_track_heading_max_sigma) {
          sensors::GnssHdgMeasurement z_hdg;
          z_hdg[0] = std::atan2(dy, dx);

          sensors::GnssHdgNoiseMatrix R_hdg;
          R_hdg(0,0) = sigma_hdg * sigma_hdg;

          constexpr unsigned int HDG_ANGLE_DIMS = 0b1;

          // Apply chi2 gate only after this fusion has fired at least once.
          // update_distance_traveled() sets heading_validated_=true at 5m (before
          // the 7.5m baseline needed for a reliable bearing), so heading_validated_
          // alone is not a safe guard. A large initial heading error (>75 deg)
          // would then cause every fusion attempt to be rejected, permanently
          // blocking heading correction.
          bool fuse = true;
          if (config_.outlier_rejection && gps_track_hdg_fused_) {
            sensors::GnssHdgMeasurement innov_pre;
            sensors::GnssHdgNoiseMatrix S_pre;
            ukf_.predict_measurement<sensors::GNSS_HDG_DIM>(
              z_hdg, sensors::gnss_hdg_measurement_function, R_hdg, innov_pre, S_pre, HDG_ANGLE_DIMS);
            fuse = !is_outlier<sensors::GNSS_HDG_DIM>(innov_pre, S_pre, config_.outlier_threshold_hdg);
          }

          gnss_debug_.track_heading_state =
            fuse ? TrackHeadingState::FUSED : TrackHeadingState::CHI2_FAILED;

          if (fuse) {
            ukf_.update<sensors::GNSS_HDG_DIM>(
              z_hdg, sensors::gnss_hdg_measurement_function, R_hdg, HDG_ANGLE_DIMS);
            gps_track_hdg_fused_ = true;

            if (!heading_validated_) {
              heading_validated_ = true;
              heading_source_    = HeadingSource::GPS_TRACK;
            }
          }

          // Advance reference only when sigma was acceptable. If sigma was too
          // high (distance not large enough relative to GPS noise), do NOT
          // advance; let the displacement keep accumulating until the baseline
          // is long enough for a reliable heading. With NCLT GPS (σ=3m) and
          // max_sigma=0.4 rad, fusion first fires at ~7.5m of displacement.
          last_hdg_fix_x_ = fix.x;
          last_hdg_fix_y_ = fix.y;
        }
        // else: sigma too high, keep accumulating displacement
      }
    }
  }

  // Rotation bootstrap last: it declines while a stronger source owns heading, and
  // gps_track_heading above is the stronger source whenever it can fire at all.
  try_fuse_gps_rotation_heading(timestamp_seconds, fix, R_meas);

  return true;
}

bool FusionCore::update_gnss_heading(
  double timestamp_seconds,
  const sensors::GnssHeading& heading
) {
  if (!initialized_)
    throw std::runtime_error("FusionCore: update_gnss_heading() called before init()");

  if (!heading.valid) return false;

  if (!heading.is_finite()) {
    heading_reason_ = HeadingRejectionReason::NOT_FINITE;
    return false;
  }

  if (reject_stale_from_skew(timestamp_seconds, last_hdg_raw_stamp_, hdg_stale_rejects_))
    return false;

  predict_to(timestamp_seconds);

  sensors::GnssHdgMeasurement z;
  z[0] = heading.heading_rad;

  sensors::GnssHdgNoiseMatrix R =
    sensors::gnss_hdg_noise_matrix(config_.gnss, heading);

  // Dimension 0 (heading) is an angle: wrap z_diff across ±π boundary
  constexpr unsigned int HDG_ANGLE_DIMS = 0b1;  // bit 0 = heading

  // While nothing has established a heading, this one sets it instead of being
  // gated. The filter's starting yaw of 0 is not a measurement, so gating the
  // receiver against it only asks whether the robot happened to start facing
  // east. It usually did not. Measured through the node with a 0.02 rad heading
  // at 5 Hz: a robot starting 120 degrees from yaw 0 had every heading rejected
  // for 55.70 s, and one starting at 170 degrees never got one accepted at all.
  // update_magnetometer() sets yaw on its first reading for the same reason, and
  // the track-heading and rotation-bootstrap paths skip their gate on first use.
  //
  // Roll and pitch stay as they are: gravity already observes them and a heading
  // says nothing about either. From the next heading on the gate works normally.
  if (heading_source_ == HeadingSource::NONE) {
    const State& s = ukf_.state();
    double roll, pitch, yaw_state;
    quat_to_euler(s.x[QW], s.x[QX], s.x[QY], s.x[QZ], roll, pitch, yaw_state);
    const double cy = std::cos(heading.heading_rad * 0.5);
    const double sy = std::sin(heading.heading_rad * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll  * 0.5), sr = std::sin(roll  * 0.5);
    ukf_.set_orientation(cr*cp*cy + sr*sp*sy,
                         sr*cp*cy - cr*sp*sy,
                         cr*sp*cy + sr*cp*sy,
                         cr*cp*sy - sr*sp*cy);

    heading_reason_    = HeadingRejectionReason::ACCEPTED;
    heading_validated_ = true;
    heading_source_    = HeadingSource::DUAL_ANTENNA;
    last_gnss_time_    = timestamp_seconds;
    ++update_count_;
    return true;
  }

  // Mahalanobis outlier rejection for heading
  if (config_.outlier_rejection) {
    sensors::GnssHdgMeasurement innovation_pre;
    sensors::GnssHdgNoiseMatrix S;
    ukf_.predict_measurement<sensors::GNSS_HDG_DIM>(
      z, sensors::gnss_hdg_measurement_function, R, innovation_pre, S, HDG_ANGLE_DIMS);
    heading_chi2_ = innovation_pre.dot(S.ldlt().solve(innovation_pre));
    if (is_outlier<sensors::GNSS_HDG_DIM>(innovation_pre, S, config_.outlier_threshold_hdg)) {
      ++hdg_outliers_;
      heading_reason_ = HeadingRejectionReason::CHI2_FAILED;
      return false;
    }
  }

  heading_reason_ = HeadingRejectionReason::ACCEPTED;
  gyro_bias_observed_ = true;   // an absolute heading anchors WZ, see fusioncore.hpp
  ukf_.update<sensors::GNSS_HDG_DIM>(
    z, sensors::gnss_hdg_measurement_function, R, HDG_ANGLE_DIMS);

  // Dual antenna heading is the strongest possible heading validation
  // Override any weaker source
  heading_validated_ = true;
  heading_source_    = HeadingSource::DUAL_ANTENNA;

  last_gnss_time_ = timestamp_seconds;
  ++update_count_;
  return true;
}

const State& FusionCore::get_state() const {
  return ukf_.state();
}


// Watch whether the IMU and the wheel encoders agree about which way the robot is
// turning. See the members in fusioncore.hpp for why this exists.
//
// Counts votes rather than requiring a continuous stretch of disagreement. A
// hand-driven rover corrects constantly, so its yaw rate crosses zero all the
// time: measured on the 2026-09-06 log, the longest unbroken interval with both
// sensors above even 0.05 rad/s was 0.9 s. A continuity rule would never fire on
// real driving, which is exactly the case this needs to catch.
//
// 0.08 rad/s (4.6 deg/s) is clear of gyro noise and of the phantom yaw a straight
// driving differential rover fabricates from wheel scale mismatch, while still
// admitting 44 percent of that log's samples, so votes accumulate quickly. A
// genuine direction change makes the two disagree briefly as one leads the other,
// which is why a supermajority over many samples is required rather than a streak.
void FusionCore::note_yaw_rate_sign(double stamp, double enc_wz)
{
  constexpr double TURNING_RAD_S  = 0.08;
  constexpr int    MIN_VOTES      = 200;
  constexpr double DISAGREE_RATIO = 0.80;
  constexpr double IMU_FRESH_SECS = 0.5;

  if (yaw_sign_conflict_) return;                       // latched, say it once
  if (yaw_sign_imu_stamp_ < 0.0) return;
  if (stamp - yaw_sign_imu_stamp_ > IMU_FRESH_SECS) return;

  const double imu_wz = yaw_sign_imu_wz_;
  // Both must agree the robot IS turning before their signs mean anything.
  if (std::fabs(imu_wz) < TURNING_RAD_S || std::fabs(enc_wz) < TURNING_RAD_S) return;

  ++yaw_sign_votes_;
  if ((imu_wz > 0.0) != (enc_wz > 0.0)) {
    ++yaw_sign_disagree_;
    yaw_sign_imu_sum_ += imu_wz;
    yaw_sign_enc_sum_ += enc_wz;
  }

  if (yaw_sign_votes_ >= MIN_VOTES &&
      static_cast<double>(yaw_sign_disagree_) / yaw_sign_votes_ >= DISAGREE_RATIO)
    yaw_sign_conflict_ = true;
}

FusionCoreStatus FusionCore::get_status() const {
  FusionCoreStatus status;
  status.initialized  = initialized_;
  status.update_count = update_count_;

  if (!initialized_) return status;

  const double stale = config_.stale_timeout;

  status.imu_health =
    last_imu_time_ < 0.0 ? SensorHealth::NOT_INIT :
    (last_timestamp_ - last_imu_time_) > stale ? SensorHealth::STALE :
    SensorHealth::OK;

  status.encoder_health =
    last_encoder_time_ < 0.0 ? SensorHealth::NOT_INIT :
    (last_timestamp_ - last_encoder_time_) > stale ? SensorHealth::STALE :
    SensorHealth::OK;

  status.gnss_health =
    last_gnss_time_ < 0.0 ? SensorHealth::NOT_INIT :
    (last_timestamp_ - last_gnss_time_) > stale ? SensorHealth::STALE :
    SensorHealth::OK;

  const StateMatrix& P = ukf_.state().P;
  status.position_uncertainty = P(0,0) + P(1,1) + P(2,2);

  // Heading observability
  status.heading_validated = heading_validated_;
  status.heading_source     = heading_source_;
  status.last_heading_sigma = last_heading_sigma_;
  status.observability      = observability();
  status.time_offset        = time_offset_last_;
  status.yaw_rate_sign_conflict = yaw_sign_conflict_;
  status.yaw_rate_turn_samples = yaw_sign_votes_;
  if (yaw_sign_votes_ > 0)
    status.yaw_rate_disagree_frac =
      static_cast<double>(yaw_sign_disagree_) / yaw_sign_votes_;
  if (yaw_sign_disagree_ > 0) {
    status.yaw_rate_imu_mean     = yaw_sign_imu_sum_ / yaw_sign_disagree_;
    status.yaw_rate_encoder_mean = yaw_sign_enc_sum_ / yaw_sign_disagree_;
  }
  status.heading_source    = heading_source_;
  status.continuity_limit_m   = (config_.gnss.continuity_max_m > 0.0)
                                  ? config_.gnss.continuity_max_m : cont_learned_m_;
  status.continuity_learned   = (config_.gnss.continuity_max_m <= 0.0 && cont_learned_m_ > 0.0);
  status.encoder_reason          = encoder_reason_;
  status.encoder_chi2            = encoder_chi2_;
  status.encoder_chi2_threshold  = config_.outlier_threshold_enc;
  status.imu_reason              = imu_reason_;
  status.imu_chi2                = imu_chi2_;
  status.vslam_reason            = vslam_reason_;
  status.vslam_chi2              = vslam_chi2_;
  status.heading_reason          = heading_reason_;
  status.heading_chi2            = heading_chi2_;
  status.zupt_accel_std       = accel_magnitude_std();
  status.zupt_blocked_by_imu  = zupt_blocked_by_imu_;
  status.heading_vs_track_deg = xchk_median_deg();
  status.heading_vs_track_n   = xchk_n_;
  status.distance_traveled = distance_traveled_;

  status.vslam_health =
    last_vslam_time_ < 0.0 ? SensorHealth::NOT_INIT :
    (last_timestamp_ - last_vslam_time_) > stale ? SensorHealth::STALE :
    SensorHealth::OK;

  status.mag_health =
    last_mag_time_ < 0.0 ? SensorHealth::NOT_INIT :
    (last_timestamp_ - last_mag_time_) > stale ? SensorHealth::STALE :
    SensorHealth::OK;

  // Outlier rejection counters
  status.gnss_outliers  = gnss_outliers_;
  status.imu_outliers   = imu_outliers_;
  status.enc_outliers   = enc_outliers_;
  status.hdg_outliers   = hdg_outliers_;
  status.vslam_outliers = vslam_outliers_;
  status.mag_outliers   = mag_outliers_;

  // Innovation norms from last accepted update per sensor
  status.gnss_innovation_norm    = last_gnss_innovation_norm_;
  status.imu_innovation_norm     = last_imu_innovation_norm_;
  status.encoder_innovation_norm = last_encoder_innovation_norm_;

  // Position 1-sigma from diagonal of P
  status.position_sigma_x = std::sqrt(std::max(P(0, 0), 0.0));
  status.position_sigma_y = std::sqrt(std::max(P(1, 1), 0.0));
  status.position_sigma_z = std::sqrt(std::max(P(2, 2), 0.0));

  // GPS coast mode
  status.gnss_in_coast           = gnss_in_coast_;
  status.gnss_consecutive_rejects = gnss_consecutive_rejects_;
  if (imu_rate_observed_n_ > 200) {
    status.imu_rate_observed_hz =
      static_cast<double>(imu_rate_observed_n_) / imu_rate_observed_sum_;
    if (config_.imu_fixed_rate_hz > 0.0) {
      const double ratio = status.imu_rate_observed_hz / config_.imu_fixed_rate_hz;
      status.imu_fixed_rate_mismatch = (ratio < 0.98 || ratio > 1.02);
    }
  }
  status.gnss_parked_sigma_observed = gnss_parked_sigma_observed_;
  status.gnss_parked_sigma_declared = gnss_parked_sigma_declared_;
  status.gnss_parked_correlation    = gnss_parked_correlation_;
  status.zupt_parked_but_moving     = parked_moving_detected_;
  status.gnss_parked_bias_standdown  = gnss_parked_bias_standdown_;
  status.gnss_recovery_inflations    = gnss_recovery_inflations_;
  status.gnss_reanchors                = reanchor_count_;
  status.gnss_reanchor_last_t          = reanchor_last_t_ > -1e17 ? reanchor_last_t_ : 0.0;
  status.gnss_reanchor_last_jump_m     = reanchor_last_jump_;
  status.gnss_reject_after_gap       = reject_after_gap_;
  status.gnss_consecutive_rejects_now = gnss_consecutive_rejects_;
  status.gnss_recovery_last_sigma    = gnss_recovery_last_sigma_;
  status.zupt_parked_straightness   = gnss_parked_straightness_;
  status.gnss_parked_inflation      = gnss_parked_inflation_;
  status.gnss_chi2_max       = gnss_chi2_max_;
  status.gnss_chi2_threshold = config_.outlier_threshold_gnss;
  status.gnss_chi2_samples   = gnss_chi2_samples_;
  status.gnss_last_rejection_reason = last_gnss_rejection_reason_;
  status.mag_last_rejection_reason = last_mag_rejection_reason_;

  // Inter-sensor clock-skew rejections
  status.imu_stale_rejects     = imu_stale_rejects_;
  status.encoder_stale_rejects = enc_stale_rejects_;
  status.mag_stale_rejects     = mag_stale_rejects_;
  status.hdg_stale_rejects     = hdg_stale_rejects_;

  return status;
}

bool FusionCore::update_pose(
  double timestamp_seconds,
  const sensors::VslamPose& pose)
{
  if (!initialized_)
    throw std::runtime_error("FusionCore: update_pose() called before init()");

  if (!pose.is_finite()) {
    vslam_reason_ = VslamRejectionReason::NOT_FINITE;
    return false;
  }

  bool is_delayed = (last_timestamp_ - timestamp_seconds) > config_.min_dt;

  if (is_delayed) {
    bool fused = false;
    bool applied = apply_delayed_measurement(timestamp_seconds, [&]() {
      predict_to(timestamp_seconds);

      sensors::VslamPoseMeasurement z;
      z[0] = pose.x; z[1] = pose.y; z[2] = pose.z;
      z[3] = pose.roll; z[4] = pose.pitch; z[5] = pose.yaw;

      sensors::VslamPoseNoiseMatrix R = sensors::vslam_pose_noise_matrix(config_.vslam, pose);

      // bit 5 = yaw (index 5 in the measurement vector): wrap across ±π
      constexpr unsigned int VSLAM_ANGLE_DIMS = 0b100000;

      if (config_.outlier_rejection) {
        sensors::VslamPoseMeasurement innov_pre;
        sensors::VslamPoseNoiseMatrix S;
        ukf_.predict_measurement<sensors::VSLAM_POSE_DIM>(
          z, sensors::vslam_pose_measurement_function, R, innov_pre, S, VSLAM_ANGLE_DIMS);
        vslam_chi2_ = innov_pre.dot(S.ldlt().solve(innov_pre));
        if (is_outlier<sensors::VSLAM_POSE_DIM>(innov_pre, S, config_.outlier_threshold_vslam)) {
          ++vslam_outliers_;
          vslam_reason_ = VslamRejectionReason::CHI2_FAILED;
          return;
        }
      }

      vslam_reason_ = VslamRejectionReason::ACCEPTED;
      auto innovation = ukf_.update<sensors::VSLAM_POSE_DIM>(
        z, sensors::vslam_pose_measurement_function, R, VSLAM_ANGLE_DIMS);
      adapt_R<sensors::VSLAM_POSE_DIM>(R_vslam_, R_vslam_floor_, vslam_innovations_, innovation, false);
      fused = true;
    });
    if (!applied || !fused) return false;
    update_distance_traveled(pose.x, pose.y);
    last_vslam_time_ = timestamp_seconds;
    ++update_count_;
    return true;
  }

  predict_to(timestamp_seconds);

  sensors::VslamPoseMeasurement z;
  z[0] = pose.x; z[1] = pose.y; z[2] = pose.z;
  z[3] = pose.roll; z[4] = pose.pitch; z[5] = pose.yaw;

  sensors::VslamPoseNoiseMatrix R = sensors::vslam_pose_noise_matrix(config_.vslam, pose);

  // bit 5 = yaw (index 5): wrap across ±π
  constexpr unsigned int VSLAM_ANGLE_DIMS = 0b100000;

  if (config_.outlier_rejection) {
    sensors::VslamPoseMeasurement innov_pre;
    sensors::VslamPoseNoiseMatrix S;
    ukf_.predict_measurement<sensors::VSLAM_POSE_DIM>(
      z, sensors::vslam_pose_measurement_function, R, innov_pre, S, VSLAM_ANGLE_DIMS);
    vslam_chi2_ = innov_pre.dot(S.ldlt().solve(innov_pre));
    if (is_outlier<sensors::VSLAM_POSE_DIM>(innov_pre, S, config_.outlier_threshold_vslam)) {
      ++vslam_outliers_;
      vslam_reason_ = VslamRejectionReason::CHI2_FAILED;
      return false;
    }
  }

  vslam_reason_ = VslamRejectionReason::ACCEPTED;
  auto innovation = ukf_.update<sensors::VSLAM_POSE_DIM>(
    z, sensors::vslam_pose_measurement_function, R, VSLAM_ANGLE_DIMS);
  adapt_R<sensors::VSLAM_POSE_DIM>(R_vslam_, R_vslam_floor_, vslam_innovations_, innovation, false);

  update_distance_traveled(pose.x, pose.y);
  last_vslam_time_ = timestamp_seconds;
  ++update_count_;

  // Validate heading from VSLAM travel (same path as GPS track)
  if (!heading_validated_ &&
      heading_source_ == HeadingSource::NONE) {
    if (distance_traveled_ >= config_.heading_observable_distance) {
      heading_validated_ = true;
      heading_source_    = HeadingSource::GPS_TRACK;
    }
  }

  return true;
}

bool FusionCore::update_magnetometer(
  double timestamp_seconds,
  double mx, double my, double mz)
{
  if (!initialized_)
    throw std::runtime_error("FusionCore: update_magnetometer() called before init()");

  mag_debug_ = MagnetometerDebug{};
  mag_debug_.chi2_threshold = config_.mag.chi2_threshold;
  const Eigen::Vector3d corrected_field =
    config_.mag.soft_iron * (Eigen::Vector3d(mx, my, mz) - config_.mag.hard_iron);
  mag_debug_.measured_field = corrected_field.norm();

  // Same guard as update_imu(), and the magnetometer needs it most. While no
  // heading source exists, the first reading below is written straight into
  // the orientation without meeting the chi2 gate, and the field-magnitude
  // check before it, when enabled, compares false against a NaN as well. So
  // nothing else stands between a NaN reading and the quaternion.
  if (!(std::isfinite(mx) && std::isfinite(my) && std::isfinite(mz))) {
    mag_debug_.reason = MagRejectionReason::NOT_FINITE;
    note_mag_outcome(timestamp_seconds);
    return false;
  }

  if (reject_stale_from_skew(timestamp_seconds, last_mag_raw_stamp_, mag_stale_rejects_))
    return false;

  predict_to(timestamp_seconds);

  // Reject readings taken in a locally disturbed field (motor, steel, rebar):
  // the magnitude no longer matches Earth's field, so the tilt-compensated
  // heading is untrustworthy in a way the 1-DOF chi2 gate below cannot reliably
  // catch. See sensors::mag_field_disturbed. Disabled when field_strength <= 0.
  if (sensors::mag_field_disturbed(mx, my, mz, config_.mag)) {
    ++mag_outliers_;
    mag_debug_.reason = MagRejectionReason::FIELD_MAGNITUDE;
    note_mag_outcome(timestamp_seconds);
    return false;
  }

  // Extract current roll and pitch from the filter state for tilt compensation.
  // Yaw is what we are about to measure, so we only need roll and pitch here.
  const State& s = ukf_.state();
  double roll, pitch, yaw_state;
  quat_to_euler(s.x[QW], s.x[QX], s.x[QY], s.x[QZ], roll, pitch, yaw_state);

  // Compute tilt-compensated heading from raw field vector
  double yaw_mag = sensors::mag_yaw_from_field(mx, my, mz, config_.mag, roll, pitch);

  // Fuse as a 1-DOF heading measurement, same path as dual-antenna GPS heading
  sensors::GnssHdgMeasurement z;
  z[0] = yaw_mag;

  sensors::GnssHdgNoiseMatrix R;
  R(0,0) = config_.mag.noise_rad * config_.mag.noise_rad;

  // bit 0 = dimension 0 (heading) is an angle: wrap innovation across +-pi
  constexpr unsigned int MAG_ANGLE_DIMS = 0b1;

  // Before anything is gated: if the filter has no absolute heading at all, this
  // reading ESTABLISHES one rather than being fused into one.
  //
  // The reason is that the filter's yaw is not a measurement of anything yet.
  // init() leaves it at 0 with P(QZ,QZ) = 1e-8, a hundredth of a degree of
  // claimed certainty about a number nobody ever took. Gating a magnetometer
  // against that is circular, and it locks out the one sensor that could fix it.
  // Measured on the rover 2026-09-15, the first time the mag was ever enabled:
  // 2499 clean readings, |B| steady at 56.46 uT, zero failed, and every single
  // one rejected CHI2_FAILED. The GPS track heading path above documents the
  // same trap and skips its own gate on first fusion for the same reason.
  //
  // Fusing ungated does not work either, twice over. The gain against a 1e-8
  // prior is nil, so an accepted update moves yaw by nothing; and waiting for
  // the covariance to grow enough to matter walks into the unbounded-quaternion
  // -covariance defect, where the sigma points spread far enough that the mean
  // stops meaning anything. Measured: yaw converged to -29.5 deg against a truth
  // of 40. So set it, once, and let the gate work normally from the next reading.
  //
  // Roll and pitch are kept as they are. They come from gravity and are already
  // observable, and this measurement says nothing about them.
  if (heading_source_ == HeadingSource::NONE) {
    const double cy = std::cos(yaw_mag * 0.5), sy = std::sin(yaw_mag * 0.5);
    const double cp = std::cos(pitch   * 0.5), sp = std::sin(pitch   * 0.5);
    const double cr = std::cos(roll    * 0.5), sr = std::sin(roll    * 0.5);
    ukf_.set_orientation(cr*cp*cy + sr*sp*sy,
                         sr*cp*cy - cr*sp*sy,
                         cr*sp*cy + sr*cp*sy,
                         cr*cp*sy - sr*sp*cy);

    heading_validated_ = true;
    heading_source_    = HeadingSource::MAGNETOMETER;
    last_mag_time_     = timestamp_seconds;
    ++update_count_;
    mag_debug_.accepted = true;
    mag_debug_.reason   = MagRejectionReason::ACCEPTED;
    note_mag_outcome(timestamp_seconds);
    return true;
  }

  if (config_.outlier_rejection) {
    sensors::GnssHdgMeasurement innov_pre;
    sensors::GnssHdgNoiseMatrix S;
    ukf_.predict_measurement<sensors::GNSS_HDG_DIM>(
      z, sensors::gnss_hdg_measurement_function, R, innov_pre, S, MAG_ANGLE_DIMS);
    const double mahalanobis_sq = innov_pre.dot(S.ldlt().solve(innov_pre));
    mag_debug_.mahalanobis_sq = mahalanobis_sq;
    if (mahalanobis_sq > config_.mag.chi2_threshold) {
      ++mag_outliers_;
      mag_debug_.reason = MagRejectionReason::CHI2_FAILED;
      note_mag_outcome(timestamp_seconds);
      return false;
    }
  }

  ukf_.update<sensors::GNSS_HDG_DIM>(
    z, sensors::gnss_hdg_measurement_function, R, MAG_ANGLE_DIMS);

  // Upgrade from GPS_TRACK, which needs metres of motion and degrades with
  // receiver noise, but never downgrade from DUAL_ANTENNA, a stronger source.
  if (!heading_validated_ ||
      heading_source_ == HeadingSource::GPS_TRACK) {
    heading_validated_ = true;
    heading_source_    = HeadingSource::MAGNETOMETER;
  }

  last_mag_time_ = timestamp_seconds;
  ++update_count_;
  mag_debug_.accepted = true;
  mag_debug_.reason = MagRejectionReason::ACCEPTED;
  note_mag_outcome(timestamp_seconds);
  return true;
}

} // namespace fusioncore
