#include <gtest/gtest.h>
#include <limits>
#include "fusioncore/fusioncore.hpp"
#include "fusioncore/sensors/magnetometer.hpp"
#include "fusioncore/motion_model.hpp"
#include "fusioncore/state.hpp"

using namespace fusioncore;
using namespace fusioncore::sensors;

// Helper: create and initialize a FusionCore instance with magnetometer enabled
static FusionCore make_fc_with_mag() {
  FusionCoreConfig cfg;
  cfg.outlier_rejection = false;  // disable gating so every update fires
  cfg.mag.noise_rad     = 0.05;
  cfg.mag.chi2_threshold = 9.21;
  cfg.mag.declination_rad = 0.0;

  FusionCore fc(cfg);
  State initial;
  initial.P(X, X) = 1.0;
  initial.P(Y, Y) = 1.0;
  fc.init(initial, 0.0);
  return fc;
}

// ─── Test 1: mag_yaw_from_field flat, no tilt, pointing east ─────────────────

TEST(MagnetometerTest, FlatPointingEast) {
  MagParams p;
  // Flat, no roll/pitch, pointing east (yaw=0).
  // Magnetic north is ENU +y direction. With yaw=0 (robot pointing east),
  // m_body = [0, Bh, 0].
  double yaw = mag_yaw_from_field(0.0, 1.0, 0.0, p, 0.0, 0.0);
  EXPECT_NEAR(yaw, 0.0, 1e-9);
}

// ─── Test 2: mag_yaw_from_field flat, no tilt, pointing north ────────────────

TEST(MagnetometerTest, FlatPointingNorth) {
  MagParams p;
  // Pointing north (yaw=pi/2). m_body = [Bh, 0, 0].
  double yaw = mag_yaw_from_field(1.0, 0.0, 0.0, p, 0.0, 0.0);
  EXPECT_NEAR(yaw, M_PI / 2.0, 1e-9);
}

// ─── Test 3: mag_yaw_from_field flat, pointing west ──────────────────────────

TEST(MagnetometerTest, FlatPointingWest) {
  MagParams p;
  // Pointing west (yaw=pi). m_body = [0, -Bh, 0].
  double yaw = mag_yaw_from_field(0.0, -1.0, 0.0, p, 0.0, 0.0);
  EXPECT_NEAR(std::abs(yaw), M_PI, 1e-9);
}

// ─── The lockout found on the rover, 2026-09-15 ──────────────────────────────
// First time the magnetometer was ever enabled on real hardware it delivered
// 2499 clean readings, |B| steady at 56.46 uT, zero failed, and the filter
// rejected every single one of them with CHI2_FAILED.
//
// The cause is circular reasoning, not a bad sensor. The state is born at yaw 0
// with P(QZ,QZ) = 1e-8, which claims a hundredth of a degree of certainty about
// a heading nobody ever measured. A magnetometer that disagrees by any real
// amount then fails chi2 forever, so the one sensor able to fix heading is the
// one sensor locked out. The GPS track heading path already documents this trap
// and skips its own gate on first fusion; this path did not.
//
// NOTE the config here deliberately leaves outlier_rejection ON, unlike
// make_fc_with_mag(), because the gate is the thing under test.
TEST(MagnetometerTest, LockedOutByAHeadingTheFilterInvented) {
  FusionCoreConfig cfg;
  cfg.outlier_rejection   = true;     // the point of the test
  cfg.mag.noise_rad       = 0.05;
  cfg.mag.chi2_threshold  = 9.21;
  cfg.mag.declination_rad = 0.0;
  cfg.motion_model = create_motion_model("DifferentialDrive");

  FusionCore fc(cfg);
  State initial;
  initial.P(X, X) = 1.0;
  initial.P(Y, Y) = 1.0;
  fc.init(initial, 0.0);

  // The robot is genuinely pointing 40 degrees away from the yaw the filter
  // assumed. Field for a flat robot at yaw y is [Bh*sin(y), Bh*cos(y), 0]
  // under this convention (see FlatPointingNorth above).
  const double truth = 40.0 * M_PI / 180.0;
  const double bh = 25.6e-6;              // the rover's measured horizontal field
  const double mx = bh * std::sin(truth);
  const double my = bh * std::cos(truth);

  const double dt = 0.01, g = 9.80665;
  int accepted = 0;
  for (int step = 1; step * dt <= 120.0 + 1e-9; ++step) {
    const double t = step * dt;
    fc.update_imu(t, 0, 0, 0, 0, 0, g);
    if (step % 5 == 0)                      // 20 Hz, as the rover publishes
      if (fc.update_magnetometer(t, mx, my, 0.0)) ++accepted;
  }

  EXPECT_GT(accepted, 0)
    << "every magnetometer reading was rejected, which is the rover's 2499 for "
       "2499 all over again";

  double roll, pitch, yaw;
  const State& s = fc.get_state();
  quat_to_euler(s.x[QW], s.x[QX], s.x[QY], s.x[QZ], roll, pitch, yaw);
  EXPECT_NEAR(yaw, truth, 10.0 * M_PI / 180.0)
    << "heading never converged on the magnetometer; it sits at "
    << yaw * 180.0 / M_PI << " deg against a truth of " << truth * 180.0 / M_PI;

  EXPECT_EQ(fc.get_status().heading_source, HeadingSource::MAGNETOMETER)
    << "the magnetometer never became the heading source";
}

// And the gate must still WORK once heading is established, or the fix above
// would have traded a lockout for no outlier rejection at all.
TEST(MagnetometerTest, GateStillRejectsOnceHeadingIsEstablished) {
  FusionCoreConfig cfg;
  cfg.outlier_rejection   = true;
  cfg.mag.noise_rad       = 0.05;
  cfg.mag.chi2_threshold  = 9.21;
  cfg.mag.declination_rad = 0.0;
  cfg.motion_model = create_motion_model("DifferentialDrive");

  FusionCore fc(cfg);
  State initial;
  initial.P(X, X) = 1.0;
  initial.P(Y, Y) = 1.0;
  fc.init(initial, 0.0);

  const double bh = 25.6e-6;
  const double dt = 0.01, g = 9.80665;

  // Settle on a steady heading first.
  for (int step = 1; step * dt <= 120.0 + 1e-9; ++step) {
    const double t = step * dt;
    fc.update_imu(t, 0, 0, 0, 0, 0, g);
    if (step % 5 == 0) fc.update_magnetometer(t, 0.0, bh, 0.0);
  }
  ASSERT_EQ(fc.get_status().heading_source, HeadingSource::MAGNETOMETER);

  // Now hand it a reading 90 degrees out, the shape of a steel post or a motor.
  const bool taken = fc.update_magnetometer(120.5, bh, 0.0, 0.0);
  EXPECT_FALSE(taken)
    << "a 90 degree jump was accepted, so the chi2 gate is no longer doing "
       "anything once heading is established";
}

// ─── Test 4: Declination offset applied correctly ────────────────────────────

// This test used to assert yaw == +0.1 here, which pinned the formula's own sign
// error rather than the physics. A field straight along body +y means the body faces
// MAGNETIC east. With magnetic north 0.1 rad east of true north, magnetic east is
// 0.1 rad clockwise of true east, so the true ENU yaw is -0.1.
TEST(MagnetometerTest, DeclinationOffset) {
  MagParams p;
  p.declination_rad = 0.1;  // magnetic north 0.1 rad east of true north
  double yaw = mag_yaw_from_field(0.0, 1.0, 0.0, p, 0.0, 0.0);
  EXPECT_NEAR(yaw, -0.1, 1e-9);
}

// The physics, built forward: put the body at a known TRUE yaw, construct the field
// it would measure, and require the true yaw back. World field direction in ENU is
// (sin D, cos D); in a body at yaw psi it reads (sin(psi + D), cos(psi + D)).
TEST(MagnetometerTest, DeclinationRecoversTrueYaw) {
  for (double D : {-0.18, 0.0, 0.1, 0.27}) {
    MagParams p;
    p.declination_rad = D;
    for (double psi : {0.0, 1.0, -2.0, 3.0}) {
      const double yaw = mag_yaw_from_field(std::sin(psi + D), std::cos(psi + D), 0.0,
                                            p, 0.0, 0.0);
      const double err = std::atan2(std::sin(yaw - psi), std::cos(yaw - psi));
      EXPECT_NEAR(err, 0.0, 1e-9) << "D=" << D << " psi=" << psi;
    }
  }
}

// ─── Mounting yaw, kept apart from declination (issue #98) ───────────────────

// Field a level body at true ENU yaw psi reads, in the axes of a magnetometer that
// is rotated by mount about z from the body: (sin(psi + D + mount), cos(...)).
static Eigen::Vector3d level_field_in_sensor(double psi, double D, double mount) {
  return Eigen::Vector3d(std::sin(psi + D + mount), std::cos(psi + D + mount), 0.0);
}

static double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Each constant alone rotates the reported heading by exactly minus itself.
TEST(MagnetometerTest, MountYawOffsetAloneRotatesHeading) {
  const Eigen::Vector3d m(std::sin(0.4), std::cos(0.4), 0.0);
  MagParams base;
  const double yaw0 = mag_yaw_from_field(m.x(), m.y(), m.z(), base, 0.0, 0.0);
  for (double mount : {-1.6, -0.3, 0.25, 1.5708, 3.0}) {
    MagParams p;
    p.mount_yaw_offset_rad = mount;
    const double yaw = mag_yaw_from_field(m.x(), m.y(), m.z(), p, 0.0, 0.0);
    EXPECT_NEAR(wrap(yaw - yaw0), wrap(-mount), 1e-9) << "mount=" << mount;
  }
}

// A sensor turned 90 deg left has its +x along the body's +y. When the body faces
// magnetic east the field lies along body +y, so the sensor sees it on its own +x
// and, unaligned, would report a heading of +90 deg. With the mount set, the
// heading is the body's.
TEST(MagnetometerTest, MountYawOffsetQuarterTurn) {
  MagParams unset;
  EXPECT_NEAR(mag_yaw_from_field(1.0, 0.0, 0.0, unset, 0.0, 0.0), M_PI / 2.0, 1e-9);

  MagParams p;
  p.mount_yaw_offset_rad = M_PI / 2.0;
  EXPECT_NEAR(mag_yaw_from_field(1.0, 0.0, 0.0, p, 0.0, 0.0), 0.0, 1e-9);
}

// The two constants add: on level ground (mount, D) gives the same heading as
// (0, mount + D), and the forward model's true yaw comes back for every pair.
TEST(MagnetometerTest, MountYawOffsetAndDeclinationAdd) {
  for (double D : {-0.18, 0.0, 0.27}) {
    for (double mount : {-1.78, 0.0, 0.2, 1.5708}) {
      for (double psi : {0.0, 1.0, -2.0, 3.0}) {
        const Eigen::Vector3d m = level_field_in_sensor(psi, D, mount);

        MagParams both;
        both.declination_rad = D;
        both.mount_yaw_offset_rad = mount;
        const double yaw = mag_yaw_from_field(m.x(), m.y(), m.z(), both, 0.0, 0.0);
        EXPECT_NEAR(wrap(yaw - psi), 0.0, 1e-9)
          << "D=" << D << " mount=" << mount << " psi=" << psi;

        MagParams summed;
        summed.declination_rad = D + mount;
        const double yaw_summed =
          mag_yaw_from_field(m.x(), m.y(), m.z(), summed, 0.0, 0.0);
        EXPECT_NEAR(wrap(yaw - yaw_summed), 0.0, 1e-9)
          << "D=" << D << " mount=" << mount << " psi=" << psi;
      }
    }
  }
}

// Roll and pitch are body angles, so the mount rotation has to be undone before
// tilt compensation. With a real vertical field component, subtracting the mount
// after tilt compensation would be off by degrees here.
TEST(MagnetometerTest, MountYawOffsetHoldsWhenTilted) {
  const double D = 0.1;
  const double mount = 0.6;
  for (double roll : {-0.3, 0.0, 0.25}) {
    for (double pitch : {-0.35, 0.0, 0.2}) {
      for (double psi : {0.0, 1.2, -2.5}) {
        // Levelled field the tilt compensation should recover, with a downward
        // component like a mid-latitude site.
        const Eigen::Vector3d h(std::sin(psi + D), std::cos(psi + D), -0.8);
        const Eigen::Matrix3d tilt =
          (Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
        const Eigen::Vector3d m_body = tilt.transpose() * h;
        const Eigen::Vector3d m_sensor =
          Eigen::AngleAxisd(-mount, Eigen::Vector3d::UnitZ()) * m_body;

        MagParams p;
        p.declination_rad = D;
        p.mount_yaw_offset_rad = mount;
        const double yaw = mag_yaw_from_field(
          m_sensor.x(), m_sensor.y(), m_sensor.z(), p, roll, pitch);
        EXPECT_NEAR(wrap(yaw - psi), 0.0, 1e-9)
          << "roll=" << roll << " pitch=" << pitch << " psi=" << psi;
      }
    }
  }
}

// ─── Test 5: Hard iron correction ────────────────────────────────────────────

TEST(MagnetometerTest, HardIronCorrection) {
  MagParams p;
  p.hard_iron = Eigen::Vector3d(0.5, 0.3, 0.1);
  // Raw reading: true field [0, 1, 0] + hard iron bias
  double mx = 0.0 + 0.5;
  double my = 1.0 + 0.3;
  double mz = 0.0 + 0.1;
  double yaw = mag_yaw_from_field(mx, my, mz, p, 0.0, 0.0);
  EXPECT_NEAR(yaw, 0.0, 1e-9);
}

// ─── Test 6: Tilt compensation (pitched forward) preserves yaw ───────────────

TEST(MagnetometerTest, TiltCompensationPitch) {
  MagParams p;
  // Robot pointing east (yaw=0), pitched forward 20 deg.
  // m_world = [0, Bh=1, -Bv=0] (horizontal only for simplicity).
  // m_body = Ry(-pitch) * [0, 1, 0] = [sin(pitch)*0 + cos(pitch)*0, 1, 0] ... let me compute:
  // R^T = Rz(0)^T * Ry(-pitch) = Ry(-pitch) for yaw=0
  // Ry(-p)*[0,1,0] = [sin(p)*0+cos(p)*0 + ... ]
  // Actually: Ry(-p) = [[cos(p),0,-sin(p)],[0,1,0],[sin(p),0,cos(p)]]
  // m_body = [0*cos(p)+1*0+0*(-sin(p)), 0*0+1*1+0*0, 0*sin(p)+1*0+0*cos(p)]
  //        = [0, 1, 0] -- no change since m_world is purely y
  // So tilt compensation should also give yaw = 0
  double pitch = 20.0 * M_PI / 180.0;
  double yaw = mag_yaw_from_field(0.0, 1.0, 0.0, p, 0.0, pitch);
  EXPECT_NEAR(yaw, 0.0, 1e-6);
}

// ─── Test 7: update_magnetometer moves yaw toward measurement ────────────────

TEST(MagnetometerTest, UpdateMovesYawTowardMeasurement) {
  FusionCoreConfig cfg;
  cfg.outlier_rejection = false;
  cfg.mag.noise_rad     = 0.05;

  FusionCore fc(cfg);
  State initial;
  // Initialize with large yaw uncertainty so the filter accepts magnetometer corrections.
  // Default P[QW/QZ] is 1e-8, which would prevent convergence in any reasonable iteration count.
  initial.P(QW, QW) = 0.5;
  initial.P(QZ, QZ) = 0.5;
  fc.init(initial, 0.0);

  for (int i = 0; i < 20; ++i) {
    fc.update_imu(0.01 * i, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);
  }

  // yaw=pi/4 (northeast): mx=sin(pi/4), my=cos(pi/4) -> atan2(mx,my)=pi/4
  double target_yaw = M_PI / 4.0;
  double mx = std::sin(target_yaw);
  double my = std::cos(target_yaw);

  for (int i = 0; i < 300; ++i) {
    fc.update_magnetometer(0.2 + 0.01 * i, mx, my, 0.0);
  }

  const State& s = fc.get_state();
  double roll, pitch, yaw;
  quat_to_euler(s.x[QW], s.x[QX], s.x[QY], s.x[QZ], roll, pitch, yaw);
  // Tolerance is 3x noise_rad: UKF residual after many updates without
  // interleaved IMU updates is bounded by the measurement noise floor.
  EXPECT_NEAR(yaw, target_yaw, 0.15);
}

// ─── Test 8: update_magnetometer returns true on acceptance ──────────────────

TEST(MagnetometerTest, UpdateReturnsTrueOnAcceptance) {
  FusionCore fc = make_fc_with_mag();
  fc.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);

  bool accepted = fc.update_magnetometer(0.01, 0.0, 1.0, 0.0);
  EXPECT_TRUE(accepted);
}

// ─── Test 9: Chi-squared gate rejects outlier ────────────────────────────────

TEST(MagnetometerTest, Chi2GateRejectsOutlier) {
  FusionCoreConfig cfg;
  cfg.outlier_rejection  = true;
  cfg.mag.noise_rad      = 0.001;   // very tight: any deviation is an outlier
  cfg.mag.chi2_threshold = 9.21;

  FusionCore fc(cfg);
  State initial;
  fc.init(initial, 0.0);
  fc.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);

  // Establish a heading first. This used to feed the outlier as the very FIRST
  // reading, back when the gate ran against init()'s fabricated yaw of 0. That
  // is not a test of the gate, it is a test of the lockout that cost the rover
  // 2499 consecutive rejections on 2026-09-15: the first reading now sets
  // heading, because there is nothing yet to judge it against.
  ASSERT_TRUE(fc.update_magnetometer(0.01, 0.0, 1.0, 0.0));   // yaw=0, sets it

  // Now the filter genuinely knows it is at yaw=0. A pi/2 reading against
  // noise_rad=0.001 is a huge outlier and must be thrown out.
  bool accepted = fc.update_magnetometer(0.02, 1.0, 0.0, 0.0);  // yaw=pi/2
  EXPECT_FALSE(accepted);
  EXPECT_EQ(fc.get_magnetometer_debug().reason, MagRejectionReason::CHI2_FAILED);
  EXPECT_GT(fc.get_magnetometer_debug().mahalanobis_sq,
            fc.get_magnetometer_debug().chi2_threshold);
  EXPECT_EQ(fc.get_status().mag_last_rejection_reason, MagRejectionReason::CHI2_FAILED);
}

// ─── Test 10: heading_source set to MAGNETOMETER after first update ───────────

TEST(MagnetometerTest, HeadingSourceSetAfterUpdate) {
  FusionCore fc = make_fc_with_mag();
  fc.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);

  EXPECT_FALSE(fc.is_heading_valid());
  EXPECT_EQ(fc.heading_source(), HeadingSource::NONE);

  fc.update_magnetometer(0.01, 0.0, 1.0, 0.0);

  EXPECT_TRUE(fc.is_heading_valid());
  EXPECT_EQ(fc.heading_source(), HeadingSource::MAGNETOMETER);
}

// ─── Test 11: DUAL_ANTENNA heading not overridden by magnetometer ─────────────

TEST(MagnetometerTest, DualAntennaNotOverriddenByMag) {
  FusionCore fc = make_fc_with_mag();
  fc.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);

  // Set heading source to DUAL_ANTENNA manually via update_gnss_heading
  sensors::GnssHeading hdg;
  hdg.heading_rad  = 0.0;
  hdg.accuracy_rad = 0.01;
  hdg.valid        = true;
  fc.update_gnss_heading(0.01, hdg);

  EXPECT_EQ(fc.heading_source(), HeadingSource::DUAL_ANTENNA);

  // Now fuse a magnetometer update
  fc.update_magnetometer(0.02, 0.0, 1.0, 0.0);

  // Source must remain DUAL_ANTENNA
  EXPECT_EQ(fc.heading_source(), HeadingSource::DUAL_ANTENNA);
}

// ─── Test 12: mag_outliers incremented on rejection ───────────────────────────

TEST(MagnetometerTest, OutlierCounterIncremented) {
  FusionCoreConfig cfg;
  cfg.outlier_rejection  = true;
  cfg.mag.noise_rad      = 0.001;
  cfg.mag.chi2_threshold = 9.21;

  FusionCore fc(cfg);
  State initial;
  fc.init(initial, 0.0);
  fc.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);

  // A heading has to exist before a reading can be an outlier against it. See
  // Chi2GateRejectsOutlier above for why this line is here.
  ASSERT_TRUE(fc.update_magnetometer(0.01, 0.0, 1.0, 0.0));   // yaw=0, sets it

  fc.update_magnetometer(0.02, 1.0, 0.0, 0.0);  // outlier

  auto status = fc.get_status();
  EXPECT_GT(status.mag_outliers, 0);
}

// ─── Test 13: field-magnitude disturbance detection (pure helper) ─────────────
// A clean reading's corrected magnitude equals the local Earth field. A nearby
// motor or steel structure distorts the magnitude. The helper flags that, which
// the heading-only chi2 gate cannot.

TEST(MagnetometerTest, FieldDisturbanceHelper) {
  MagParams p;
  // Disabled by default (field_strength = 0): never flags, whatever the input.
  EXPECT_FALSE(mag_field_disturbed(99.0, 0.0, 0.0, p));

  p.field_strength  = 1.0;
  p.field_tolerance = 0.2;
  EXPECT_FALSE(mag_field_disturbed(0.6, 0.8, 0.0, p));  // |(.6,.8,0)| = 1.0, clean
  EXPECT_TRUE (mag_field_disturbed(1.5, 0.0, 0.0, p));  // 50% high, disturbed
  EXPECT_TRUE (mag_field_disturbed(0.5, 0.0, 0.0, p));  // 50% low, disturbed
}

// ─── Test 14: update_magnetometer rejects a disturbed-magnitude reading ───────
// The disturbed reading points the SAME direction (east) as a clean one, so the
// heading chi2 gate would accept it. The magnitude check is what rejects it.

TEST(MagnetometerTest, DisturbedFieldRejected) {
  FusionCoreConfig cfg;
  cfg.outlier_rejection  = true;
  cfg.mag.noise_rad      = 0.05;
  cfg.mag.chi2_threshold = 10.83;
  cfg.mag.field_strength  = 1.0;   // expect a unit-magnitude field
  cfg.mag.field_tolerance = 0.2;

  FusionCore fc(cfg);
  State s0;
  s0.P(QW, QW) = 0.5;
  s0.P(QZ, QZ) = 0.5;
  fc.init(s0, 0.0);
  fc.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);

  EXPECT_TRUE (fc.update_magnetometer(0.01, 0.0, 1.0, 0.0));  // clean, accepted
  EXPECT_FALSE(fc.update_magnetometer(0.02, 0.0, 1.6, 0.0));  // 60% high, rejected
  EXPECT_EQ(fc.get_magnetometer_debug().reason, MagRejectionReason::FIELD_MAGNITUDE);
  EXPECT_NEAR(fc.get_magnetometer_debug().measured_field, 1.6, 1e-9);
  EXPECT_EQ(fc.get_status().mag_last_rejection_reason, MagRejectionReason::FIELD_MAGNITUDE);
}

// ─── Test 15: magnetometer bounds heading drift from wheel slip in a blackout ─
// This is the lever for the long-blackout benchmark losses (#63/#64). During a
// multi-minute GPS outage a ground robot dead-reckons on wheel odometry + IMU.
// Wheel slip biases the odometry yaw rate and an unmodeled gyro bias compounds
// it, so heading error grows without bound (this is what makes a long blackout
// lose to a simpler 2D filter). A magnetometer adds a slip-immune absolute
// heading that bounds the error and makes the gyro bias observable. Two identical
// dead-reckoning runs, one fed the magnetometer at the true heading, prove it.
//
// Note: the magnetometer needs an independent rate reference (the wheel encoder
// here) to resolve the yaw / gyro-bias ambiguity. Mag + IMU alone, with no rate
// reference, is ill-conditioned over a long outage. Real ground robots always
// have wheel odometry, which is exactly this configuration.

TEST(MagnetometerTest, BoundsHeadingDriftFromSlipDuringBlackout) {
  auto run = [](bool use_mag) {
    FusionCoreConfig cfg;
    cfg.outlier_rejection     = true;
    cfg.outlier_threshold_imu = 15.09;
    cfg.outlier_threshold_enc = 11.34;
    cfg.mag.noise_rad         = 0.05;
    cfg.mag.chi2_threshold    = 10.83;
    cfg.encoder.vel_noise_wz  = 0.05;
    cfg.motion_model = create_motion_model("DifferentialDrive");
    FusionCore fc(cfg);
    State s0;
    s0.P(QW, QW) = 0.25;
    s0.P(QZ, QZ) = 0.25;
    fc.init(s0, 0.0);

    // Truth: driving straight east at 1 m/s (true yaw rate 0), GPS blacked out.
    // The gyro has a +0.02 rad/s bias; the wheels slip so odometry reports a
    // false +0.01 rad/s yaw rate. Both errors push heading the same way.
    // IMU 20 Hz, encoder 10 Hz, magnetometer 4 Hz over 90 s (kept coarse so the
    // test stays well under the CI timeout while still integrating enough drift).
    const double dt = 0.05, gyro_bias = 0.02, enc_slip_wz = 0.010;
    for (int step = 1; step * dt <= 90.0 + 1e-9; ++step) {
      double t = step * dt;
      fc.update_imu(t, 0.0, 0.0, gyro_bias, 0.0, 0.0, 9.80665);
      if (step % 2 == 0) fc.update_encoder(t, 1.0, 0.0, enc_slip_wz);
      if (use_mag && step % 5 == 0) fc.update_magnetometer(t, 0.0, 1.0, 0.0);
    }
    return std::fabs(fc.get_state().yaw());
  };

  double err_no_mag = run(false);
  double err_mag    = run(true);

  // Threshold lowered from 0.5 when ukf.alpha went 0.1 -> 1.0. This assertion is
  // a sanity check that the scenario produces meaningful drift, and its old value
  // was calibrated against a filter with Wm[0] = -99, i.e. against the bug. With
  // non-negative sigma weights the same gyro bias and encoder slip now produce
  // 0.41 rad instead of >0.5: the filter genuinely got better, so the baseline
  // moved. The two assertions that actually prove the magnetometer's value (the
  // absolute bound and the >80% reduction) are unchanged and still pass.
  EXPECT_GT(err_no_mag, 0.3);                 // odometry + gyro: heading still runs away (>~17 deg)
  EXPECT_LT(err_mag,    0.1);                  // magnetometer: bounded (<~6 deg)
  EXPECT_LT(err_mag,    err_no_mag * 0.2)      // mag cuts the heading error by >80%
      << "mag err " << err_mag << " vs no-mag " << err_no_mag;
}

// The reported measured_field and the gate's own decision are computed in two
// different places (fusioncore.cpp builds the vector for the debug struct,
// sensors::mag_field_disturbed builds it again to decide). They agree today.
// Nothing pinned them together, so a later edit to one could silently make the
// published number describe something the gate never tested. Calibration that
// is neither zero nor identity separates the two: a raw-magnitude version of
// either would give a visibly different answer here.
TEST(MagnetometerTest, ReportedFieldIsTheOneTheGateTested) {
  FusionCoreConfig cfg;
  cfg.outlier_rejection   = true;
  cfg.mag.noise_rad       = 0.05;
  cfg.mag.chi2_threshold  = 10.83;
  cfg.mag.field_strength  = 1.0;
  cfg.mag.field_tolerance = 0.2;
  cfg.mag.hard_iron       = Eigen::Vector3d(1.0, 0.0, 0.0);
  cfg.mag.soft_iron       = Eigen::Vector3d(0.5, 1.0, 1.0).asDiagonal();

  FusionCore fc(cfg);
  State s0;
  s0.P(QW, QW) = 0.5;
  s0.P(QZ, QZ) = 0.5;
  fc.init(s0, 0.0);
  fc.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.80665);

  // Corrected: diag(0.5,1,1) * ((1,1,0) - (1,0,0)) = (0,1,0), magnitude 1.0, on
  // target. The raw magnitude is 1.414, which the same gate would have rejected,
  // so accepting this proves the gate ran on the calibrated vector.
  EXPECT_TRUE(fc.update_magnetometer(0.01, 1.0, 1.0, 0.0));
  EXPECT_EQ  (fc.get_magnetometer_debug().reason, MagRejectionReason::ACCEPTED);
  EXPECT_NEAR(fc.get_magnetometer_debug().measured_field, 1.0, 1e-9);

  // Corrected: (0,1.6,0), magnitude 1.6, 60% high and rejected. The raw
  // magnitude here is 1.887, so measured_field reading 1.6 proves the published
  // number is the calibrated one too, not the raw one.
  EXPECT_FALSE(fc.update_magnetometer(0.02, 1.0, 1.6, 0.0));
  EXPECT_EQ  (fc.get_magnetometer_debug().reason, MagRejectionReason::FIELD_MAGNITUDE);
  EXPECT_NEAR(fc.get_magnetometer_debug().measured_field, 1.6, 1e-9);

  // The field gate returns before the chi2 gate runs, so there is no distance to
  // report. -1 is the sentinel for that, and it must not read as a passing 0.
  EXPECT_LT(fc.get_magnetometer_debug().mahalanobis_sq, 0.0);
}

// ─── Test 16: microtesla-instead-of-tesla parameter detection ─────────────────
// MagneticField is tesla, calibration tools print microtesla. Entering 50 for
// what should be 5e-5 makes mag_field_disturbed reject every reading, so the
// heading silently never appears. The node warns at configure time on this.

TEST(MagnetometerTest, MicroteslaParameterLooksWrong) {
  // Defaults must stay quiet: 0.0 means the gate is off / hard iron is
  // uncalibrated, not that someone got the units wrong.
  EXPECT_FALSE(mag_value_looks_like_microtesla(0.0));
  EXPECT_FALSE(mag_value_looks_like_microtesla(MagParams{}.field_strength));
  EXPECT_FALSE(mag_value_looks_like_microtesla(MagParams{}.hard_iron.norm()));

  // Real Earth field in tesla, across the plausible span. None of these flag.
  EXPECT_FALSE(mag_value_looks_like_microtesla(2.5e-5));
  EXPECT_FALSE(mag_value_looks_like_microtesla(5.0e-5));
  EXPECT_FALSE(mag_value_looks_like_microtesla(6.5e-5));

  // The same fields typed in microtesla. Every one of these is the bug.
  EXPECT_TRUE(mag_value_looks_like_microtesla(25.0));
  EXPECT_TRUE(mag_value_looks_like_microtesla(50.0));
  EXPECT_TRUE(mag_value_looks_like_microtesla(65.0));

  // Loose by design: the threshold sits well above any real field, so an
  // unusual-but-genuine tesla value is not second-guessed.
  EXPECT_FALSE(mag_value_looks_like_microtesla(kMagPlausibleTeslaMax));
  EXPECT_TRUE (mag_value_looks_like_microtesla(kMagPlausibleTeslaMax * 1.01));

  // hard_iron is checked by magnitude, the way the node passes it.
  EXPECT_FALSE(mag_value_looks_like_microtesla(
    Eigen::Vector3d(1.2e-5, -3.0e-6, 8.0e-6).norm()));
  EXPECT_TRUE (mag_value_looks_like_microtesla(
    Eigen::Vector3d(12.0, -3.0, 8.0).norm()));
}

// ─── Test 17: A reading carrying NaN never reaches the filter ─────────────────
//
// See GNSSTest.NonFiniteFixIsRejectedAndNamed and #103. The magnetometer is the
// worst place for one. While no heading source exists, the first reading is
// written straight into the orientation without meeting the chi2 gate (see
// LockedOutByAHeadingTheFilterInvented), so a NaN reading went directly into
// the quaternion and became the heading source. Both paths are covered, before
// and after a heading has been established.
TEST(MagnetometerTest, NonFiniteReadingIsRejectedAndNamed) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const double bh = 25.6e-6;   // the rover's measured horizontal field

  for (const bool heading_established : {false, true}) {
    for (int field = 0; field < 3; ++field) {
      for (const double bad : {nan, inf}) {
        FusionCoreConfig cfg;
        cfg.outlier_rejection   = true;
        cfg.mag.noise_rad       = 0.05;
        cfg.mag.chi2_threshold  = 9.21;
        cfg.mag.declination_rad = 0.0;
        FusionCore fc(cfg);
        State initial;
        fc.init(initial, 0.0);

        // A flat robot at yaw 0 reads [0, Bh, 0] (see FlatPointingNorth).
        const HeadingSource source_before = heading_established
          ? HeadingSource::MAGNETOMETER : HeadingSource::NONE;
        if (heading_established) {
          ASSERT_TRUE(fc.update_magnetometer(0.05, 0.0, bh, 0.0));
        }
        ASSERT_EQ(fc.get_status().heading_source, source_before);

        double reading[3] = {0.0, bh, 0.0};
        reading[field] = bad;
        EXPECT_FALSE(fc.update_magnetometer(0.1, reading[0], reading[1], reading[2]))
            << "field " << field << " = " << bad << " was accepted, heading "
            << (heading_established ? "established" : "not yet established");
        EXPECT_EQ(fc.get_magnetometer_debug().reason, MagRejectionReason::NOT_FINITE)
            << "field " << field << " = " << bad << " was not rejected as NOT_FINITE";
        EXPECT_EQ(fc.get_status().mag_last_rejection_reason, MagRejectionReason::NOT_FINITE);
        EXPECT_EQ(fc.mag_outcome_tally()[static_cast<int>(MagRejectionReason::NOT_FINITE)].count, 1)
            << "the rejection must be counted in the outcome tally";
        EXPECT_EQ(fc.get_status().heading_source, source_before)
            << "a rejected reading must not change the heading source";
        EXPECT_TRUE(fc.get_state().x.allFinite())
            << "field " << field << " = " << bad << " reached the state";
        EXPECT_TRUE(fc.get_state().P.allFinite())
            << "field " << field << " = " << bad << " reached the covariance";

        EXPECT_TRUE(fc.update_magnetometer(0.15, 0.0, bh, 0.0))
            << "an ordinary reading after field " << field << " was not accepted";
      }
    }
  }
}
