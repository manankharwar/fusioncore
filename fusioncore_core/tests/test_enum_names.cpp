// Every public enum has a name lookup in the core library, and every enumerator
// has a name.
//
// The names used to live only in the ROS node, and the table there has already
// drifted once: three GNSS rejection reasons were missing, so every fix those
// gates rejected was published as NOT_PROCESSED and a user watching the topic saw
// fixes vanish with no stated cause (#153).
//
// The switches in fusioncore.cpp have no default case and are compiled with
// -Wswitch as an error, so an enumerator added without a name fails the build.
// What the compiler cannot check is checked here: that no enumerator shares a name
// with another or with the fallback, and that the name is the enumerator's own.
// Each test also pins the last enumerator, so appending one makes the test fail
// until it is walked here too.

#include <gtest/gtest.h>
#include "fusioncore/fusioncore.hpp"
#include <set>
#include <string>

using namespace fusioncore;
using fusioncore::sensors::GnssFixType;

namespace {

const char* const kFallback = "INVALID";

// Walks 0..last, which is every enumerator: all of these enums are contiguous
// from zero. Returns how many distinct, usable names were found.
template <typename E>
void expectEveryEnumeratorNamed(E last)
{
  const int count = static_cast<int>(last) + 1;
  std::set<std::string> seen;
  for (int i = 0; i < count; ++i) {
    const char* raw = to_string(static_cast<E>(i));
    ASSERT_NE(raw, nullptr) << "value " << i;
    const std::string name = raw;
    EXPECT_FALSE(name.empty()) << "value " << i << " has an empty name";
    EXPECT_NE(name, kFallback) << "value " << i << " has no name of its own";
    EXPECT_TRUE(seen.insert(name).second)
        << "value " << i << " shares the name " << name << " with another enumerator";
  }
  EXPECT_EQ(static_cast<int>(seen.size()), count);

  // One past the end is not an enumerator. If this fails, an enumerator was
  // appended: move `last` in the calling test so the new one is walked as well.
  EXPECT_STREQ(to_string(static_cast<E>(count)), kFallback);
  EXPECT_STREQ(to_string(static_cast<E>(-1)), kFallback);
}

}  // namespace

TEST(EnumNames, GnssFixType)
{
  expectEveryEnumeratorNamed(GnssFixType::RTK_FIXED);
  EXPECT_STREQ(to_string(GnssFixType::NO_FIX), "NO_FIX");
  EXPECT_STREQ(to_string(GnssFixType::RTK_FLOAT), "RTK_FLOAT");
}

TEST(EnumNames, HeadingSource)
{
  expectEveryEnumeratorNamed(HeadingSource::GPS_ROTATION);
  EXPECT_STREQ(to_string(HeadingSource::NONE), "NONE");
  // The node's own table had no entry for this one.
  EXPECT_STREQ(to_string(HeadingSource::GPS_ROTATION), "GPS_ROTATION");
}

TEST(EnumNames, GnssRejectionReason)
{
  expectEveryEnumeratorNamed(GnssRejectionReason::QUALITY_OTHER);
  EXPECT_EQ(static_cast<int>(GnssRejectionReason::QUALITY_OTHER) + 1,
            GNSS_REJECTION_REASON_COUNT);
  EXPECT_STREQ(to_string(GnssRejectionReason::NOT_PROCESSED), "NOT_PROCESSED");
  // The three that were once reported as NOT_PROCESSED.
  EXPECT_STREQ(to_string(GnssRejectionReason::IMPLAUSIBLE_JUMP), "IMPLAUSIBLE_JUMP");
  EXPECT_STREQ(to_string(GnssRejectionReason::SIGMA_XY_HIGH), "SIGMA_XY_HIGH");
  EXPECT_STREQ(to_string(GnssRejectionReason::CONTINUITY_BREAK), "CONTINUITY_BREAK");
}

TEST(EnumNames, TrackHeadingState)
{
  expectEveryEnumeratorNamed(TrackHeadingState::WINDOW_HAD_TURN);
  EXPECT_STREQ(to_string(TrackHeadingState::NOT_ATTEMPTED), "NOT_ATTEMPTED");
  EXPECT_STREQ(to_string(TrackHeadingState::FUSED), "FUSED");
}

TEST(EnumNames, EncoderRejectionReason)
{
  expectEveryEnumeratorNamed(EncoderRejectionReason::NOT_FINITE);
  EXPECT_STREQ(to_string(EncoderRejectionReason::CHI2_FAILED), "CHI2_FAILED");
}

TEST(EnumNames, ImuRejectionReason)
{
  expectEveryEnumeratorNamed(ImuRejectionReason::NOT_FINITE);
  EXPECT_STREQ(to_string(ImuRejectionReason::CHI2_ROLL_PITCH), "CHI2_ROLL_PITCH");
}

TEST(EnumNames, VslamRejectionReason)
{
  expectEveryEnumeratorNamed(VslamRejectionReason::NOT_FINITE);
  EXPECT_STREQ(to_string(VslamRejectionReason::ACCEPTED), "ACCEPTED");
}

TEST(EnumNames, HeadingRejectionReason)
{
  expectEveryEnumeratorNamed(HeadingRejectionReason::NOT_FINITE);
  EXPECT_STREQ(to_string(HeadingRejectionReason::ACCEPTED), "ACCEPTED");
}

TEST(EnumNames, MagRejectionReason)
{
  expectEveryEnumeratorNamed(MagRejectionReason::NOT_FINITE);
  EXPECT_EQ(static_cast<int>(MagRejectionReason::NOT_FINITE) + 1,
            MAG_REJECTION_REASON_COUNT);
  EXPECT_STREQ(to_string(MagRejectionReason::FIELD_MAGNITUDE), "FIELD_MAGNITUDE");
}

TEST(EnumNames, SensorHealth)
{
  expectEveryEnumeratorNamed(SensorHealth::NOT_INIT);
  EXPECT_STREQ(to_string(SensorHealth::OK), "OK");
  EXPECT_STREQ(to_string(SensorHealth::STALE), "STALE");
}
