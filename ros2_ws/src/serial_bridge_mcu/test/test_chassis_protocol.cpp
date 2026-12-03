// 用协议文档中的标准向量和黄金帧验证编解码
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <random>
#include <vector>

#include "serial_bridge_mcu/chassis_protocol.hpp"

using namespace serial_bridge_mcu;

namespace
{
// 文档 4.1 跨语言测试帧
const std::vector<std::uint8_t> kGolden = {
  0xaa, 0x55, 0x81, 0x1d, 0x2a, 0x3f, 0xe8, 0x03, 0x00, 0x00, 0xd2, 0x04, 0x00, 0x00,
  0xd2, 0xe9, 0xff, 0xff, 0x7d, 0x00, 0x06, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x02, 0x10, 0x02, 0x00, 0x01, 0x00, 0xc4, 0xaa};

std::vector<TelemetryFrame> decode_all(TelemetryDecoder & d, const std::vector<std::uint8_t> & bytes)
{
  std::vector<TelemetryFrame> out;
  d.feed(bytes.data(), bytes.size(), [&](const TelemetryFrame & f) {out.push_back(f);});
  return out;
}
}  // namespace

TEST(Crc, StandardCheckValue)
{
  const char * s = "123456789";
  EXPECT_EQ(crc16_ccitt_false(reinterpret_cast<const std::uint8_t *>(s), 9), 0x29B1);
}

TEST(Telemetry, GoldenFrameFields)
{
  ASSERT_EQ(kGolden.size(), kTelemetryFrameSize);
  auto f = parse_telemetry(kGolden.data());
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->seq, 42);
  EXPECT_EQ(f->flags, 0x3F);
  EXPECT_EQ(f->t_ms, 1000u);
  EXPECT_EQ(f->enc_left, 1234);
  EXPECT_EQ(f->enc_right, -5678);
  EXPECT_NEAR(f->gyro[0] * kGyroDpsPerLsb, 1.25, 1e-9);
  EXPECT_NEAR(f->gyro[1] * kGyroDpsPerLsb, -2.5, 1e-9);
  EXPECT_EQ(f->gyro[2], 0);
  EXPECT_EQ(f->acc[0], 0);
  EXPECT_EQ(f->acc[1], 0);
  EXPECT_NEAR(f->acc[2] * kAccGPerLsb, 0.999912, 1e-6);
  EXPECT_EQ(f->t_ms - f->enc_age_ms, 998u);
  EXPECT_EQ(f->t_ms - f->imu_age_ms, 999u);
}

TEST(Telemetry, BadCrcRejected)
{
  auto bad = kGolden;
  bad[10] ^= 0x01;
  EXPECT_FALSE(parse_telemetry(bad.data()).has_value());
}

TEST(Decoder, EverySplitPosition)
{
  for (std::size_t cut = 0; cut <= kGolden.size(); ++cut) {
    TelemetryDecoder d;
    std::vector<std::uint8_t> a(kGolden.begin(), kGolden.begin() + cut);
    std::vector<std::uint8_t> b(kGolden.begin() + cut, kGolden.end());
    auto r1 = decode_all(d, a);
    auto r2 = decode_all(d, b);
    EXPECT_EQ(r1.size() + r2.size(), 1u) << "cut=" << cut;
  }
}

TEST(Decoder, NoiseHelloStickyAndFakeHeader)
{
  std::vector<std::uint8_t> s = {'h', 'e', 'l', 'l', 'o', '\n', 0xAA, 0x55, 0x81, 0x1D, 0x00};
  s.insert(s.end(), kGolden.begin(), kGolden.end());
  s.insert(s.end(), kGolden.begin(), kGolden.end());  // 粘包
  auto broken = kGolden;
  broken[20] ^= 0xFF;
  s.insert(s.end(), broken.begin(), broken.end());     // 坏 CRC
  s.insert(s.end(), kGolden.begin(), kGolden.end());
  TelemetryDecoder d;
  auto r = decode_all(d, s);
  EXPECT_EQ(r.size(), 3u);
  EXPECT_GE(d.stats().crc_errors, 1u);
}

TEST(Decoder, RandomNoiseThenFrame)
{
  std::mt19937 rng(1);
  std::vector<std::uint8_t> s(100000);
  for (auto & b : s) {b = static_cast<std::uint8_t>(rng());}
  s.insert(s.end(), kGolden.begin(), kGolden.end());
  TelemetryDecoder d;
  std::size_t good = 0;
  // 分块喂入，模拟串口
  for (std::size_t i = 0; i < s.size(); i += 97) {
    const std::size_t n = std::min<std::size_t>(97, s.size() - i);
    d.feed(s.data() + i, n, [&](const TelemetryFrame & f) {if (f.t_ms == 1000) {++good;}});
  }
  EXPECT_EQ(good, 1u);
}

TEST(SpeedFrame, DocumentedSample)
{
  // seq=1，左 30RPM，右 -30RPM
  auto f = make_speed_frame(1, 300, -300);
  const std::array<std::uint8_t, 11> expect = {
    0xAA, 0x55, 0x01, 0x04, 0x01, 0x2C, 0x01, 0xD4, 0xFE, 0x21, 0x7D};
  EXPECT_EQ(f, expect);
}

TEST(SpeedFrame, Clamped)
{
  auto f = make_speed_frame(0, 5000, -5000);
  EXPECT_EQ(static_cast<std::int16_t>(f[5] | (f[6] << 8)), 1000);
  EXPECT_EQ(static_cast<std::int16_t>(f[7] | (f[8] << 8)), -1000);
}

TEST(TwistFrame, Vectors)
{
  // seq=6，线速度 100RPM，角速度 0
  const std::array<std::uint8_t, 11> fwd = {
    0xAA, 0x55, 0x02, 0x04, 0x06, 0xE8, 0x03, 0x00, 0x00, 0x00, 0x00};
  auto f = make_twist_frame(6, 1000, 0);
  for (int i = 0; i < 9; ++i) {EXPECT_EQ(f[i], fwd[i]) << i;}
  EXPECT_EQ(crc16_ccitt_false(f.data() + 2, 7), static_cast<std::uint16_t>(f[9] | (f[10] << 8)));
  // 角速度 +90°/s = 9000，-45°/s = -4500
  auto g = make_twist_frame(7, 0, 9000);
  EXPECT_EQ(static_cast<std::int16_t>(g[7] | (g[8] << 8)), 9000);
  auto h = make_twist_frame(8, -500, -4500);
  EXPECT_EQ(static_cast<std::int16_t>(h[5] | (h[6] << 8)), -500);
  EXPECT_EQ(static_cast<std::int16_t>(h[7] | (h[8] << 8)), -4500);
  EXPECT_EQ(h[2], 0x02);
}

TEST(TwistFrame, Clamped)
{
  auto f = make_twist_frame(0, 2000, 30000);
  EXPECT_EQ(static_cast<std::int16_t>(f[5] | (f[6] << 8)), 1500);
  EXPECT_EQ(static_cast<std::int16_t>(f[7] | (f[8] << 8)), 9000);
  auto g = make_twist_frame(0, -2000, -30000);
  EXPECT_EQ(static_cast<std::int16_t>(g[5] | (g[6] << 8)), -1500);
  EXPECT_EQ(static_cast<std::int16_t>(g[7] | (g[8] << 8)), -9000);
}

TEST(M0Clock, WrapAndRestart)
{
  M0Clock c;
  EXPECT_EQ(c.update(0xFFFFFFF0u), M0Clock::Result::kFirst);
  EXPECT_EQ(c.update(0x00000010u), M0Clock::Result::kForward);
  EXPECT_EQ(c.now_ms(), 0x100000010LL);
  EXPECT_EQ(c.update(0x00000005u), M0Clock::Result::kRestart);
}
