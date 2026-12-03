// 香橙派与 MSPM0 底盘串口协议 V1 的编解码（不依赖 ROS，可单独测试）
// 协议文档：robot_ws/src/香橙派底盘串口协议_V1.md
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace serial_bridge_mcu
{

// ---- 上行：M0 -> 香橙派，固定 36 字节 ----
constexpr std::uint8_t kHeader0 = 0xAA;
constexpr std::uint8_t kHeader1 = 0x55;
constexpr std::uint8_t kTelemetryType = 0x81;
constexpr std::uint8_t kTelemetryLen = 0x1D;  // 29 字节载荷
constexpr std::size_t kTelemetryFrameSize = 36;

// flags 位定义
constexpr std::uint8_t kFlagEncValid = 0x01;
constexpr std::uint8_t kFlagEncNew = 0x02;
constexpr std::uint8_t kFlagImuValid = 0x04;
constexpr std::uint8_t kFlagImuNew = 0x08;
constexpr std::uint8_t kFlagGyroCalibrated = 0x10;
constexpr std::uint8_t kFlagAttitudeValid = 0x20;
constexpr std::uint8_t kFlagEncBacklog = 0x40;
constexpr std::uint8_t kFlagGyroSaturated = 0x80;

constexpr std::uint16_t kAgeUnknown = 0xFFFF;

// ---- 下行：香橙派 -> M0，固定 11 字节 ----
constexpr std::uint8_t kSpeedType = 0x01;
constexpr std::uint8_t kSpeedLen = 0x04;
constexpr std::size_t kSpeedFrameSize = 11;
constexpr std::int16_t kSpeedLimit = 1000;  // 单位 0.1RPM，即 ±100RPM
constexpr std::uint8_t kTwistType = 0x02;   // 线速度＋角速度帧
constexpr std::int16_t kTwistLinearLimit = 1500;   // 单位 0.1RPM，即 ±150RPM
constexpr std::int16_t kTwistAngularLimit = 9000;   // 单位 0.01°/s，即 ±90°/s

// 单位换算
constexpr double kGyroDpsPerLsb = 0.01;
constexpr double kAccGPerLsb = 0.000244;
constexpr double kStandardGravity = 9.80665;

struct TelemetryFrame
{
  std::uint8_t seq = 0;
  std::uint8_t flags = 0;
  std::uint32_t t_ms = 0;
  std::int32_t enc_left = 0;
  std::int32_t enc_right = 0;
  std::int16_t gyro[3] = {0, 0, 0};
  std::int16_t acc[3] = {0, 0, 0};
  std::uint16_t enc_age_ms = 0;
  std::uint16_t imu_age_ms = 0;

  bool has(std::uint8_t mask) const {return (flags & mask) == mask;}
};

// CRC-16/CCITT-FALSE：多项式 0x1021，初值 0xFFFF，不反射，最终异或 0
inline std::uint16_t crc16_ccitt_false(const std::uint8_t * data, std::size_t size)
{
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= static_cast<std::uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ?
        static_cast<std::uint16_t>((crc << 1) ^ 0x1021) :
        static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

namespace detail
{
// 逐字节按小端读取，不依赖结构体内存布局
inline std::uint16_t read_u16(const std::uint8_t * p)
{
  return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}
inline std::uint32_t read_u32(const std::uint8_t * p)
{
  return static_cast<std::uint32_t>(p[0]) |
         (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) |
         (static_cast<std::uint32_t>(p[3]) << 24);
}
inline std::int16_t read_i16(const std::uint8_t * p)
{
  return static_cast<std::int16_t>(read_u16(p));
}
inline std::int32_t read_i32(const std::uint8_t * p)
{
  return static_cast<std::int32_t>(read_u32(p));
}
}  // namespace detail

// 解析一个已经对齐、长度为 36 的候选帧；CRC 或帧头不对时返回空
inline std::optional<TelemetryFrame> parse_telemetry(const std::uint8_t * f)
{
  using namespace detail;
  if (f[0] != kHeader0 || f[1] != kHeader1 ||
    f[2] != kTelemetryType || f[3] != kTelemetryLen)
  {
    return std::nullopt;
  }
  // CRC 覆盖偏移 2~33，共 32 字节
  if (crc16_ccitt_false(f + 2, 32) != read_u16(f + 34)) {
    return std::nullopt;
  }
  TelemetryFrame t;
  t.seq = f[4];
  t.flags = f[5];
  t.t_ms = read_u32(f + 6);
  t.enc_left = read_i32(f + 10);
  t.enc_right = read_i32(f + 14);
  for (int i = 0; i < 3; ++i) {
    t.gyro[i] = read_i16(f + 18 + 2 * i);
    t.acc[i] = read_i16(f + 24 + 2 * i);
  }
  t.enc_age_ms = read_u16(f + 30);
  t.imu_age_ms = read_u16(f + 32);
  return t;
}

// 增量解码器：保留接收缓存，坏 CRC 只丢弃候选开头一个字节，
// 载荷里出现 AA55 或夹杂 "hello" 文本都不影响
class TelemetryDecoder
{
public:
  struct Stats
  {
    std::uint64_t frames = 0;
    std::uint64_t crc_errors = 0;
    std::uint64_t dropped_bytes = 0;
  };

  template<typename Callback>
  void feed(const std::uint8_t * data, std::size_t size, Callback && on_frame)
  {
    buffer_.insert(buffer_.end(), data, data + size);

    std::size_t pos = 0;
    while (true) {
      // 查找 AA 55 81 1D
      std::size_t start = pos;
      while (start + 4 <= buffer_.size() &&
        !(buffer_[start] == kHeader0 && buffer_[start + 1] == kHeader1 &&
        buffer_[start + 2] == kTelemetryType && buffer_[start + 3] == kTelemetryLen))
      {
        ++start;
      }
      if (start + 4 > buffer_.size()) {
        // 末尾不足 4 字节时保留可能的半个帧头
        const std::size_t keep_from = buffer_.size() >= 3 ? buffer_.size() - 3 : 0;
        const std::size_t drop_to = std::max(pos, std::min(start, keep_from));
        stats_.dropped_bytes += drop_to - pos;
        pos = drop_to;
        break;
      }
      stats_.dropped_bytes += start - pos;
      pos = start;

      if (buffer_.size() - pos < kTelemetryFrameSize) {
        break;  // 帧未收齐，等待更多数据
      }
      if (auto frame = parse_telemetry(buffer_.data() + pos)) {
        ++stats_.frames;
        pos += kTelemetryFrameSize;
        on_frame(*frame);
      } else {
        ++stats_.crc_errors;
        ++stats_.dropped_bytes;
        pos += 1;  // 只丢弃候选开头一个字节，再继续搜索
      }
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));

    // 防止长期没有有效帧时缓存无限增长
    if (buffer_.size() > 4096) {
      stats_.dropped_bytes += buffer_.size();
      buffer_.clear();
    }
  }

  const Stats & stats() const {return stats_;}
  void reset() {buffer_.clear();}

private:
  std::vector<std::uint8_t> buffer_;
  Stats stats_;
};

namespace detail
{
// 下行帧通用构造：AA 55 | type | 04 | seq | a(i16) | b(i16) | CRC16
inline std::array<std::uint8_t, kSpeedFrameSize> make_drive_frame(
  std::uint8_t type, std::uint8_t seq, std::int16_t a, std::int16_t b,
  std::int16_t limit_a, std::int16_t limit_b)
{
  auto clamp = [](std::int16_t v, std::int16_t lim) {
      return static_cast<std::uint16_t>(v > lim ? lim : (v < -lim ? -lim : v));
    };
  const std::uint16_t ua = clamp(a, limit_a);
  const std::uint16_t ub = clamp(b, limit_b);
  std::array<std::uint8_t, kSpeedFrameSize> f{
    kHeader0, kHeader1, type, kSpeedLen, seq,
    static_cast<std::uint8_t>(ua & 0xFF), static_cast<std::uint8_t>(ua >> 8),
    static_cast<std::uint8_t>(ub & 0xFF), static_cast<std::uint8_t>(ub >> 8),
    0, 0};
  // CRC 覆盖类型、长度、序号及载荷
  const std::uint16_t crc = crc16_ccitt_false(f.data() + 2, 7);
  f[9] = static_cast<std::uint8_t>(crc & 0xFF);
  f[10] = static_cast<std::uint8_t>(crc >> 8);
  return f;
}
}  // namespace detail

// 0x01 左右轮速度帧：left/right 单位 0.1RPM，限制在 ±1000
inline std::array<std::uint8_t, kSpeedFrameSize> make_speed_frame(
  std::uint8_t seq, std::int16_t left, std::int16_t right)
{
  return detail::make_drive_frame(kSpeedType, seq, left, right, kSpeedLimit, kSpeedLimit);
}

// 0x02 线速度＋角速度帧：
//   linear  单位 0.1RPM（车体线速度折算成的轮转速），限制在 ±1500
//   angular 单位 0.01°/s，逆时针（左转）为正，与上行 gz 同单位同方向，限制在 ±9000
inline std::array<std::uint8_t, kSpeedFrameSize> make_twist_frame(
  std::uint8_t seq, std::int16_t linear, std::int16_t angular)
{
  return detail::make_drive_frame(
    kTwistType, seq, linear, angular, kTwistLinearLimit, kTwistAngularLimit);
}

// 把 M0 的 u32 毫秒计数解回绕为 64 位；反向跳变视为 M0 重启
class M0Clock
{
public:
  enum class Result { kFirst, kForward, kRestart };

  Result update(std::uint32_t t_ms)
  {
    if (!initialized_) {
      initialized_ = true;
      last_raw_ = t_ms;
      unwrapped_ = t_ms;
      return Result::kFirst;
    }
    const std::uint32_t delta = t_ms - last_raw_;  // 等价于 (new-old) & 0xffffffff
    if (delta >= 0x80000000u) {
      last_raw_ = t_ms;
      unwrapped_ = t_ms;
      return Result::kRestart;
    }
    last_raw_ = t_ms;
    unwrapped_ += delta;
    return Result::kForward;
  }

  std::int64_t now_ms() const {return unwrapped_;}
  void reset() {initialized_ = false;}

private:
  bool initialized_ = false;
  std::uint32_t last_raw_ = 0;
  std::int64_t unwrapped_ = 0;
};

}  // namespace serial_bridge_mcu
