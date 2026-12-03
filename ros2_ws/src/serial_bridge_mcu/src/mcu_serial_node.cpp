// MSPM0 底盘串口节点（协议 V1）
// 上行：解析编码器＋六轴遥测，发布 /odom、odom->base_link TF、IMU
// 下行：订阅 /cmd_vel，换算左右轮 0.1RPM，每 20ms 发送速度帧
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#include "serial_bridge_mcu/chassis_protocol.hpp"

using namespace std::chrono_literals;
namespace proto = serial_bridge_mcu;

class McuSerialNode : public rclcpp::Node
{
public:
  McuSerialNode()
  : Node("mcu_serial_node")
  {
    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyS1");
    baud_rate_ = declare_parameter<std::int64_t>("baud_rate", 115200);

    // 底盘参数：轮距没有默认可用值，必须实测后填写
    wheel_diameter_ = declare_parameter<double>("wheel_diameter", 0.065);
    counts_per_rev_ = declare_parameter<double>("encoder_counts_per_rev", 1456.0);
    wheel_separation_ = declare_parameter<double>("wheel_separation", 0.0);
    max_wheel_rpm_ = declare_parameter<double>("max_wheel_rpm", 100.0);
    max_wheel_speed_check_ = declare_parameter<double>("max_plausible_wheel_speed", 3.0);

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);

    // 下行控轮开关：关闭时不订阅 /cmd_vel，节点不会向串口写任何数据
    enable_drive_ = declare_parameter<bool>("enable_drive", false);
    // 下行帧格式：twist = 0x02 线速度(0.1RPM)+角速度(0.01°/s)，M0 做角速度闭环和左右轮分配
    //             wheel = 0x01 左右轮速度(0.1RPM)，上位机做差速分配
    {
      const auto mode = declare_parameter<std::string>("drive_frame", "twist");
      if (mode == "twist") {
        twist_frame_ = true;
      } else if (mode == "wheel") {
        twist_frame_ = false;
      } else {
        throw std::runtime_error("drive_frame 只能是 twist 或 wheel，收到：" + mode);
      }
    }
    max_linear_rpm_ = declare_parameter<double>("max_linear_rpm", 150.0);
    max_angular_dps_ = declare_parameter<double>("max_angular_dps", 90.0);
    cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);
    telemetry_timeout_ = declare_parameter<double>("telemetry_timeout", 0.2);

    // 协方差：0 表示未知。需用静止数据统计后填写
    gyro_variance_ = declare_parameter<double>("gyro_variance", 0.0);
    // 静止判定：两轮编码器持续不变超过此时间（秒）视为静止
    stationary_time_ = declare_parameter<double>("stationary_time", 0.5);
    // 静止时让 EKF 相信"角速度=0"（差速车两轮不动就不可能转向）
    zupt_enable_ = declare_parameter<bool>("zupt_enable", true);
    // 静止时在线估计陀螺残余零偏的时间常数（秒），0 关闭
    gyro_bias_tau_ = declare_parameter<double>("gyro_bias_tau", 5.0);
    accel_variance_ = declare_parameter<double>("accel_variance", 0.0);

    if (wheel_diameter_ <= 0.0 || counts_per_rev_ <= 0.0) {
      throw std::runtime_error("wheel_diameter 和 encoder_counts_per_rev 必须大于 0");
    }
    if (wheel_separation_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "wheel_separation 未设置：不发布 /odom，也不响应 /cmd_vel。"
        "请实测左右轮中心距（米）后用参数传入。IMU 照常发布。");
    }
    if (!enable_drive_) {
      RCLCPP_INFO(get_logger(), "下行控轮已关闭（enable_drive=false），只接收上行遥测");
    }

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 50);
    // 驱动轮关节角度，供 robot_state_publisher 显示 URDF 中的车轮转动
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 20);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
    if (enable_drive_) {
      cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {on_cmd_vel(*msg);});
    }

    // 订阅 imu_filter_madgwick 输出的姿态，只用于终端显示
    filtered_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        const auto & q = msg->orientation;
        filt_roll_ = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
        filt_pitch_ = std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
        filt_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        filt_last_ = steady_now();
        if (!filt_received_) {
          filt_yaw0_ = filt_yaw_;  // 六轴没有绝对航向，以第一帧为 0°
        }
        filt_received_ = true;
      });

    // 订阅 EKF 融合结果，只用于终端显示
    ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odometry/filtered", 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const auto & q = msg->pose.pose.orientation;
        ekf_x_ = msg->pose.pose.position.x;
        ekf_y_ = msg->pose.pose.position.y;
        ekf_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        ekf_v_ = msg->twist.twist.linear.x;
        ekf_w_ = msg->twist.twist.angular.z;
        ekf_last_ = steady_now();
        ekf_received_ = true;
      });

    open_serial();

    io_timer_ = create_wall_timer(5ms, [this]() {process_serial();});
    control_timer_ = create_wall_timer(20ms, [this]() {control_tick();});
    stats_timer_ = create_wall_timer(10s, [this]() {print_stats();});
    // 原始数据打印周期（秒），0 表示不打印
    const double raw_period = declare_parameter<double>("raw_print_period", 1.0);
    if (raw_period > 0.0) {
      raw_timer_ = create_wall_timer(
        std::chrono::duration<double>(raw_period), [this]() {print_raw();});
    }

    RCLCPP_INFO(
      get_logger(), "串口就绪：%s，%lld 8N1",
      serial_port_.c_str(), static_cast<long long>(baud_rate_));
  }

  ~McuSerialNode() override
  {
    io_timer_.reset();
    control_timer_.reset();
    if (serial_fd_ >= 0) {
      // 退出前尽量发一帧双零，M0 仍会在 250ms 超时后自行停车
      if (drive_state_ != DriveState::kIdle) {
        auto f = proto::make_speed_frame(tx_seq_++, 0, 0);
        [[maybe_unused]] auto n = ::write(serial_fd_, f.data(), f.size());
      }
      ::close(serial_fd_);
    }
  }

private:
  enum class DriveState { kIdle, kArming, kActive, kStopping };

  // ---------------- 串口 ----------------
  void open_serial()
  {
    serial_fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd_ < 0) {
      throw std::runtime_error(
        "打开串口 " + serial_port_ + " 失败：" + std::strerror(errno));
    }
    speed_t speed;
    switch (baud_rate_) {
      case 9600: speed = B9600; break;
      case 57600: speed = B57600; break;
      case 115200: speed = B115200; break;
      case 230400: speed = B230400; break;
      default:
        ::close(serial_fd_);
        throw std::runtime_error("不支持的波特率");
    }
    termios options{};
    if (tcgetattr(serial_fd_, &options) != 0) {
      ::close(serial_fd_);
      throw std::runtime_error(std::string("读取串口配置失败：") + std::strerror(errno));
    }
    cfmakeraw(&options);
    options.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
    options.c_cflag |= CS8 | CLOCAL | CREAD;
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    if (cfsetispeed(&options, speed) != 0 || cfsetospeed(&options, speed) != 0 ||
      tcsetattr(serial_fd_, TCSANOW, &options) != 0)
    {
      ::close(serial_fd_);
      throw std::runtime_error(std::string("设置串口配置失败：") + std::strerror(errno));
    }
    tcflush(serial_fd_, TCIOFLUSH);  // 丢弃打开前残留的旧数据
  }

  static bool can_retry(int e) {return e == EAGAIN || e == EWOULDBLOCK || e == EINTR;}

  void process_serial()
  {
    flush_tx();

    std::uint8_t buf[512];
    while (true) {
      const ssize_t n = ::read(serial_fd_, buf, sizeof(buf));
      if (n > 0) {
        decoder_.feed(
          buf, static_cast<std::size_t>(n),
          [this](const proto::TelemetryFrame & f) {on_telemetry(f);});
        if (static_cast<std::size_t>(n) < sizeof(buf)) {break;}
      } else {
        if (n < 0 && !can_retry(errno)) {
          throw std::runtime_error(std::string("串口接收失败：") + std::strerror(errno));
        }
        break;
      }
    }
  }

  void flush_tx()
  {
    while (!tx_pending_.empty()) {
      const ssize_t n = ::write(serial_fd_, tx_pending_.data(), tx_pending_.size());
      if (n > 0) {
        tx_pending_.erase(tx_pending_.begin(), tx_pending_.begin() + n);
      } else {
        if (n < 0 && !can_retry(errno)) {
          throw std::runtime_error(std::string("串口发送失败：") + std::strerror(errno));
        }
        break;
      }
    }
  }

  // twist 模式下 left=线速度(0.1RPM)，right=角速度(0.01°/s)
  void send_speed(std::int16_t left, std::int16_t right)
  {
    // 发送跟不上时丢掉积压，避免 M0 收到过期命令
    if (tx_pending_.size() > 4 * proto::kSpeedFrameSize) {
      tx_pending_.clear();
    }
    const auto f = twist_frame_ ?
      proto::make_twist_frame(tx_seq_++, left, right) :
      proto::make_speed_frame(tx_seq_++, left, right);
    tx_pending_.insert(tx_pending_.end(), f.begin(), f.end());
    flush_tx();
  }

  // ---------------- 时间：M0 毫秒 -> ROS 时间 ----------------
  // offset = ROS收包时间 - M0时间。串口和缓冲延迟只会让它偏大，
  // 所以取历史最小值；再缓慢上调，以跟随两边晶振的漂移。
  void update_time_offset(std::int64_t m0_ms)
  {
    const std::int64_t candidate = now().nanoseconds() - m0_ms * 1000000;
    if (!offset_valid_ || std::llabs(candidate - offset_ns_) > 1000000000LL) {
      offset_ns_ = candidate;  // 首次或跳变超过 1s，重建对应关系
      offset_valid_ = true;
    } else if (candidate < offset_ns_) {
      offset_ns_ = candidate;
    } else {
      offset_ns_ += (candidate - offset_ns_) / 1000;
    }
  }

  rclcpp::Time to_ros_time(std::int64_t m0_ms) const
  {
    return rclcpp::Time(m0_ms * 1000000 + offset_ns_, get_clock()->get_clock_type());
  }

  void reset_session(const char * reason)
  {
    RCLCPP_WARN(get_logger(), "重建会话（%s）：重新对时、重建编码器基线", reason);
    m0_clock_.reset();
    offset_valid_ = false;
    enc_baseline_ = false;
    imu_last_t_valid_ = false;
    seq_valid_ = false;
  }

  // ---------------- 上行遥测 ----------------
  void on_telemetry(const proto::TelemetryFrame & f)
  {
    last_frame_steady_ = steady_now();
    if (!link_up_) {
      link_up_ = true;
      RCLCPP_INFO(get_logger(), "收到底盘遥测，flags=0x%02X", f.flags);
    }

    // 序号统计（只作诊断，不据此判断原因）
    if (seq_valid_) {
      seq_gaps_ += static_cast<std::uint8_t>(f.seq - last_seq_ - 1);
    }
    last_seq_ = f.seq;
    seq_valid_ = true;

    switch (m0_clock_.update(f.t_ms)) {
      case proto::M0Clock::Result::kRestart:
        reset_session("M0 时间反向跳变，可能已重启");
        m0_clock_.update(f.t_ms);
        break;
      default:
        break;
    }
    const std::int64_t t_ms = m0_clock_.now_ms();
    update_time_offset(t_ms);
    last_flags_ = f.flags;
    last_frame_ = f;

    // 编码器积压可能导致 M0 解除控轮，重新用双零启用
    if (f.has(proto::kFlagEncBacklog) && drive_state_ == DriveState::kActive) {
      RCLCPP_WARN(get_logger(), "M0 编码器采样积压(flags bit6)，重新用双零启用控轮");
      arm_count_ = 0;
      drive_state_ = DriveState::kArming;
    }

    handle_encoder(f, t_ms);
    handle_imu(f, t_ms);
  }

  void handle_encoder(const proto::TelemetryFrame & f, std::int64_t t_ms)
  {
    if (!f.has(proto::kFlagEncValid) || f.enc_age_ms == proto::kAgeUnknown) {
      return;  // 无效时数值可能是缓存或零值，不能当成观测
    }
    const std::int64_t enc_t = t_ms - f.enc_age_ms;
    last_enc_left_ = f.enc_left;
    last_enc_right_ = f.enc_right;
    publish_joint_states(f, enc_t);

    if (!enc_baseline_) {
      enc_baseline_ = true;  // 首帧只建立基线
      base_left_ = f.enc_left;
      base_right_ = f.enc_right;
      enc_last_t_ = enc_t;
      last_motion_t_ = enc_t;
      stationary_ = false;
      return;
    }
    if (enc_t <= enc_last_t_) {
      return;  // 同一快照只处理一次
    }

    const double dt = static_cast<double>(enc_t - enc_last_t_) / 1000.0;
    if (f.enc_left != base_left_ || f.enc_right != base_right_) {
      last_motion_t_ = enc_t;
    }
    stationary_ = static_cast<double>(enc_t - last_motion_t_) / 1000.0 >= stationary_time_;
    const double m_per_count = M_PI * wheel_diameter_ / counts_per_rev_;
    const double dl = static_cast<double>(
      static_cast<std::int64_t>(f.enc_left) - base_left_) * m_per_count;
    const double dr = static_cast<double>(
      static_cast<std::int64_t>(f.enc_right) - base_right_) * m_per_count;

    base_left_ = f.enc_left;
    base_right_ = f.enc_right;
    enc_last_t_ = enc_t;

    // 编码器被清零等情况会产生不合理的跳变，丢弃这一段并以新值为基线
    if (std::fabs(dl) / dt > max_wheel_speed_check_ ||
      std::fabs(dr) / dt > max_wheel_speed_check_)
    {
      RCLCPP_WARN(
        get_logger(), "编码器跳变不合理（dL=%.3fm dR=%.3fm, dt=%.3fs），已重建基线", dl, dr, dt);
      return;
    }
    last_vl_ = dl / dt;
    last_vr_ = dr / dt;
    if (wheel_separation_ <= 0.0) {
      return;
    }

    // 差速运动学，中点积分
    const double ds = 0.5 * (dl + dr);
    const double dth = (dr - dl) / wheel_separation_;
    const double mid = yaw_ + 0.5 * dth;
    x_ += ds * std::cos(mid);
    y_ += ds * std::sin(mid);
    yaw_ = std::atan2(std::sin(yaw_ + dth), std::cos(yaw_ + dth));

    last_v_ = ds / dt;
    last_w_ = dth / dt;
    publish_odom(to_ros_time(enc_t), last_v_, last_w_);
  }

  void publish_joint_states(const proto::TelemetryFrame & f, std::int64_t enc_t)
  {
    // 只在有新编码器快照时发布，按 10Hz 节流（显示用，不需要更高）
    if (joint_last_t_valid_ && enc_t - joint_last_t_ < 100) {
      return;
    }
    joint_last_t_ = enc_t;
    joint_last_t_valid_ = true;
    sensor_msgs::msg::JointState js;
    js.header.stamp = to_ros_time(enc_t);
    js.name = {"left_wheel_joint", "right_wheel_joint"};
    const double rad_per_count = 2.0 * M_PI / counts_per_rev_;
    js.position = {f.enc_left * rad_per_count, f.enc_right * rad_per_count};
    joint_pub_->publish(js);
  }

  void publish_odom(const rclcpp::Time & stamp, double v, double w)
  {
    const double qz = std::sin(0.5 * yaw_);
    const double qw = std::cos(0.5 * yaw_);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;
    odom.twist.twist.linear.x = v;
    odom.twist.twist.angular.z = w;
    // 占位协方差，后续按实测标定。平面运动之外的分量设为很大
    const double big = 1e6;
    const double pose_cov[6] = {1e-3, 1e-3, big, big, big, 1e-2};
    double twist_cov[6] = {1e-3, 1e-3, big, big, big, 1e-2};
    if (zupt_enable_ && stationary_) {
      // 两轮都没动：速度为 0 非常确定，EKF 会以此压住陀螺零偏
      twist_cov[0] = twist_cov[1] = twist_cov[5] = 1e-8;
    }
    for (int i = 0; i < 6; ++i) {
      odom.pose.covariance[i * 7] = pose_cov[i];
      odom.twist.covariance[i * 7] = twist_cov[i];
    }
    odom_pub_->publish(odom);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = x_;
      tf.transform.translation.y = y_;
      tf.transform.rotation.z = qz;
      tf.transform.rotation.w = qw;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  void handle_imu(const proto::TelemetryFrame & f, std::int64_t t_ms)
  {
    // 陀螺仪融合条件：bit2、bit4 为 1，bit7 为 0，且时间戳未处理过
    if (!f.has(proto::kFlagImuValid) || f.imu_age_ms == proto::kAgeUnknown) {
      return;
    }
    if (!f.has(proto::kFlagGyroCalibrated)) {
      if (!warned_uncalibrated_) {
        RCLCPP_INFO(get_logger(), "IMU 陀螺仪零偏尚未校准，请保持小车静止约 3 秒");
        warned_uncalibrated_ = true;
      }
      return;
    }
    if (warned_uncalibrated_) {
      RCLCPP_INFO(get_logger(), "IMU 陀螺仪零偏校准完成，开始发布 IMU");
      warned_uncalibrated_ = false;
    }
    if (f.has(proto::kFlagGyroSaturated)) {
      ++gyro_saturated_;
      return;  // 限幅后的角速度不能用于积分
    }
    const std::int64_t imu_t = t_ms - f.imu_age_ms;
    if (imu_last_t_valid_ && imu_t <= imu_last_t_) {
      return;  // 同一份 IMU 缓存只处理一次
    }
    constexpr double gyro_scale = proto::kGyroDpsPerLsb * M_PI / 180.0;
    double gyro[3];
    for (int i = 0; i < 3; ++i) {
      gyro[i] = f.gyro[i] * gyro_scale;
    }
    double dt = 0.0;
    if (imu_last_t_valid_) {
      dt = static_cast<double>(imu_t - imu_last_t_) / 1000.0;
    }
    // 静止时用一阶低通估计 M0 校准后残余的零偏。
    // 只接受小于 0.5°/s 的读数，防止把车被拿起转动等真实运动当成零偏
    if (stationary_ && gyro_bias_tau_ > 0.0 && dt > 0.0 && dt < 0.1) {
      const double limit = 0.5 * M_PI / 180.0;
      if (std::fabs(gyro[0]) < limit && std::fabs(gyro[1]) < limit && std::fabs(gyro[2]) < limit) {
        const double alpha = dt / (gyro_bias_tau_ + dt);
        for (int i = 0; i < 3; ++i) {
          gyro_bias_[i] += alpha * (gyro[i] - gyro_bias_[i]);
        }
      }
    }
    for (int i = 0; i < 3; ++i) {
      gyro[i] -= gyro_bias_[i];
    }
    if (dt > 0.0 && dt < 0.1) {
      imu_yaw_ = std::atan2(std::sin(imu_yaw_ + gyro[2] * dt), std::cos(imu_yaw_ + gyro[2] * dt));
    }
    imu_last_t_ = imu_t;
    imu_last_t_valid_ = true;

    constexpr double acc_scale = proto::kAccGPerLsb * proto::kStandardGravity;

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = to_ros_time(imu_t);
    imu.header.frame_id = imu_frame_;  // 模块原生坐标，需用静态 TF 给出安装方式
    imu.orientation_covariance[0] = -1.0;  // 本帧没有姿态
    imu.angular_velocity.x = gyro[0];  // 已扣除在线估计的残余零偏
    imu.angular_velocity.y = gyro[1];
    imu.angular_velocity.z = gyro[2];
    imu.linear_acceleration.x = f.acc[0] * acc_scale;  // 含重力
    imu.linear_acceleration.y = f.acc[1] * acc_scale;
    imu.linear_acceleration.z = f.acc[2] * acc_scale;
    for (int i = 0; i < 3; ++i) {
      imu.angular_velocity_covariance[i * 4] = gyro_variance_;
      imu.linear_acceleration_covariance[i * 4] = accel_variance_;
    }
    imu_pub_->publish(imu);
    ++imu_published_;
  }

  // ---------------- 下行控制 ----------------
  void on_cmd_vel(const geometry_msgs::msg::Twist & msg)
  {
    if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.angular.z)) {
      return;
    }
    if (twist_frame_) {
      // 线速度折算成轮转速：rpm = v / (π × 轮径) × 60，限制在 ±max_linear_rpm（协议上限 150）
      const double limit = std::min(max_linear_rpm_, proto::kTwistLinearLimit / 10.0);
      double rpm = msg.linear.x / (M_PI * wheel_diameter_) * 60.0;
      rpm = std::clamp(rpm, -limit, limit);
      // 角速度 rad/s -> °/s，逆时针为正，限制在 ±max_angular_dps
      const double amax = std::min(max_angular_dps_, proto::kTwistAngularLimit / 100.0);
      const double dps = std::clamp(msg.angular.z * 180.0 / M_PI, -amax, amax);
      target_left_ = static_cast<std::int16_t>(std::lround(rpm * 10.0));
      target_right_ = static_cast<std::int16_t>(std::lround(dps * 100.0));
      last_cmd_steady_ = steady_now();
      have_cmd_ = true;
      return;
    }
    if (wheel_separation_ <= 0.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "wheel_separation 未设置，忽略 /cmd_vel");
      return;
    }
    if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.angular.z)) {
      return;
    }
    const double vl = msg.linear.x - msg.angular.z * wheel_separation_ * 0.5;
    const double vr = msg.linear.x + msg.angular.z * wheel_separation_ * 0.5;
    double rpm_l = vl / (M_PI * wheel_diameter_) * 60.0;
    double rpm_r = vr / (M_PI * wheel_diameter_) * 60.0;

    // 超出最大转速时两轮等比例缩小，保持转弯半径
    const double limit = std::min(max_wheel_rpm_, 100.0);
    const double peak = std::max(std::fabs(rpm_l), std::fabs(rpm_r));
    if (peak > limit) {
      rpm_l *= limit / peak;
      rpm_r *= limit / peak;
    }
    target_left_ = static_cast<std::int16_t>(std::lround(rpm_l * 10.0));
    target_right_ = static_cast<std::int16_t>(std::lround(rpm_r * 10.0));
    last_cmd_steady_ = steady_now();
    have_cmd_ = true;
  }

  void control_tick()
  {
    const auto t = steady_now();

    // 遥测超时：标记链路失效，停止非零输出
    if (link_up_ && seconds_since(last_frame_steady_, t) > telemetry_timeout_) {
      link_up_ = false;
      RCLCPP_ERROR(get_logger(), "超过 %.2fs 未收到底盘遥测，链路失效", telemetry_timeout_);
      reset_session("遥测超时");
    }
    if (!enable_drive_) {
      return;  // 下行关闭：永远不写串口
    }

    const bool cmd_fresh = have_cmd_ && seconds_since(last_cmd_steady_, t) < cmd_vel_timeout_;
    const bool want_drive = cmd_fresh && link_up_;

    switch (drive_state_) {
      case DriveState::kIdle:
        if (want_drive) {
          RCLCPP_INFO(get_logger(), "收到 /cmd_vel，先发送双零帧启用串口控轮");
          arm_count_ = 0;
          drive_state_ = DriveState::kArming;
        }
        break;
      case DriveState::kArming:
        if (!want_drive) {
          stop_count_ = 0;
          drive_state_ = DriveState::kStopping;
          break;
        }
        send_speed(0, 0);
        if (++arm_count_ >= 5) {  // 保持 100ms 双零
          drive_state_ = DriveState::kActive;
        }
        break;
      case DriveState::kActive:
        if (!want_drive) {
          RCLCPP_INFO(
            get_logger(), link_up_ ? "/cmd_vel 超时，停车" : "遥测中断，停车");
          stop_count_ = 0;
          drive_state_ = DriveState::kStopping;
          break;
        }
        send_speed(target_left_, target_right_);
        break;
      case DriveState::kStopping:
        if (want_drive) {
          arm_count_ = 0;
          drive_state_ = DriveState::kArming;
          break;
        }
        send_speed(0, 0);
        if (++stop_count_ >= 10) {  // 发 200ms 双零后不再发送，M0 250ms 后解除控轮
          have_cmd_ = false;
          drive_state_ = DriveState::kIdle;
        }
        break;
    }
  }

  void print_stats()
  {
    const auto & s = decoder_.stats();
    RCLCPP_INFO(
      get_logger(),
      "[统计] 遥测%s | 帧 %lu, CRC错 %lu, 丢弃字节 %lu, 序号跳变 %lu | IMU发布 %lu, 陀螺饱和 %lu",
      link_up_ ? "正常" : "无数据",
      static_cast<unsigned long>(s.frames), static_cast<unsigned long>(s.crc_errors),
      static_cast<unsigned long>(s.dropped_bytes), static_cast<unsigned long>(seq_gaps_),
      static_cast<unsigned long>(imu_published_), static_cast<unsigned long>(gyro_saturated_));
  }

  // 定期在终端打印：原始数据、换算后的物理量、轮式里程计、姿态角
  void print_raw()
  {
    if (!link_up_) {
      return;
    }
    const auto & f = last_frame_;
    const double rpm_per_mps = 60.0 / (M_PI * wheel_diameter_);
    const double gx = f.gyro[0] * proto::kGyroDpsPerLsb;
    const double gy = f.gyro[1] * proto::kGyroDpsPerLsb;
    const double gz = f.gyro[2] * proto::kGyroDpsPerLsb;
    const double ax = f.acc[0] * proto::kAccGPerLsb;
    const double ay = f.acc[1] * proto::kAccGPerLsb;
    const double az = f.acc[2] * proto::kAccGPerLsb;
    // 由重力方向估算横滚/俯仰（静止或匀速时可信，加减速时会受干扰）
    const double roll = std::atan2(ay, az) * 180.0 / M_PI;
    const double pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az)) * 180.0 / M_PI;
    const double deg = 180.0 / M_PI;

    RCLCPP_INFO(
      get_logger(),
      "\n---------------- seq=%u flags=0x%02X ----------------"
      "\n[原始]   编码器 L=%d R=%d | 陀螺 gx=%d gy=%d gz=%d | 加速度 ax=%d ay=%d az=%d"
      "\n[IMU]    角速度 %.2f %.2f %.2f °/s | 加速度 %.3f %.3f %.3f g (模长 %.3f g)"
      "\n[零偏]   %s | 在线估计 gz 零偏 %.4f °/s（已从 /imu/data_raw 扣除）"
      "\n[轮速]   左 %.3f m/s (%.1f rpm) | 右 %.3f m/s (%.1f rpm)"
      "\n[里程计] x=%.3f m  y=%.3f m | 线速度 %.3f m/s  角速度 %.1f °/s"
      "\n[姿态角] 轮式航向 %.1f° | 陀螺积分航向 %.1f° | 横滚 %.1f°  俯仰 %.1f°（由重力估算）"
      "\n[Madgwick] %s"
      "\n[EKF融合] %s"
      "\n[下发]   %s",
      f.seq, f.flags,
      f.enc_left, f.enc_right, f.gyro[0], f.gyro[1], f.gyro[2], f.acc[0], f.acc[1], f.acc[2],
      gx, gy, gz, ax, ay, az, std::sqrt(ax * ax + ay * ay + az * az),
      stationary_ ? "静止" : "运动", gyro_bias_[2] * 180.0 / M_PI,
      last_vl_, last_vl_ * rpm_per_mps, last_vr_, last_vr_ * rpm_per_mps,
      x_, y_, last_v_, last_w_ * deg,
      yaw_ * deg, imu_yaw_ * deg, roll, pitch, madgwick_text().c_str(), ekf_text().c_str(),
      drive_text().c_str());
  }

  std::string madgwick_text() const
  {
    if (!filt_received_) {
      return "未收到 /imu/data（imu_filter_madgwick 未运行）";
    }
    if (seconds_since(filt_last_, steady_now()) > 1.0) {
      return "/imu/data 已超过 1 秒没有更新";
    }
    const double rel_yaw = std::atan2(
      std::sin(filt_yaw_ - filt_yaw0_), std::cos(filt_yaw_ - filt_yaw0_));
    char buf[160];
    std::snprintf(
      buf, sizeof(buf), "横滚 %.1f°  俯仰 %.1f°  航向 %.1f°（相对启动，原始 %.1f°）",
      filt_roll_ * 180.0 / M_PI, filt_pitch_ * 180.0 / M_PI,
      rel_yaw * 180.0 / M_PI, filt_yaw_ * 180.0 / M_PI);
    return buf;
  }

  std::string drive_text() const
  {
    if (!enable_drive_) {
      return "下行已关闭（enable_drive=false）";
    }
    const char * state = "空闲";
    switch (drive_state_) {
      case DriveState::kIdle: state = "空闲"; break;
      case DriveState::kArming: state = "启用中(发双零)"; break;
      case DriveState::kActive: state = "控轮中"; break;
      case DriveState::kStopping: state = "停车中(发双零)"; break;
    }
    const bool sending = drive_state_ == DriveState::kActive;
    char buf[160];
    if (twist_frame_) {
      std::snprintf(
        buf, sizeof(buf), "%s | 0x02 线速度 %+.1f rpm  角速度 %+.2f °/s | 下行 seq=%u",
        state, sending ? target_left_ / 10.0 : 0.0, sending ? target_right_ / 100.0 : 0.0,
        static_cast<unsigned>(tx_seq_));
    } else {
      std::snprintf(
        buf, sizeof(buf), "%s | 0x01 目标 左 %+.1f rpm  右 %+.1f rpm | 下行 seq=%u",
        state, sending ? target_left_ / 10.0 : 0.0, sending ? target_right_ / 10.0 : 0.0,
        static_cast<unsigned>(tx_seq_));
    }
    return buf;
  }

  std::string ekf_text() const
  {
    if (!ekf_received_) {
      return "未收到 /odometry/filtered（EKF 未运行）";
    }
    if (seconds_since(ekf_last_, steady_now()) > 1.0) {
      return "/odometry/filtered 已超过 1 秒没有更新";
    }
    char buf[160];
    std::snprintf(
      buf, sizeof(buf), "x=%.3f m  y=%.3f m  航向 %.1f° | 线速度 %.3f m/s  角速度 %.1f °/s",
      ekf_x_, ekf_y_, ekf_yaw_ * 180.0 / M_PI, ekf_v_, ekf_w_ * 180.0 / M_PI);
    return buf;
  }

  static std::chrono::steady_clock::time_point steady_now()
  {
    return std::chrono::steady_clock::now();
  }
  static double seconds_since(
    std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b)
  {
    return std::chrono::duration<double>(b - a).count();
  }

  // 参数
  std::string serial_port_;
  std::int64_t baud_rate_ = 115200;
  double wheel_diameter_ = 0.065;
  double counts_per_rev_ = 1456.0;
  double wheel_separation_ = 0.0;
  double max_wheel_rpm_ = 100.0;
  double max_wheel_speed_check_ = 3.0;
  std::string odom_frame_, base_frame_, imu_frame_;
  bool publish_tf_ = true;
  bool enable_drive_ = false;
  bool twist_frame_ = true;
  double max_linear_rpm_ = 150.0;
  double max_angular_dps_ = 90.0;
  double cmd_vel_timeout_ = 0.5;
  double telemetry_timeout_ = 0.2;
  double gyro_variance_ = 0.0;
  double accel_variance_ = 0.0;

  // 串口与解码
  int serial_fd_ = -1;
  std::vector<std::uint8_t> tx_pending_;
  proto::TelemetryDecoder decoder_;

  // 链路与时间
  bool link_up_ = false;
  std::chrono::steady_clock::time_point last_frame_steady_{};
  proto::M0Clock m0_clock_;
  bool offset_valid_ = false;
  std::int64_t offset_ns_ = 0;
  bool seq_valid_ = false;
  std::uint8_t last_seq_ = 0;
  std::uint64_t seq_gaps_ = 0;
  std::uint8_t last_flags_ = 0;
  proto::TelemetryFrame last_frame_{};

  // 编码器与里程计
  bool enc_baseline_ = false;
  std::int64_t base_left_ = 0, base_right_ = 0;
  std::int64_t enc_last_t_ = 0;
  std::int32_t last_enc_left_ = 0, last_enc_right_ = 0;
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  double last_vl_ = 0.0, last_vr_ = 0.0, last_v_ = 0.0, last_w_ = 0.0;
  double imu_yaw_ = 0.0;
  // 静止判定与零偏估计
  double stationary_time_ = 0.5;
  bool zupt_enable_ = true;
  double gyro_bias_tau_ = 5.0;
  bool stationary_ = false;
  std::int64_t last_motion_t_ = 0;
  double gyro_bias_[3] = {0.0, 0.0, 0.0};
  // imu_filter_madgwick 输出
  bool filt_received_ = false;
  std::chrono::steady_clock::time_point filt_last_{};
  double filt_roll_ = 0.0, filt_pitch_ = 0.0, filt_yaw_ = 0.0;
  double filt_yaw0_ = 0.0;
  // EKF 融合输出
  bool ekf_received_ = false;
  std::chrono::steady_clock::time_point ekf_last_{};
  double ekf_x_ = 0.0, ekf_y_ = 0.0, ekf_yaw_ = 0.0, ekf_v_ = 0.0, ekf_w_ = 0.0;  // 启动时的 Madgwick 航向，用作 0° 参考  // 陀螺 z 轴积分，仅用于终端对比显示

  // IMU
  bool imu_last_t_valid_ = false;
  std::int64_t imu_last_t_ = 0;
  bool warned_uncalibrated_ = false;
  std::uint64_t imu_published_ = 0;
  std::uint64_t gyro_saturated_ = 0;

  // 下行控制
  DriveState drive_state_ = DriveState::kIdle;
  int arm_count_ = 0;
  int stop_count_ = 0;
  bool have_cmd_ = false;
  std::chrono::steady_clock::time_point last_cmd_steady_{};
  std::int16_t target_left_ = 0, target_right_ = 0;
  std::uint8_t tx_seq_ = 0;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  bool joint_last_t_valid_ = false;
  std::int64_t joint_last_t_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr filtered_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
  rclcpp::TimerBase::SharedPtr io_timer_, control_timer_, stats_timer_, raw_timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<McuSerialNode>());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("mcu_serial_node"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
