// fximu2_node - ROS 2 driver for the FXIMU2 board over USB CDC.
//
// The board streams 64-byte '$' packets on its own (orientation, accel, gyro, mag, board time).
// This node maps the board time to host time (PassiveTimeMapper, from fximu_driver), publishes
// sensor_msgs/Imu and sensor_msgs/MagneticField (when enable_mag and publish_mag are both true;
// both can be switched live, as can use_mag), pushes the yaml parameters to the board on every
// connect (each write is answered by an 'R' packet), forwards `ros2 param set` to the board, and
// offers ~/calibrate (robot on level ground: gyro offsets and level). Calibration values are owned by the board (EEPROM): never pushed from the yaml;
// read back on connect into ROS parameters; setting one writes it to the board.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "fximu2_driver/protocol.hpp"
#include "fximu2_driver/serial.hpp"
#include "fximu2_driver/time_mapper.hpp"

using namespace std::chrono_literals;
namespace lc = rclcpp_lifecycle;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace fximu2_driver
{

class Fximu2Node : public lc::LifecycleNode
{
public:
  explicit Fximu2Node(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : lc::LifecycleNode("fximu2_node", options)
  {
    device_ = declare_parameter<std::string>("device_name", "/dev/fximu");
    imu_frame_ = declare_parameter<std::string>("imu_frame_id", "imu_link");
    mag_frame_ = declare_parameter<std::string>("mag_frame_id", "imu_link");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    mag_topic_ = declare_parameter<std::string>("mag_topic", "/imu/mag");
    publish_mag_ = declare_parameter<bool>("publish_mag", false);

    orientation_var_ = declare_parameter<double>("orientation_variance", 1.0e-4);
    orientation_var_yaw_ = declare_parameter<double>("orientation_variance_yaw", 1.0e-2);
    gyro_var_ = declare_parameter<double>("gyro_variance", 1.0e-5);
    accel_var_ = declare_parameter<double>("accel_variance", 5.0e-4);
    mag_var_ = declare_parameter<double>("mag_variance", 2.5e-13);

    const double drift_ppm = declare_parameter<double>("time_drift_bound_ppm", 200.0);
    const double reset_ms = declare_parameter<double>("time_reset_threshold_ms", 50.0);
    const int reset_count = declare_parameter<int>("time_reset_count", 64);
    latency_ns_ = declare_parameter<int64_t>("time_latency_ns", 0);
    time_mapper_ = std::make_unique<drivers::fximu2_driver::PassiveTimeMapper>(
      drift_ppm, static_cast<int64_t>(reset_ms * 1e6), static_cast<uint32_t>(reset_count));

    declare_device_parameters();
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & p) { return on_set(p); });
    post_set_cb_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & p) { after_set(p); });
  }

  ~Fximu2Node() override { serial_.close(); }

  CallbackReturn on_configure(const lc::State &) override
  {
    // reliable, as fximu_driver: matches both reliable and best-effort subscribers (RViz, ros2 topic hz)
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable();
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, qos);
    update_mag_publisher();
    check_mag_settings();
    calibrate_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/calibrate",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) { calibrate(*res); });

    configured_ = true;
    connect();                                      // if the board is not there, the watchdog keeps trying
    watchdog_ = create_wall_timer(1s, [this]() { watchdog(); });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const lc::State &) override
  {
    imu_pub_->on_activate();
    std::lock_guard<std::mutex> l(mag_pub_mutex_);
    if (mag_pub_) {
      mag_pub_->on_activate();
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const lc::State &) override
  {
    imu_pub_->on_deactivate();
    std::lock_guard<std::mutex> l(mag_pub_mutex_);
    if (mag_pub_) {
      mag_pub_->on_deactivate();
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const lc::State &) override
  {
    configured_ = false;
    watchdog_.reset();
    serial_.close();
    imu_pub_.reset();
    {
      std::lock_guard<std::mutex> l(mag_pub_mutex_);
      mag_pub_.reset();
    }
    calibrate_srv_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const lc::State & s) override { return on_cleanup(s); }

private:
  // ---------------------------------------------------------------- parameters

  void declare_device_parameters()
  {
    // defaults = firmware defaults (fximu2_firmware/src/params.h); the yaml overrides them
    struct D { const char * name; double v; };
    static const D defaults[] = {
      {"gyro_fsr", 0}, {"accel_fsr", 2}, {"output_div", 8}, {"gyro_bw", 0}, {"steady_samples", 3},
      {"world_frame", 1}, {"sensor_rate_hz", 400}, {"accel_rate_hz", 400},
      {"gyro_axis_x", 1}, {"gyro_axis_y", 2}, {"gyro_axis_z", 3},
      {"accel_axis_x", 1}, {"accel_axis_y", 2}, {"accel_axis_z", 3},
      {"mag_axis_x", 1}, {"mag_axis_y", 2}, {"mag_axis_z", 3},
      {"gain_acc", 0.02}, {"gain_mag", 0.001}, {"gain_alpha", 0.95}, {"bias_alpha", 0.01},
      {"bias_max", 0.0349}, {"steady_gyro", 0.0349}, {"steady_delta_gyro", 0.0698},
      {"steady_delta_accel", 0.30}, {"calibration_time", 5.0}, {"calibration_max_unsteady", 0.05},
      {"adaptive_gain", 1}, {"bias_adaptive", 1}, {"use_mag", 0}, {"accel_low_noise", 0}, {"mag_raw", 0}, {"accel_raw", 0}, {"auto_level", 0},
      {"enable_mag", 1},
    };
    auto def = [&](const char * n) {
      for (const auto & d : defaults) {
        if (std::strcmp(d.name, n) == 0) { return d.v; }
      }
      return 0.0;
    };
    for (const auto & p : PARAMS) {
      if (p.calibration) {
        // owned by the board: these mirror its EEPROM (read on connect), never pushed from the
        // yaml; setting one writes it to the board. Units: rad/s, m/s^2, uT, soft iron unitless.
        rcl_interfaces::msg::ParameterDescriptor desc;
        desc.description = "board calibration (EEPROM): read from the board, a set writes it there";
        const std::string n = p.name;
        const bool one = n == "mag_soft_xx" || n == "mag_soft_yy" || n == "mag_soft_zz" ||
          n.rfind("accel_scale_", 0) == 0 || n.rfind("gyro_scale_", 0) == 0;
        desc.description += n.rfind("mount_", 0) == 0 ? " (degrees)" : "";
        declare_parameter<double>(p.name, one ? 1.0 : 0.0, desc);
        continue;
      }
      switch (p.type) {
        case PType::FLOAT: declare_parameter<double>(p.name, def(p.name)); break;
        case PType::BOOL: declare_parameter<bool>(p.name, def(p.name) != 0.0); break;
        default: declare_parameter<int64_t>(p.name, static_cast<int64_t>(def(p.name))); break;
      }
    }
  }

  static const ParamDef * find_param(const std::string & name)
  {
    for (const auto & p : PARAMS) {
      if (name == p.name) { return &p; }
    }
    return nullptr;
  }

  static void encode(const ParamDef & d, const rclcpp::Parameter & v, uint8_t out[4])
  {
    std::memset(out, 0, 4);
    if (d.type == PType::FLOAT) {
      const float f = static_cast<float>(v.as_double());
      std::memcpy(out, &f, 4);
    } else if (d.type == PType::BOOL) {
      out[0] = v.as_bool() ? 1 : 0;
    } else {
      const int64_t i = v.as_int();
      const uint32_t u = static_cast<uint32_t>(i);   // int16 travels as two's complement
      out[0] = u & 0xFF;
      out[1] = (u >> 8) & 0xFF;
    }
  }

  static double decode(const ParamDef & d, const uint8_t * b)
  {
    switch (d.type) {
      case PType::FLOAT: return f32(b);
      case PType::BOOL: return b[0] & 1;
      case PType::INT16: { int16_t i; std::memcpy(&i, b, 2); return i; }
      case PType::UINT16: return u16(b);
      default: return b[0];
    }
  }

  // one request, answered by an 'R' packet; false on no answer after 3 tries
  bool request(uint8_t kind, const ParamDef & d, const uint8_t value[4], uint8_t & result, uint8_t reply[4])
  {
    const uint32_t key = (kind << 16) | (static_cast<uint32_t>(d.type) << 8) | d.index;
    for (int attempt = 0; attempt < 3; attempt++) {
      {
        std::lock_guard<std::mutex> l(reply_mutex_);
        replies_.erase(key);
      }
      const auto pkt = host_packet(kind, static_cast<uint8_t>(d.type), d.index, value);
      if (!serial_.write(pkt.data(), pkt.size())) {
        return false;
      }
      std::unique_lock<std::mutex> l(reply_mutex_);
      if (reply_cv_.wait_for(l, 300ms, [&] { return replies_.count(key) > 0; })) {
        result = replies_[key].result;
        std::memcpy(reply, replies_[key].value, 4);
        return true;
      }
    }
    return false;
  }

  bool write_param(const ParamDef & d, const rclcpp::Parameter & v, std::string & why, bool & restart)
  {
    uint8_t value[4], reply[4], result = 0;
    encode(d, v, value);
    if (!request(TYPE_PARAM_WRITE, d, value, result, reply)) {
      why = "no answer from the board";
      return false;
    }
    if (result == RESULT_REJECTED || result == RESULT_UNKNOWN) {
      why = result_name(result);
      return false;
    }
    if (result == RESULT_EEPROM_ERROR) {
      RCLCPP_WARN(get_logger(), "%s: %s", d.name, result_name(result));
    }
    restart = restart || (d.sensor && (result == RESULT_STORED || result == RESULT_EEPROM_ERROR));
    return true;
  }

  // all yaml parameters to the board, on every connect
  void push_parameters()
  {
    pushing_ = true;
    bool restart = false;
    int fails = 0;
    for (const auto & d : PARAMS) {
      if (d.calibration) { continue; }
      std::string why;
      if (!write_param(d, get_parameter(d.name), why, restart)) {
        RCLCPP_ERROR(get_logger(), "parameter %s not set on the board: %s", d.name, why.c_str());
        fails++;
      }
    }
    pushing_ = false;
    if (restart || restart_deferred_.exchange(false)) {
      send_sysctl(SYSCTL_SOFTRESET);
      RCLCPP_INFO(get_logger(), "sensor parameters changed: sensors restarted");
    }
    RCLCPP_INFO(get_logger(), "parameters sent to the board%s",
      fails ? " (with errors)" : "");
  }

  // read the board's calibration, log it, and mirror it in the ROS parameters
  void sync_calibration()
  {
    std::string s;
    std::vector<rclcpp::Parameter> values;
    for (const auto & d : PARAMS) {
      if (!d.calibration) { continue; }
      uint8_t result = 0, reply[4];
      if (!request(TYPE_PARAM_READ, d, nullptr, result, reply) || result != RESULT_STORED) {
        RCLCPP_WARN(get_logger(), "could not read %s from the board", d.name);
        return;
      }
      const double v = decode(d, reply);
      values.emplace_back(d.name, v);
      char buf[64];
      std::snprintf(buf, sizeof(buf), "%s%s %.6g", s.empty() ? "" : ", ", d.name, v);
      s += buf;
    }
    syncing_ = true;                                 // on_set: take them, do not write them back
    set_parameters(values);
    syncing_ = false;
    RCLCPP_INFO(get_logger(), "board calibration: %s", s.c_str());
  }

  rcl_interfaces::msg::SetParametersResult on_set(const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = true;
    bool restart = false;
    for (const auto & p : params) {
      const ParamDef * d = find_param(p.get_name());
      if (!d) {
        continue;                                   // driver-side parameter
      }
      if (d->calibration && syncing_) {
        continue;                                   // the board's own value, read back
      }
      if (!serial_.is_open()) {
        if (d->calibration) {                       // never pushed later: refuse rather than lose it
          r.successful = false;
          r.reason = std::string(d->name) + ": board not connected";
          return r;
        }
        continue;                                   // sent on the next connect
      }
      std::string why;
      if (!write_param(*d, p, why, restart)) {
        r.successful = false;
        r.reason = std::string(d->name) + ": " + why;
        return r;
      }
    }
    // a stored sensor parameter: the board raises SYS_STATUS 0x20 and on_status() restarts the
    // sensors once; sending a restart here as well would restart them twice
    (void)restart;
    return r;
  }

  // after a set took effect: the mag publisher follows enable_mag and publish_mag
  void after_set(const std::vector<rclcpp::Parameter> & params)
  {
    bool mag = false;
    for (const auto & p : params) {
      const auto & n = p.get_name();
      mag = mag || n == "enable_mag" || n == "publish_mag" || n == "use_mag";
    }
    if (!mag) { return; }
    publish_mag_ = get_parameter("publish_mag").as_bool();
    if (configured_) {
      update_mag_publisher();
    }
    check_mag_settings();
  }

  // the mag topic exists while enable_mag (the board samples the mag) and publish_mag are both
  // true; made or dropped live, activated if the node is active
  void update_mag_publisher()
  {
    const bool want = publish_mag_ && get_parameter("enable_mag").as_bool();
    std::lock_guard<std::mutex> l(mag_pub_mutex_);
    if (want && !mag_pub_) {
      mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>(
        mag_topic_, rclcpp::QoS(rclcpp::KeepLast(100)).reliable());
      if (get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        mag_pub_->on_activate();
      }
      RCLCPP_INFO(get_logger(), "publishing %s", mag_topic_.c_str());
    } else if (!want && mag_pub_) {
      mag_pub_.reset();
      RCLCPP_INFO(get_logger(), "%s no longer published", mag_topic_.c_str());
    }
  }

  // use_mag needs the mag sampled: not enforced (the board falls back to no mag), only told
  void check_mag_settings()
  {
    if (get_parameter("use_mag").as_bool() && !get_parameter("enable_mag").as_bool()) {
      RCLCPP_WARN(get_logger(), "use_mag is true but enable_mag is false: the board has no mag "
        "samples, so the filter runs without the mag (yaw drifts)");
    }
  }

  // ---------------------------------------------------------------- connection

  void connect()
  {
    // reset before the reader thread starts: it owns these while the port is open
    time_mapper_->reset();
    have_seq_ = false;
    warmup_ = 10;
    rx_.clear();
    restart_requested_ = false;
    try {
      serial_.open(device_, [this](const uint8_t * b, size_t n) { on_bytes(b, n); });
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "waiting for the board: %s", e.what());
      return;
    }
    RCLCPP_INFO(get_logger(), "connected to %s", device_.c_str());
    push_parameters();
    sync_calibration();
  }

  void watchdog()
  {
    if (!configured_) { return; }
    if (!serial_.is_open() || restart_requested_) {
      serial_.close();
      std::this_thread::sleep_for(200ms);
      connect();
      return;
    }
    if (resync_.exchange(false)) {
      sync_calibration();
    }
    // link statistics: at once when an error count went up (checked every 10 s), else every 10 min
    ++ticks_;
    const uint64_t errors = lost_.load() + crc_errors_.load() + skipped_.load() + time_mapper_->jumps();
    const bool worse = errors != errors_logged_;
    if ((worse && ticks_ % 10 == 0) || ticks_ % 600 == 0) {
      errors_logged_ = errors;
      char line[200];
      std::snprintf(line, sizeof(line), "packets %lu lost %lu crc %lu skipped %lu | time offset %.6f s, last delay %.3f ms, jumps %u",
        packets_.load(), lost_.load(), crc_errors_.load(), skipped_.load(),
        time_mapper_->offset_ns() * 1e-9, time_mapper_->last_delay_ns() * 1e-6, time_mapper_->jumps());
      if (worse) {
        RCLCPP_WARN(get_logger(), "%s", line);
      } else {
        RCLCPP_INFO(get_logger(), "%s", line);
      }
    }
  }

  void send_sysctl(uint8_t code)
  {
    const auto pkt = host_packet(TYPE_SYSCTL, code, 0, nullptr);
    serial_.write(pkt.data(), pkt.size());
  }

  // ---------------------------------------------------------------- receive (reader thread)

  void on_bytes(const uint8_t * b, size_t n)
  {
    const int64_t host_ns = get_clock()->now().nanoseconds();      // first: when these bytes arrived
    rx_.insert(rx_.end(), b, b + n);
    size_t pos = 0;
    while (rx_.size() - pos >= PACKET) {
      const uint8_t * p = rx_.data() + pos;
      if (p[0] == DATA_PREFIX && p[PACKET - 1] == POSTFIX) {
        if (crc8(p, PACKET - 3) == p[PACKET - 2]) {
          on_data(p, host_ns);
          pos += PACKET;
          continue;
        }
        crc_errors_++;
      } else if (p[0] == REPLY_PREFIX && p[PACKET - 1] == POSTFIX && crc8(p, 10) == p[PACKET - 2]) {
        on_reply(p);
        pos += PACKET;
        continue;
      } else {
        skipped_++;
      }
      pos++;
    }
    rx_.erase(rx_.begin(), rx_.begin() + static_cast<long>(pos));
  }

  void on_reply(const uint8_t * p)
  {
    const uint32_t key = (static_cast<uint32_t>(p[1]) << 16) | (static_cast<uint32_t>(p[2]) << 8) | p[3];
    {
      std::lock_guard<std::mutex> l(reply_mutex_);
      Reply & r = replies_[key];
      r.result = p[4];
      std::memcpy(r.value, &p[5], 4);
    }
    reply_cv_.notify_all();
  }

  void on_data(const uint8_t * p, int64_t host_ns)
  {
    // the first packets after opening can be old ones the tty still held: skip them
    if (warmup_ > 0) {
      warmup_--;
      return;
    }
    packets_++;
    const uint8_t seq = p[60];
    if (have_seq_) {
      const uint8_t gap = static_cast<uint8_t>(seq - prev_seq_ - 1);
      if (gap) {
        lost_ += gap;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "packet sequence gap: %u lost", gap);
      }
    }
    prev_seq_ = seq;
    have_seq_ = true;

    if (p[61]) {
      on_status(p[61], p[59]);
    }

    const int64_t device_ns = static_cast<int64_t>(u32(&p[53])) * 1000000000LL +
      ((static_cast<int64_t>(u16(&p[57])) * 1000000000LL) >> 15);
    const rclcpp::Time stamp(time_mapper_->update(device_ns, host_ns) - latency_ns_, RCL_ROS_TIME);

    if (imu_pub_ && imu_pub_->is_activated()) {
      sensor_msgs::msg::Imu m;
      m.header.stamp = stamp;
      m.header.frame_id = imu_frame_;
      m.orientation.w = f32(&p[1]);
      m.orientation.x = f32(&p[5]);
      m.orientation.y = f32(&p[9]);
      m.orientation.z = f32(&p[13]);
      m.linear_acceleration.x = f32(&p[17]);
      m.linear_acceleration.y = f32(&p[21]);
      m.linear_acceleration.z = f32(&p[25]);
      m.angular_velocity.x = f32(&p[29]);
      m.angular_velocity.y = f32(&p[33]);
      m.angular_velocity.z = f32(&p[37]);
      m.orientation_covariance[0] = m.orientation_covariance[4] = orientation_var_;
      m.orientation_covariance[8] = orientation_var_yaw_;
      m.angular_velocity_covariance[0] = m.angular_velocity_covariance[4] =
        m.angular_velocity_covariance[8] = gyro_var_;
      m.linear_acceleration_covariance[0] = m.linear_acceleration_covariance[4] =
        m.linear_acceleration_covariance[8] = accel_var_;
      imu_pub_->publish(m);
    }
    lc::LifecyclePublisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub;
    {
      std::lock_guard<std::mutex> l(mag_pub_mutex_);
      mag_pub = mag_pub_;
    }
    if (mag_pub && mag_pub->is_activated()) {
      sensor_msgs::msg::MagneticField m;
      m.header.stamp = stamp;
      m.header.frame_id = mag_frame_;
      m.magnetic_field.x = f32(&p[41]) * 1e-6;                       // uT -> T
      m.magnetic_field.y = f32(&p[45]) * 1e-6;
      m.magnetic_field.z = f32(&p[49]) * 1e-6;
      m.magnetic_field_covariance[0] = m.magnetic_field_covariance[4] =
        m.magnetic_field_covariance[8] = mag_var_;
      mag_pub->publish(m);
    }
  }

  void on_status(uint8_t status, uint8_t code)
  {
    if (status & STATUS_EEPROM_INIT) {
      RCLCPP_ERROR(get_logger(), "board EEPROM failed: defaults in use, nothing is saved");
    }
    if (status & STATUS_EEPROM_WRITE) {
      RCLCPP_WARN(get_logger(), "board EEPROM write error");
    }
    if (status & STATUS_HARD_RESTART) {
      RCLCPP_WARN(get_logger(), "board asks for a reset");
      send_sysctl(SYSCTL_RESET);
      restart_requested_ = true;
    }
    if (status & STATUS_SOFT_RESTART) {
      if (pushing_) {
        restart_deferred_ = true;                   // one restart after the whole push
      } else {
        send_sysctl(SYSCTL_SOFTRESET);
      }
    }
    if (status & STATUS_CODE) {
      switch (code) {
        case CODE_SENSOR_RESTART: RCLCPP_INFO(get_logger(), "board: sensors started"); break;
        case CODE_PARAM_ERROR: RCLCPP_WARN(get_logger(), "board: sensor parameter error (accel_low_noise needs accel_fsr 0 or 1)"); break;
        case CODE_ID_FAILED: RCLCPP_ERROR(get_logger(), "board: sensor WHO_AM_I failed, retrying"); break;
        case CODE_I2C_ERROR: RCLCPP_WARN(get_logger(), "board: I2C error, bus recovered"); break;
        case CODE_SAMPLE_MISSED: RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "board: a sensor sample was missed"); break;
        case CODE_LEVEL_SESSION:
          RCLCPP_INFO(get_logger(), "board: auto_level done, level and gyro offsets in use until power off");
          resync_ = true;                           // read back in the watchdog (not this thread)
          break;
        case CODE_LEVEL_SKIPPED:
          RCLCPP_WARN(get_logger(), "board: auto_level skipped (not still within 20 s, or over 10 deg "
            "from level): the stored mount in use");
          resync_ = true;
          break;
        case CODE_CAL_OK:
        case CODE_CAL_MOVING:
        case CODE_CAL_NOT_LEVEL: {
          std::lock_guard<std::mutex> l(cal_mutex_);
          cal_code_ = code;
          cal_cv_.notify_all();
          break;
        }
        default: RCLCPP_WARN(get_logger(), "board: SYS_CODE 0x%02X", code); break;
      }
    }
  }

  // ---------------------------------------------------------------- calibration

  void calibrate(std_srvs::srv::Trigger::Response & res)
  {
    if (!serial_.is_open()) {
      res.success = false;
      res.message = "board not connected";
      return;
    }
    const double t = get_parameter("calibration_time").as_double();
    {
      std::lock_guard<std::mutex> l(cal_mutex_);
      cal_code_ = 0;
    }
    RCLCPP_INFO(get_logger(), "calibration for %.1f s: robot on level ground, keep it still", t);
    send_sysctl(SYSCTL_CALIBRATE);
    std::unique_lock<std::mutex> l(cal_mutex_);
    if (!cal_cv_.wait_for(l, std::chrono::duration<double>(t + 3.0), [&] { return cal_code_ != 0; })) {
      res.success = false;
      res.message = "no result from the board";
      return;
    }
    const uint8_t code = cal_code_;
    l.unlock();
    res.success = code == CODE_CAL_OK;
    res.message = code == CODE_CAL_OK ? "done: gyro offsets and level (mount roll, pitch) saved on the board"
                : code == CODE_CAL_MOVING ? "refused: it moved, keep it still"
                : "gyro offsets saved; over 10 deg from level, so the mount was not changed";
    RCLCPP_INFO(get_logger(), "calibration %s", res.message.c_str());
    if (code != CODE_CAL_MOVING) {
      sync_calibration();
    }
  }

  // ---------------------------------------------------------------- state

  struct Reply { uint8_t result; uint8_t value[4]; };

  std::string device_, imu_frame_, mag_frame_, imu_topic_, mag_topic_;
  std::atomic<bool> publish_mag_{false};
  double orientation_var_, orientation_var_yaw_, gyro_var_, accel_var_, mag_var_;
  int64_t latency_ns_ = 0;

  Serial serial_;
  std::vector<uint8_t> rx_;                        // reader thread only
  std::unique_ptr<drivers::fximu2_driver::PassiveTimeMapper> time_mapper_;
  bool have_seq_ = false;
  int warmup_ = 0;
  uint8_t prev_seq_ = 0;
  std::atomic<uint64_t> packets_{0}, lost_{0}, crc_errors_{0}, skipped_{0};
  uint32_t ticks_ = 0;
  uint64_t errors_logged_ = 0;
  std::atomic<bool> resync_{false};

  std::mutex reply_mutex_;
  std::condition_variable reply_cv_;
  std::map<uint32_t, Reply> replies_;

  std::mutex cal_mutex_;
  std::condition_variable cal_cv_;
  uint8_t cal_code_ = 0;

  std::atomic<bool> syncing_{false};
  std::atomic<bool> configured_{false}, pushing_{false}, restart_deferred_{false}, restart_requested_{false};

  lc::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  std::mutex mag_pub_mutex_;                       // mag_pub_ changes live (publish_mag, enable_mag)
  lc::LifecyclePublisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_srv_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_cb_;
};

}  // namespace fximu2_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<fximu2_driver::Fximu2Node>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
