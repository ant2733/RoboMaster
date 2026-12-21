#include "gimbal.hpp"

#include <algorithm>
#include <cmath>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");
  uint32_t baudrate = yaml["baudrate"] ? yaml["baudrate"].as<uint32_t>() : 115200;
  override_q_yaw_with_enc_ =
    yaml["override_q_yaw_with_enc"] ? yaml["override_q_yaw_with_enc"].as<bool>() : false;
  if (override_q_yaw_with_enc_) {
    tools::logger()->warn(
      "[Gimbal] override_q_yaw_with_enc=true: using encoder yaw to replace spinning IMU q yaw.");
  }
  adapt_cboard_pitch_ =
    yaml["adapt_cboard_pitch"] ? yaml["adapt_cboard_pitch"].as<bool>() : false;
  if (adapt_cboard_pitch_) {
    tools::logger()->warn(
      "[Gimbal] adapt_cboard_pitch=true: inverting pitch command and compensating encoder/IMU zero offset.");
  }

  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(baudrate);
    auto timeout = serial::Timeout::simpleTimeout(20);
    serial_.setTimeout(timeout);
    serial_.open();
    tools::logger()->info("[Gimbal] Opened serial {} @ {} bps.", com_port, baudrate);
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  {
    std::unique_lock<std::mutex> lock(mutex_);
    q_cv_.wait(lock, [this] { return !q_history_.empty() || quit_.load(); });
  }
  tools::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  q_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  serial_.close();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (q_history_.empty()) return Eigen::Quaterniond::Identity();
  if (q_history_.size() == 1 || t <= std::get<1>(q_history_.front())) {
    return std::get<0>(q_history_.front()).normalized();
  }
  if (t >= std::get<1>(q_history_.back())) {
    return std::get<0>(q_history_.back()).normalized();
  }

  // 从最新往回找包含 t 的区间 [t_a, t_b]（通常只需 1~5 步）
  for (size_t i = q_history_.size() - 1; i > 0; --i) {
    const auto & [q_a, t_a] = q_history_[i - 1];
    const auto & [q_b, t_b] = q_history_[i];
    if (t_a <= t && t <= t_b) {
      double t_ab = tools::delta_time(t_b, t_a);
      if (t_ab <= 1e-9) return q_b.normalized();
      double k = std::clamp(tools::delta_time(t, t_a) / t_ab, 0.0, 1.0);
      return q_a.slerp(k, q_b).normalized();
    }
  }
  return std::get<0>(q_history_.back()).normalized();
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  bool finite = std::isfinite(VisionToGimbal.yaw) && std::isfinite(VisionToGimbal.yaw_vel) &&
                std::isfinite(VisionToGimbal.yaw_acc) && std::isfinite(VisionToGimbal.pitch) &&
                std::isfinite(VisionToGimbal.pitch_vel) && std::isfinite(VisionToGimbal.pitch_acc);

  if (!finite) {
    tools::logger()->warn("[Gimbal] Non-finite command detected, releasing control safely.");
    VisionToGimbal.mode = 0;
    VisionToGimbal.yaw = 0.0f;
    VisionToGimbal.yaw_vel = 0.0f;
    VisionToGimbal.yaw_acc = 0.0f;
    VisionToGimbal.pitch = 0.0f;
    VisionToGimbal.pitch_vel = 0.0f;
    VisionToGimbal.pitch_acc = 0.0f;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  tx_data_.head[0] = 'S';
  tx_data_.head[1] = 'P';
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  if (adapt_cboard_pitch_ && pitch_offset_ready_) {
    tx_data_.pitch = pitch_offset_rad_ - VisionToGimbal.pitch;
    tx_data_.pitch_vel = -VisionToGimbal.pitch_vel;
    tx_data_.pitch_acc = -VisionToGimbal.pitch_acc;
  } else {
    tx_data_.pitch = VisionToGimbal.pitch;
    tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
    tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
  }
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  io::VisionToGimbal cmd{};
  cmd.mode = control ? (fire ? 2 : 1) : 0;
  cmd.yaw = yaw;
  cmd.yaw_vel = yaw_vel;
  cmd.yaw_acc = yaw_acc;
  cmd.pitch = pitch;
  cmd.pitch_vel = pitch_vel;
  cmd.pitch_acc = pitch_acc;
  send(cmd);
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    return false;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");
  int error_count = 0;

  while (!quit_) {
    if (error_count > 500) {
      error_count = 0;
      tools::logger()->warn("[Gimbal] Too many errors, attempting to reconnect...");
      reconnect();
      continue;
    }

    uint8_t byte = 0;
    if (!read(&byte, 1)) {
      error_count++;
      continue;
    }
    if (byte != 'S') continue;

    bool header_ok = false;
    while (!quit_) {
      if (!read(&byte, 1)) {
        error_count++;
        break;
      }
      if (byte == 'P') {
        header_ok = true;
        break;
      }
      if (byte == 'S') continue;
      break;
    }
    if (!header_ok) continue;

    rx_data_.head[0] = 'S';
    rx_data_.head[1] = 'P';
    auto t = std::chrono::steady_clock::now();

    if (!read(
          reinterpret_cast<uint8_t *>(&rx_data_) + sizeof(rx_data_.head),
          sizeof(rx_data_) - sizeof(rx_data_.head))) {
      error_count++;
      continue;
    }

    if (!tools::check_crc16(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_))) {
      tools::logger()->debug("[Gimbal] CRC16 check failed.");
      continue;
    }

    error_count = 0;
    Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);
    if (!q.coeffs().allFinite() || q.squaredNorm() < 0.25) {
      tools::logger()->warn("[Gimbal] Invalid quaternion received, frame dropped.");
      continue;
    }
    q.normalize();
    auto q_ypr = tools::eulers(q, 2, 1, 0);
    if (override_q_yaw_with_enc_ && std::isfinite(rx_data_.yaw)) {
      q = Eigen::Quaterniond(tools::rotation_matrix({rx_data_.yaw, q_ypr[1], q_ypr[2]})).normalized();
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (q_history_.size() >= kMaxQueueSize) q_history_.pop_front();
      q_history_.emplace_back(q, t);

      if (adapt_cboard_pitch_ && std::isfinite(rx_data_.pitch)) {
        float sample_offset = rx_data_.pitch - static_cast<float>(q_ypr[1]);
        if (!pitch_offset_ready_) {
          pitch_offset_rad_ = sample_offset;
          pitch_offset_ready_ = true;
        } else {
          pitch_offset_rad_ = 0.98f * pitch_offset_rad_ + 0.02f * sample_offset;
        }
      }

      state_.yaw = rx_data_.yaw;
      state_.yaw_vel = rx_data_.yaw_vel;
      if (adapt_cboard_pitch_ && pitch_offset_ready_) {
        state_.pitch = pitch_offset_rad_ - rx_data_.pitch;
        state_.pitch_vel = -rx_data_.pitch_vel;
      } else {
        state_.pitch = rx_data_.pitch;
        state_.pitch_vel = rx_data_.pitch_vel;
      }
      state_.bullet_speed = rx_data_.bullet_speed;
      state_.bullet_count = rx_data_.bullet_count;

      switch (rx_data_.mode) {
        case 0:
          mode_ = GimbalMode::IDLE;
          break;
        case 1:
          mode_ = GimbalMode::AUTO_AIM;
          break;
        case 2:
          mode_ = GimbalMode::SMALL_BUFF;
          break;
        case 3:
          mode_ = GimbalMode::BIG_BUFF;
          break;
        default:
          mode_ = GimbalMode::IDLE;
          tools::logger()->warn("[Gimbal] Invalid mode: {}", rx_data_.mode);
          break;
      }
    }
    q_cv_.notify_all();
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::reconnect()
{
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      serial_.open();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        q_history_.clear();
      }
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace io
