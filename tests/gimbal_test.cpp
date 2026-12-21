#include "io/gimbal/gimbal.hpp"

#include <chrono>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <thread>

#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{c control      | false               | 是否下发控云台指令（默认 false 仅只读收帧）}"
  "{f              | false               | 是否开火（需配合 -c 使用）}"
  "{hold-fire      | false               | 配合 -c -f 持续发送 mode=2（不脉冲闪断，用于测拨弹盘）}"
  "{yaw            | 0.15                | 控制模式下的目标 yaw (rad)，默认 0.15rad 约 8.6deg}"
  "{pitch          | 0.0                 | 控制模式下的目标 pitch (rad)}"
  "{seconds        | 0                   | 自动退出秒数，0 表示持续运行}"
  "{@config-path   | configs/sentry.yaml | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto test_control = cli.get<bool>("c");
  auto test_fire = cli.get<bool>("f");
  auto hold_fire = cli.get<bool>("hold-fire");
  auto cmd_yaw = static_cast<float>(cli.get<double>("yaw"));
  auto cmd_pitch = static_cast<float>(cli.get<double>("pitch"));
  auto run_seconds = cli.get<double>("seconds");
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Plotter plotter;

  io::Gimbal gimbal(config_path);

  auto t0 = std::chrono::steady_clock::now();
  auto last_log = t0 - 1s;
  auto last_mode = gimbal.mode();
  uint16_t last_bullet_count = 0;

  auto fire = false;
  auto fire_count = 0;
  auto fire_stamp = std::chrono::steady_clock::now();
  auto first_fired = false;

  tools::logger()->info(
    "[gimbal_test] started: config={}, control={}, fire={}, yaw={:.3f}rad, pitch={:.3f}rad",
    config_path, test_control, test_control && test_fire, cmd_yaw, cmd_pitch);

  while (!exiter.exit()) {
    auto mode = gimbal.mode();

    if (mode != last_mode) {
      tools::logger()->info("Gimbal mode changed: {}", gimbal.str(mode));
      last_mode = mode;
    }

    auto t = std::chrono::steady_clock::now();
    if (run_seconds > 0.0 && tools::delta_time(t, t0) >= run_seconds) break;

    auto state = gimbal.state();
    auto q = gimbal.q(t);
    auto ypr = tools::eulers(q, 2, 1, 0);

    auto fired = state.bullet_count > last_bullet_count;
    last_bullet_count = state.bullet_count;

    if (!first_fired && fired) {
      first_fired = true;
      tools::logger()->info("Gimbal first fired after: {:.3f}s", tools::delta_time(t, fire_stamp));
    }

    if (fire && fire_count > 20) {
      // 0.2 s
      fire = false;
      fire_count = 0;
    } else if (!fire && fire_count > 100) {
      // 1s
      fire = true;
      fire_count = 0;
      fire_stamp = t;
      first_fired = false;
    }
    fire_count++;

    const bool do_fire = test_control && test_fire && (hold_fire || fire);
    if (test_control) {
      gimbal.send(true, do_fire, cmd_yaw, 0, 0, cmd_pitch, 0, 0);
    } else {
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    }

    if (tools::delta_time(t, last_log) >= 0.5) {
      last_log = t;
      constexpr double R2D = 57.2957795;
      tools::logger()->info(
        "[gimbal_test] mode={} q_ypr=({:+.2f},{:+.2f},{:+.2f})deg enc_yaw={:+.2f}deg "
        "enc_pitch={:+.2f}deg bs={:.1f} cnt={}",
        gimbal.str(mode), ypr[0] * R2D, ypr[1] * R2D, ypr[2] * R2D, state.yaw * R2D,
        state.pitch * R2D, state.bullet_speed, state.bullet_count);
    }

    nlohmann::json data;
    data["q_yaw"] = ypr[0];
    data["q_pitch"] = ypr[1];
    data["yaw"] = state.yaw;
    data["vyaw"] = state.yaw_vel;
    data["pitch"] = state.pitch;
    data["vpitch"] = state.pitch_vel;
    data["bullet_speed"] = state.bullet_speed;
    data["bullet_count"] = state.bullet_count;
    data["fired"] = fired ? 1 : 0;
    data["fire"] = do_fire ? 1 : 0;
    data["t"] = tools::delta_time(t, t0);
    plotter.plot(data);

    std::this_thread::sleep_for(9ms);
  }

  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
