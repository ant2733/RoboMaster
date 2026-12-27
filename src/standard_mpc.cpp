#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/dm_imu/dm_imu.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/multithread/commandgener.hpp"
#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_buff/buff_aimer.hpp"
#include "tasks/auto_buff/buff_detector.hpp"
#include "tasks/auto_buff/buff_solver.hpp"
#include "tasks/auto_buff/buff_target.hpp"
#include "tasks/auto_buff/buff_type.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto yaml = tools::load(config_path);
  const bool auto_fire = yaml["auto_fire"] ? yaml["auto_fire"].as<bool>() : true;
  const bool has_display = std::getenv("DISPLAY") != nullptr;
  const bool dual_camera =
    (yaml["dual_camera"] ? yaml["dual_camera"].as<bool>() : false) && yaml["camera_left"] &&
    yaml["camera_right"];
  const int lost_frames = yaml["lost_frames"] ? yaml["lost_frames"].as<int>() : 5;
  const auto cam_timeout =
    std::chrono::milliseconds(yaml["camera_timeout_ms"] ? yaml["camera_timeout_ms"].as<int>() : 500);
  const auto retry_delay =
    std::chrono::milliseconds(yaml["retry_delay_ms"] ? yaml["retry_delay_ms"].as<int>() : 500);
  const double tele_margin_x =
    yaml["tele_switch_margin_x"] ? yaml["tele_switch_margin_x"].as<double>() : 260.0;
  const double tele_margin_y =
    yaml["tele_switch_margin_y"] ? yaml["tele_switch_margin_y"].as<double>() : 200.0;
  const double tele_min_dist =
    yaml["tele_min_distance"] ? yaml["tele_min_distance"].as<double>() : 3.0;

  tools::logger()->info(
    "[standard_mpc] config={}, dual_camera={}, auto_fire={}, display={}", config_path, dual_camera,
    auto_fire, has_display);

  tools::Exiter exiter;
  tools::Plotter plotter;
  tools::Recorder recorder;

  io::Gimbal gimbal(config_path);

  std::unique_ptr<io::Camera> single_cam;
  std::unique_ptr<io::Camera> wide_cam;
  std::unique_ptr<io::Camera> tele_cam;
  auto_aim::CameraCalibration wide_calib;
  auto_aim::CameraCalibration tele_calib;

  if (dual_camera) {
    wide_cam = std::make_unique<io::Camera>(config_path, "camera_left");
    tele_cam = std::make_unique<io::Camera>(config_path, "camera_right");
    wide_calib = auto_aim::Solver::load_camera_calibration(config_path, "camera_left");
    tele_calib = auto_aim::Solver::load_camera_calibration(config_path, "camera_right");
  } else {
    single_cam = std::make_unique<io::Camera>(config_path);
  }

  auto_aim::YOLO yolo(config_path, has_display);
  auto_aim::Solver solver(config_path);
  if (dual_camera) solver.set_camera_calibration(wide_calib);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  auto_buff::Buff_Detector buff_detector(config_path);
  auto_buff::Solver buff_solver(config_path);
  auto_buff::SmallTarget buff_small_target;
  auto_buff::BigTarget buff_big_target;
  auto_buff::Aimer buff_aimer(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  std::atomic<bool> quit = false;
  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  std::atomic<int> last_armor_cnt{0};
  std::atomic<int> frame_cnt{0};
  std::atomic<double> last_det_ms{0.0};
  std::atomic<bool> active_is_tele{false};
  std::atomic<bool> wide_online_flag{false};
  std::atomic<bool> tele_online_flag{false};
  std::atomic<int64_t> last_target_push_ns{0};
  auto last_status_log = std::chrono::steady_clock::now() - 1s;
  auto last_mode{io::GimbalMode::IDLE};

  auto plan_thread = std::thread([&]() {
    auto last_fire_true = std::chrono::steady_clock::time_point::min();
    auto_aim::Plan last_good_plan{false};

    while (!quit) {
      if (mode == io::GimbalMode::AUTO_AIM) {
        auto target = target_queue.front();
        auto gs = gimbal.state();

        auto now_fire = std::chrono::steady_clock::now();
        auto now_ns = now_fire.time_since_epoch().count();
        bool target_fresh = (now_ns - last_target_push_ns.load()) < 150'000'000LL;
        auto_aim::Plan plan{false};
        if (target_fresh) {
          plan = planner.plan(target, gs.bullet_speed);
        }

        if (plan.control) {
          last_good_plan = plan;
          if (plan.fire && auto_fire) {
            last_fire_true = now_fire;
          }
        }

        const bool fire_hold =
          target_fresh && auto_fire &&
          (last_fire_true != std::chrono::steady_clock::time_point::min()) &&
          (now_fire - last_fire_true < 450ms);
        if (!plan.control && fire_hold && last_good_plan.control) {
          plan = last_good_plan;
          plan.yaw_vel = 0.0f;
          plan.yaw_acc = 0.0f;
          plan.pitch_vel = 0.0f;
          plan.pitch_acc = 0.0f;
        }

        if (last_armor_cnt.load() == 0) {
          plan.yaw_vel = 0.0f;
          plan.yaw_acc = 0.0f;
          plan.pitch_vel = 0.0f;
          plan.pitch_acc = 0.0f;
        } else {
          plan.yaw_vel = std::clamp(plan.yaw_vel * 0.3f, -1.5f, 1.5f);
          plan.pitch_vel = std::clamp(plan.pitch_vel * 0.3f, -1.5f, 1.5f);
        }

        const bool fire_cmd = plan.control && auto_fire && (plan.fire || fire_hold);
        gimbal.send(
          plan.control, fire_cmd, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);

        auto now_log = std::chrono::steady_clock::now();
        auto dt_log = tools::delta_time(now_log, last_status_log);
        if (dt_log >= 0.5) {
          last_status_log = now_log;
          double fps = frame_cnt.exchange(0) / dt_log;
          constexpr double R2D = 57.2957795;
          tools::logger()->info(
            "[standard_mpc] cam={}({}/{}) fps={:.1f} det={:.1f}ms armors={} ctrl={} fire={} "
            "cnt={} cmd=({:+.2f},{:+.2f})deg enc=({:+.2f},{:+.2f})deg",
            active_is_tele.load() ? "TELE16" : "WIDE6", wide_online_flag.load() ? "6OK" : "6--",
            tele_online_flag.load() ? "16OK" : "16--", fps, last_det_ms.load(),
            last_armor_cnt.load(), plan.control, fire_cmd, gs.bullet_count, plan.yaw * R2D,
            plan.pitch * R2D, gs.yaw * R2D, gs.pitch * R2D);
        }
      }
      std::this_thread::sleep_for(10ms);
    }
  });

  cv::Mat cam_imgs[2];
  std::chrono::steady_clock::time_point cam_stamps[2]{};
  bool use_tele = false;
  int tele_misses = 0;
  std::chrono::steady_clock::time_point retry_at{};

  while (!exiter.exit()) {
    mode = gimbal.mode();

    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
    }

    bool tele_online = false;
    if (dual_camera) {
      bool fresh[2] = {
        wide_cam->try_read(cam_imgs[0], cam_stamps[0]),
        tele_cam->try_read(cam_imgs[1], cam_stamps[1])};
      const auto now = std::chrono::steady_clock::now();
      bool online[2] = {
        !cam_imgs[0].empty() && (now - cam_stamps[0] < cam_timeout),
        !cam_imgs[1].empty() && (now - cam_stamps[1] < cam_timeout)};
      wide_online_flag = online[0];
      tele_online_flag = online[1];
      tele_online = online[1];

      if (use_tele && (!online[1] || mode.load() != io::GimbalMode::AUTO_AIM)) {
        use_tele = false;
        tele_misses = 0;
        retry_at = now + retry_delay;
      }

      const int active = use_tele ? 1 : 0;
      if (!fresh[active] || !online[active]) {
        std::this_thread::sleep_for(1ms);
        continue;
      }
      img = cam_imgs[active];
      t = cam_stamps[active];
      solver.set_camera_calibration(use_tele ? tele_calib : wide_calib);
    } else {
      single_cam->read(img, t);
    }

    auto q = gimbal.q(t);
    auto gs = gimbal.state();
    recorder.record(img, q, t);
    solver.set_R_gimbal2world(q);

    /// 自瞄
    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      auto t_det0 = std::chrono::steady_clock::now();
      auto armors = yolo.detect(img);
      last_det_ms = tools::delta_time(std::chrono::steady_clock::now(), t_det0) * 1000.0;
      frame_cnt++;

      auto targets = tracker.track(armors, t);
      last_armor_cnt = static_cast<int>(armors.size());
      if (!targets.empty())
        target_queue.push(targets.front());
      else
        target_queue.push(std::nullopt);
      last_target_push_ns = std::chrono::steady_clock::now().time_since_epoch().count();

      if (dual_camera) {
        const auto now = std::chrono::steady_clock::now();
        if (use_tele) {
          if (!armors.empty()) {
            tele_misses = 0;
          } else if (++tele_misses >= lost_frames) {
            use_tele = false;
            tele_misses = 0;
            retry_at = now + retry_delay;
            tools::logger()->info("[dual_camera] 16mm lost -> 6mm wide patrol");
          }
        } else if (!armors.empty() && !targets.empty() && tele_online && now >= retry_at) {
          const auto & a = armors.front();
          const auto x = targets.front().ekf_x();
          const double target_dist = std::hypot(x[0], x[2]);
          const double dx = std::abs(a.center.x - img.cols * 0.5);
          const double dy = std::abs(a.center.y - img.rows * 0.5);
          if (target_dist >= tele_min_dist && dx <= tele_margin_x && dy <= tele_margin_y) {
            auto tele_probe = yolo.detect(cam_imgs[1]);
            if (!tele_probe.empty()) {
              use_tele = true;
              tele_misses = 0;
              tools::logger()->info(
                "[dual_camera] 6mm -> 16mm tele handoff (dist={:.2f}m, dx={:.0f}, dy={:.0f} px)",
                target_dist, dx, dy);
            } else {
              retry_at = now + retry_delay;
            }
          }
        }
        active_is_tele = use_tele;
      }
    }

    /// 打符
    else if (mode.load() == io::GimbalMode::SMALL_BUFF || mode.load() == io::GimbalMode::BIG_BUFF) {
      buff_solver.set_R_gimbal2world(q);

      auto power_runes = buff_detector.detect(img);

      buff_solver.solve(power_runes);

      auto_aim::Plan buff_plan;
      if (mode.load() == io::GimbalMode::SMALL_BUFF) {
        buff_small_target.get_target(power_runes, t);
        auto target_copy = buff_small_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      } else if (mode.load() == io::GimbalMode::BIG_BUFF) {
        buff_big_target.get_target(power_runes, t);
        auto target_copy = buff_big_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      }
      gimbal.send(
        buff_plan.control, buff_plan.control && buff_plan.fire && auto_fire, buff_plan.yaw,
        buff_plan.yaw_vel, buff_plan.yaw_acc, buff_plan.pitch, buff_plan.pitch_vel,
        buff_plan.pitch_acc);

    } else
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
