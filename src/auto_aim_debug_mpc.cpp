#include <fmt/format.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{dry-run        | false               | 只读诊断模式：不控云台、不开火，打印 px/d/gim/wld/cmd/enc}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto yaml = tools::load(config_path);
  const bool dry_run = cli.get<bool>("dry-run");
  const bool auto_fire = !dry_run && (yaml["auto_fire"] ? yaml["auto_fire"].as<bool>() : true);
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
    "[auto_aim_debug_mpc] config={}, dual_camera={}, auto_fire={}, display={}", config_path,
    dual_camera, auto_fire, has_display);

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

  std::atomic<bool> quit = false;
  std::atomic<int> last_armor_cnt{0};
  std::atomic<double> dbg_px_u{0.0}, dbg_px_v{0.0}, dbg_dist{0.0};
  std::atomic<double> dbg_gim_yaw{0.0}, dbg_gim_pit{0.0};
  std::atomic<double> dbg_wld_yaw{0.0}, dbg_wld_pit{0.0};
  std::atomic<double> dbg_vx{0.0}, dbg_vy{0.0}, dbg_ratio{0.0};
  std::atomic<int> dbg_is_big{0};
  std::atomic<int> frame_cnt{0};
  std::atomic<double> last_det_ms{0.0};
  std::atomic<bool> active_is_tele{false};
  std::atomic<bool> wide_online_flag{false};
  std::atomic<bool> tele_online_flag{false};
  std::atomic<int64_t> last_target_push_ns{0};
  auto last_status_log = std::chrono::steady_clock::now() - 1s;

  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();
    uint16_t last_bullet_count = 0;
    auto last_fire_true = std::chrono::steady_clock::time_point::min();
    auto_aim::Plan last_good_plan{false};

    while (!quit) {
      auto mode = gimbal.mode();
      auto target = target_queue.front();
      auto gs = gimbal.state();

      auto now_fire = std::chrono::steady_clock::now();
      auto now_ns = now_fire.time_since_epoch().count();
      bool target_fresh = (now_ns - last_target_push_ns.load()) < 150'000'000LL;
      auto_aim::Plan plan{false};
      if (mode == io::GimbalMode::AUTO_AIM && target_fresh) {
        plan = planner.plan(target, gs.bullet_speed);
      }

      if (plan.control) {
        last_good_plan = plan;
        if (plan.fire && auto_fire) {
          last_fire_true = now_fire;
        }
      }

      // 450ms 开火连续保持（跨越短暂 Target diverged 闪断，防止电控反复重置 SPINUP 导致拨弹盘不转）
      const bool fire_hold =
        (mode == io::GimbalMode::AUTO_AIM) && target_fresh && auto_fire &&
        (last_fire_true != std::chrono::steady_clock::time_point::min()) &&
        (now_fire - last_fire_true < 450ms);
      if (!plan.control && fire_hold && last_good_plan.control) {
        plan = last_good_plan;
        plan.yaw_vel = 0.0f;
        plan.yaw_acc = 0.0f;
        plan.pitch_vel = 0.0f;
        plan.pitch_acc = 0.0f;
      }
      // 限幅速度前馈，且在丢帧外推期（armors==0）清零前馈，防止 EKF 速度尖峰引起云台抽搐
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
      if (dry_run) {
        gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
      } else {
        gimbal.send(
          plan.control, fire_cmd, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);
      }

      auto fired = gs.bullet_count > last_bullet_count;
      last_bullet_count = gs.bullet_count;

      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

      data["gimbal_yaw"] = gs.yaw;
      data["gimbal_yaw_vel"] = gs.yaw_vel;
      data["gimbal_pitch"] = gs.pitch;
      data["gimbal_pitch_vel"] = gs.pitch_vel;

      data["target_yaw"] = plan.target_yaw;
      data["target_pitch"] = plan.target_pitch;

      data["plan_yaw"] = plan.yaw;
      data["plan_yaw_vel"] = plan.yaw_vel;
      data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"] = plan.pitch;
      data["plan_pitch_vel"] = plan.pitch_vel;
      data["plan_pitch_acc"] = plan.pitch_acc;

      data["fire"] = fire_cmd ? 1 : 0;
      data["fired"] = fired ? 1 : 0;

      if (target.has_value()) {
        data["target_z"] = target->ekf_x()[4];   //z
        data["target_vz"] = target->ekf_x()[5];  //vz
        data["w"] = target->ekf_x()[7];
      } else {
        data["w"] = 0.0;
      }

      auto now_log = std::chrono::steady_clock::now();
      auto dt_log = tools::delta_time(now_log, last_status_log);
      if (dt_log >= (dry_run ? 0.25 : 0.5)) {
        last_status_log = now_log;
        double fps = frame_cnt.exchange(0) / dt_log;
        constexpr double R2D = 57.2957795;
        if (dual_camera) {
          tools::logger()->info(
            "[auto_aim_debug_mpc] cam={}({}/{}) fps={:.1f} det={:.1f}ms armors={} "
            "px=({:.0f},{:.0f}) d={:.2f}m({}/{:.1f}) gim=({:+.1f},{:+.1f}) wld=({:+.1f},{:+.1f}) "
            "v=({:+.2f},{:+.2f}) ctrl={} fire={} cnt={} cmd=({:+.2f},{:+.2f}) enc=({:+.2f},{:+.2f})",
            active_is_tele.load() ? "TELE16" : "WIDE6", wide_online_flag.load() ? "6OK" : "6--",
            tele_online_flag.load() ? "16OK" : "16--", fps, last_det_ms.load(),
            last_armor_cnt.load(), dbg_px_u.load(), dbg_px_v.load(), dbg_dist.load(),
            dbg_is_big.load() ? "B" : "S", dbg_ratio.load(),
            dbg_gim_yaw.load(), dbg_gim_pit.load(), dbg_wld_yaw.load(), dbg_wld_pit.load(),
            dbg_vx.load(), dbg_vy.load(), plan.control, fire_cmd, gs.bullet_count,
            plan.yaw * R2D, plan.pitch * R2D, gs.yaw * R2D, gs.pitch * R2D);
        } else {
          tools::logger()->info(
            "[auto_aim_debug_mpc] fps={:.1f} det={:.1f}ms mode={} armors={} ctrl={} fire={} "
            "cmd=({:+.2f},{:+.2f})deg enc=({:+.2f},{:+.2f})deg",
            fps, last_det_ms.load(), gimbal.str(mode), last_armor_cnt.load(), plan.control,
            fire_cmd, plan.yaw * R2D, plan.pitch * R2D, gs.yaw * R2D, gs.pitch * R2D);
        }
      }
      plotter.plot(data);

      std::this_thread::sleep_for(10ms);
    }
  });

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  auto last_mode = gimbal.mode();

  // 双相机状态
  cv::Mat cam_imgs[2];
  std::chrono::steady_clock::time_point cam_stamps[2]{};
  bool use_tele = false;
  int tele_misses = 0;
  std::chrono::steady_clock::time_point retry_at{};

  while (!exiter.exit()) {
    auto mode = gimbal.mode();
    if (mode != last_mode) {
      tools::logger()->info("[auto_aim_debug_mpc] Gimbal mode -> {}", gimbal.str(mode));
      last_mode = mode;
    }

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

      if (use_tele && !online[1]) {
        use_tele = false;
        tele_misses = 0;
        retry_at = now + retry_delay;
        tools::logger()->warn("[dual_camera] 16mm timeout -> fallback to 6mm wide");
      }

      const int active = use_tele ? 1 : 0;
      active_is_tele = use_tele;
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
    solver.set_R_gimbal2world(q);

    auto t_det0 = std::chrono::steady_clock::now();
    auto armors = yolo.detect(img);
    last_det_ms = tools::delta_time(std::chrono::steady_clock::now(), t_det0) * 1000.0;
    frame_cnt++;

    auto targets = tracker.track(armors, t);
    last_armor_cnt = static_cast<int>(armors.size());
    if (!armors.empty()) {
      const auto & a0 = armors.front();
      constexpr double R2D = 57.2957795;
      dbg_px_u = a0.center.x;
      dbg_px_v = a0.center.y;
      dbg_dist = a0.xyz_in_gimbal.norm();
      dbg_ratio = a0.ratio;
      dbg_is_big = (a0.type == auto_aim::ArmorType::big) ? 1 : 0;
      dbg_gim_yaw = std::atan2(a0.xyz_in_gimbal[1], a0.xyz_in_gimbal[0]) * R2D;
      dbg_gim_pit = -std::atan2(a0.xyz_in_gimbal[2], std::hypot(a0.xyz_in_gimbal[0], a0.xyz_in_gimbal[1])) * R2D;
      dbg_wld_yaw = std::atan2(a0.xyz_in_world[1], a0.xyz_in_world[0]) * R2D;
      dbg_wld_pit = -std::atan2(a0.xyz_in_world[2], std::hypot(a0.xyz_in_world[0], a0.xyz_in_world[1])) * R2D;
    }
    if (!targets.empty()) {
      const auto x = targets.front().ekf_x();
      dbg_vx = x[1];
      dbg_vy = x[3];
    }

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
      } else {
        // 仅在远距(>=tele_min_dist)、居中且 16mm 实测能看到装甲板时才切换，避免近距乒乓盲丢和外参跳变
        if (!armors.empty() && !targets.empty() && tele_online_flag.load() && now >= retry_at) {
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
      }
      active_is_tele = use_tele;
    }

    if (has_display) {
      auto draw_crosshair = [](cv::Mat & m) {
        int cx = m.cols / 2;
        int cy = m.rows / 2;
        cv::line(m, {cx - 24, cy}, {cx + 24, cy}, {180, 180, 180}, 1);
        cv::line(m, {cx, cy - 24}, {cx, cy + 24}, {180, 180, 180}, 1);
      };

      cv::Mat active_vis = img.clone();
      if (!targets.empty()) {
        auto target = targets.front();
        std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
        for (const Eigen::Vector4d & xyza : armor_xyza_list) {
          auto image_points =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          tools::draw_points(active_vis, image_points, {0, 255, 0});
        }

        Eigen::Vector4d aim_xyza = planner.debug_xyza;
        auto image_points =
          solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
        tools::draw_points(active_vis, image_points, {0, 0, 255});
      }

      cv::Mat out_vis;
      if (dual_camera) {
        const cv::Size panel_size(720, 540);
        const bool wide_active = !use_tele;

        cv::Mat left_raw = wide_active
                             ? active_vis
                             : (!cam_imgs[0].empty() ? cam_imgs[0].clone()
                                                     : cv::Mat::zeros(1080, 1440, CV_8UC3));
        cv::Mat right_raw = !wide_active
                              ? active_vis
                              : (!cam_imgs[1].empty() ? cam_imgs[1].clone()
                                                      : cv::Mat::zeros(1080, 1440, CV_8UC3));

        draw_crosshair(left_raw);
        draw_crosshair(right_raw);

        const bool wide_ok = wide_online_flag.load();
        const bool tele_ok = tele_online_flag.load();
        tools::draw_text(
          left_raw,
          !wide_ok ? "6mm WIDE [OFFLINE]"
                   : (wide_active ? "6mm WIDE [ACTIVE]" : "6mm WIDE [STANDBY]"),
          {20, 50}, wide_active ? cv::Scalar(60, 255, 90) : cv::Scalar(180, 180, 180), 1.2, 2);
        tools::draw_text(
          right_raw,
          !tele_ok ? "16mm TELE [OFFLINE]"
                   : (!wide_active ? "16mm TELE [ACTIVE]" : "16mm TELE [STANDBY]"),
          {20, 50}, !wide_active ? cv::Scalar(0, 220, 255) : cv::Scalar(180, 180, 180), 1.2, 2);

        if (wide_active)
          cv::rectangle(left_raw, {4, 4}, {left_raw.cols - 5, left_raw.rows - 5}, {60, 255, 90}, 6);
        else
          cv::rectangle(
            right_raw, {4, 4}, {right_raw.cols - 5, right_raw.rows - 5}, {0, 220, 255}, 6);

        cv::Mat left_small, right_small;
        cv::resize(left_raw, left_small, panel_size);
        cv::resize(right_raw, right_small, panel_size);
        cv::hconcat(left_small, right_small, out_vis);
      } else {
        cv::resize(active_vis, out_vis, {}, 0.5, 0.5);
      }

      cv::namedWindow("reprojection", cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
      cv::imshow("reprojection", out_vis);
      auto key = cv::waitKey(1);
      if (key == 'q') break;
    }
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
