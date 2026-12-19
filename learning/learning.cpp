#include <cmath>
#include <fmt/format.h>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "camera_switch.hpp"
#include "io/camera.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"

namespace
{
using namespace dual_camera;

struct View
{
  const char * window;
  std::string lens;
  cv::Mat image;
  Clock::time_point stamp{};
  bool online = false;

  void show(const std::string & status, bool active) const
  {
    cv::Mat out;
    if (online) out = image.clone();
    else out = cv::Mat::zeros(600, 800, CV_8UC3);
    cv::rectangle(out, {0, 0, out.cols, 60}, {30, 25, 20}, cv::FILLED);
    const cv::Scalar color = active ? cv::Scalar(100, 255, 120) : cv::Scalar(200, 200, 200);
    cv::putText(out, lens + "   " + (online ? status : "NO FRAME"), {16, 40},
                cv::FONT_HERSHEY_SIMPLEX, 0.9, color, 2, cv::LINE_AA);
    cv::imshow(window, out);
  }
};

cv::Point2f plate_center(const Armor & armor)
{
  // Opposite corners of the projected plate intersect at its projected center.
  const auto & p = armor.points;
  if (p.size() != 4) return armor.center;
  const auto a = p[2] - p[0], b = p[3] - p[1];
  const double det = a.cross(b);
  if (std::abs(det) < 1e-6) return armor.center;
  const double t = (p[1] - p[0]).cross(b) / det;
  const double u = (p[1] - p[0]).cross(a) / det;
  if (t < 0 || t > 1 || u < 0 || u > 1) return armor.center;
  return p[0] + a * static_cast<float>(t);
}

std::string annotate(cv::Mat & img, const Armor & a)
{
  const auto c = plate_center(a);
  for (size_t i = 0; i < a.points.size(); ++i)
    cv::line(img, a.points[i], a.points[(i + 1) % a.points.size()], {0, 230, 255}, 2, cv::LINE_AA);
  cv::circle(img, c, 5, {60, 255, 90}, cv::FILLED, cv::LINE_AA);
  return fmt::format("{} {} {:.0f}%  ({:.1f}, {:.1f}) px", auto_aim::COLORS[a.color],
                     auto_aim::ARMOR_NAMES[a.name], a.confidence * 100, c.x, c.y);
}
}  // namespace

int main() try
{
  const std::string path = "configs/two_camera.yaml";
  const auto yaml = YAML::LoadFile(path);
  const auto wide_sn = yaml["camera_left"]["serial_number"].as<std::string>();
  const auto tele_sn = yaml["camera_right"]["serial_number"].as<std::string>();
  const Millis timeout(yaml["camera_timeout_ms"].as<int>());
  if (wide_sn.empty() || tele_sn.empty() || wide_sn == tele_sn || timeout.count() <= 0)
    throw std::invalid_argument("Check serial numbers and camera_timeout_ms");

  CameraSwitch mode(yaml["target_color"].as<std::string>(), yaml["lost_frames"].as<int>(),
                    Millis(yaml["retry_delay_ms"].as<int>()));
  auto log = tools::logger();
  tools::Exiter exiter;
  auto_aim::YOLO yolo(path, false);
  log->info("YOLO ready. 6mm {} patrol, 16mm {} detail", wide_sn, tele_sn);
  io::Camera wide(path, "camera_left"), tele(path, "camera_right");
  View views[] = {{"image_left", "6mm " + wide_sn}, {"image_right", "16mm " + tele_sn}};
  for (int i = 0; i < 2; ++i) {
    cv::namedWindow(views[i].window, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
    cv::resizeWindow(views[i].window, 720, 540);
    cv::moveWindow(views[i].window, 30 + 740 * i, 60);
    views[i].show("", false);
  }

  int frames[2] = {};
  int hits[2] = {};
  while (!exiter.exit()) {
    bool fresh[] = {wide.try_read(views[0].image, views[0].stamp),
                    tele.try_read(views[1].image, views[1].stamp)};
    const auto now = Clock::now();
    for (int i = 0; i < 2; ++i) {
      auto & v = views[i];
      bool online = !v.image.empty() && now - v.stamp < timeout;
      if (v.online != online) {
        v.online = online;
        if (!online) v.show("", false);
        log->info("{} {}", v.lens, online ? "online" : "timeout");
      }
    }
    if (mode.tele() && !views[1].online) {
      mode.lost(now);
      log->warn("16mm timeout -> 6mm patrol");
    }

    // A switch takes effect on the next fresh frame, never on a cached preview.
    const int active = mode.tele() ? 1 : 0;
    auto & v = views[active];
    if (fresh[active] && v.online) {
      const auto detections = yolo.detect(v.image, ++frames[active]);
      const auto * match = mode.update(detections, now, views[1].online);
      std::string status = active ? "DETAIL" : "PATROL";
      if (match) {
        ++hits[active];
        status += "   " + annotate(v.image, *match);
      } else if (active) {
        status += mode.tele() ? fmt::format("   missed {}", mode.misses()) : "   LOST";
      }
      if (!active && mode.tele()) log->info("6mm -> 16mm: {}", status);
      if (active && !mode.tele()) log->info("16mm lost -> 6mm patrol");
      v.show(status, true);
    }
    const int standby = 1 - active;
    if (fresh[standby] && views[standby].online) views[standby].show("STANDBY", false);

    int key = cv::waitKey(2);
    if (key == 27 || key == 'q') break;
  }
  log->info("YOLO frames/hits: 6mm {}/{}, 16mm {}/{}", frames[0], hits[0], frames[1], hits[1]);
  return 0;
} catch (const std::exception & e) {
  tools::logger()->error("Dual camera: {}", e.what());
  return 1;
}
