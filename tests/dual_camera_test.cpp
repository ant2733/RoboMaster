#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <opencv2/opencv.hpp>

#include "learning/camera_switch.hpp"
#include "tasks/auto_aim/yolo.hpp"

using namespace dual_camera;

void require(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

int main() try
{
  // Exercise both roles without opening USB devices or a display.
  auto_aim::YOLO model("configs/two_camera.yaml", false);
  cv::VideoCapture clip("assets/demo/demo.avi");
  require(clip.isOpened(), "Missing demo video");
  cv::Mat frame;
  CameraSwitch mode("any", 5, Millis(500));
  auto now = Clock::now();
  for (int i = 0; i < 250 && clip.read(frame); ++i) {
    auto wide = model.detect(frame);
    const auto * plate = mode.update(wide, now, true);
    if (!plate) continue;
    require(mode.tele(), "Wide hit did not switch to tele");
    // Approximate the narrower view with a crop around the detected plate.
    int w = frame.cols * 6 / 16, h = frame.rows * 6 / 16;
    int x = std::clamp(cvRound(plate->center.x) - w / 2, 0, frame.cols - w);
    int y = std::clamp(cvRound(plate->center.y) - h / 2, 0, frame.rows - h);
    cv::Mat crop;
    cv::resize(frame(cv::Rect(x, y, w, h)), crop, frame.size());
    auto tele = model.detect(crop);
    if (!mode.update(tele, now, true)) {
      mode.lost(now);
      now += Millis(500);
      continue;
    }
    std::cout << "wide frame " << i << ": " << auto_aim::COLORS[plate->color] << " "
              << auto_aim::ARMOR_NAMES[plate->name] << " " << plate->confidence << std::endl;

    auto blank = model.detect(cv::Mat::zeros(frame.size(), frame.type()));
    require(blank.empty(), "Unexpected detection in black frame");
    auto other = model.detect(crop);
    for (auto & a : other) a.color = plate->color == auto_aim::red ? auto_aim::blue : auto_aim::red;
    require(!mode.update(other, now, true) && mode.misses() == 1, "Wrong color accepted");

    for (auto & a : other) {
      a.color = plate->color;
      a.name = plate->name == auto_aim::two ? auto_aim::three : auto_aim::two;
    }
    require(!mode.update(other, now, true) && mode.misses() == 2, "Wrong number accepted");
    require(mode.update(tele, now, true) != nullptr, "Tele match failed");
    require(mode.tele() && mode.misses() == 0, "Tele reacquisition failed");
    std::cout << "tele crop matched" << std::endl;
    for (int n = 1; n <= 5; ++n) {
      now += Millis(50);
      mode.update(blank, now, true);
      require(mode.tele() == (n < 5), "Incorrect dropout threshold");
    }
    mode.update(wide, now + Millis(499), true);
    require(!mode.tele(), "Cooldown ignored");
    mode.update(wide, now + Millis(500), false);
    require(!mode.tele(), "Switched to an offline camera");
    mode.update(wide, now + Millis(500), true);
    require(mode.tele(), "Did not reacquire after cooldown");
    std::cout << "PASS: wide -> tele -> five misses -> wide -> tele" << std::endl;
    return 0;
  }
  throw std::runtime_error("No matching wide/cropped plate in demo");
} catch (const std::exception & e) {
  std::cerr << e.what() << std::endl;
  return 1;
}
