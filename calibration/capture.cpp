#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ?  |                          | 输出命令行参数说明}"
  "{@config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{output-folder o |      assets/img_with_q   | 输出文件夹路径   }"
  "{camera          |      camera_left         | 相机节点名（camera_left=6mm / camera_right=16mm / 空=顶层）}"
  "{no-gimbal       |      false               | 仅标内参时不连串口云台（四元数写单位四元数）}";

static bool detect_pattern(
  const cv::Mat & img, const std::string & pattern_type, const cv::Size & pattern_size,
  std::vector<cv::Point2f> & corners)
{
  if (pattern_type == "circles") {
    return cv::findCirclesGrid(img, pattern_size, corners, cv::CALIB_CB_SYMMETRIC_GRID);
  }
  cv::Mat gray;
  if (img.channels() == 3)
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  else
    gray = img;

  bool ok = cv::findChessboardCorners(
    gray, pattern_size, corners,
    cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK);
  if (ok) {
    cv::cornerSubPix(
      gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
      cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));
  } else {
    ok = cv::findChessboardCornersSB(gray, pattern_size, corners, cv::CALIB_CB_NORMALIZE_IMAGE);
  }
  return ok;
}

static void write_q(const std::string & q_path, const Eigen::Quaterniond & q)
{
  std::ofstream q_file(q_path);
  Eigen::Vector4d xyzw = q.coeffs();
  // 输出顺序为 w x y z
  q_file << fmt::format("{} {} {} {}", xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  q_file.close();
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  auto output_folder = cli.get<std::string>("output-folder");
  auto camera_node = cli.get<std::string>("camera");
  bool no_gimbal = cli.get<bool>("no-gimbal");

  auto yaml = YAML::LoadFile(config_path);
  std::string pattern_type =
    yaml["pattern_type"] ? yaml["pattern_type"].as<std::string>() : "chessboard";
  int pattern_cols = yaml["pattern_cols"].as<int>();
  int pattern_rows = yaml["pattern_rows"].as<int>();
  cv::Size pattern_size(pattern_cols, pattern_rows);

  std::filesystem::create_directories(output_folder);

  tools::logger()->info(
    "[capture] config={}, camera={}, pattern={} ({}x{}), output={}, gimbal={}", config_path,
    camera_node.empty() ? "<root>" : camera_node, pattern_type, pattern_cols, pattern_rows,
    output_folder, !no_gimbal);

  std::unique_ptr<io::Gimbal> gimbal;
  if (!no_gimbal) {
    gimbal = std::make_unique<io::Gimbal>(config_path);
  }
  io::Camera camera(config_path, camera_node);

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  int count = 0;

  // 若目录中已有图片，从最大编号继续递增，避免覆盖
  while (std::filesystem::exists(fmt::format("{}/{}.jpg", output_folder, count + 1))) {
    count++;
  }
  if (count > 0) {
    tools::logger()->info("[capture] Resuming from image #{} in {}", count + 1, output_folder);
  }

  cv::namedWindow("Press s to save, q to quit", cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);

  while (true) {
    camera.read(img, timestamp);
    Eigen::Quaterniond q = gimbal ? gimbal->q(timestamp) : Eigen::Quaterniond::Identity();

    auto vis = img.clone();
    Eigen::Vector3d zyx = tools::eulers(q, 2, 1, 0) * 57.3;
    tools::draw_text(
      vis, fmt::format("Cam: {}  Saved: {}", camera_node, count), {30, 45}, {0, 255, 255}, 1.1, 2);
    if (gimbal) {
      tools::draw_text(
        vis, fmt::format("IMU YPR: {:+.1f}, {:+.1f}, {:+.1f} deg", zyx[0], zyx[1], zyx[2]),
        {30, 90}, {0, 200, 255}, 1.0, 2);
    }

    std::vector<cv::Point2f> corners;
    bool ok = detect_pattern(img, pattern_type, pattern_size, corners);
    cv::drawChessboardCorners(vis, pattern_size, corners, ok);
    tools::draw_text(
      vis, ok ? "BOARD OK - press [s] to save" : "Searching board...", {30, 135},
      ok ? cv::Scalar(60, 255, 60) : cv::Scalar(60, 60, 255), 1.0, 2);

    cv::resize(vis, vis, {}, 0.5, 0.5);
    cv::imshow("Press s to save, q to quit", vis);
    auto key = cv::waitKey(1);
    if (key == 'q' || key == 27) break;
    if (key != 's') continue;

    if (!ok) {
      tools::logger()->warn("[capture] Board NOT detected in current frame, skipped!");
      continue;
    }

    count++;
    auto img_path = fmt::format("{}/{}.jpg", output_folder, count);
    auto q_path = fmt::format("{}/{}.txt", output_folder, count);
    cv::imwrite(img_path, img);
    write_q(q_path, q);
    tools::logger()->info("[{}] Saved {} (+ q)", count, img_path);
  }

  return 0;
}
