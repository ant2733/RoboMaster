#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <fstream>
#include <opencv2/opencv.hpp>

#include "tools/img_tools.hpp"
#include "tools/opencv_compat.hpp"

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{show           | false                    | 逐张弹窗预览识别结果 }"
  "{tele           | false                    | 长焦模式：固定切向畸变为 0（防止窄视场 cy/p1 耦合发散）}"
  "{@input-folder  | assets/img_with_q        | 输入文件夹路径   }";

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

std::vector<cv::Point3f> centers_3d(const cv::Size & pattern_size, const float center_distance)
{
  std::vector<cv::Point3f> centers_3d;
  for (int i = 0; i < pattern_size.height; i++)
    for (int j = 0; j < pattern_size.width; j++)
      centers_3d.push_back({j * center_distance, i * center_distance, 0});
  return centers_3d;
}

void load(
  const std::string & input_folder, const std::string & config_path, bool show_gui,
  cv::Size & img_size, std::vector<std::vector<cv::Point3f>> & obj_points,
  std::vector<std::vector<cv::Point2f>> & img_points, std::vector<std::string> & valid_paths)
{
  auto yaml = YAML::LoadFile(config_path);
  std::string pattern_type =
    yaml["pattern_type"] ? yaml["pattern_type"].as<std::string>() : "chessboard";
  auto pattern_cols = yaml["pattern_cols"].as<int>();
  auto pattern_rows = yaml["pattern_rows"].as<int>();
  auto center_distance_mm = yaml["center_distance_mm"].as<double>();
  cv::Size pattern_size(pattern_cols, pattern_rows);

  fmt::print(
    "Loading from {} (pattern={} {}x{}, grid={}mm)\n", input_folder, pattern_type, pattern_cols,
    pattern_rows, center_distance_mm);

  int total_imgs = 0;
  for (int i = 1; true; i++) {
    std::ifstream f(fmt::format("{}/{}.jpg", input_folder, i));
    if (!f.good()) break;
    total_imgs = i;
  }
  int step = (total_imgs > 35) ? (total_imgs / 30) : 1;
  if (step > 1) {
    fmt::print("Found {} images, evenly sampling every {} frame(s) (~{} images) for fast calibration\n",
               total_imgs, step, (total_imgs + step - 1) / step);
  }
  for (int i = 1; i <= total_imgs; i += step) {
    auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    auto img = cv::imread(img_path);
    if (img.empty()) continue;

    img_size = img.size();
    std::vector<cv::Point2f> centers_2d;
    auto success = detect_pattern(img, pattern_type, pattern_size, centers_2d);

    if (show_gui) {
      auto drawing = img.clone();
      cv::drawChessboardCorners(drawing, pattern_size, centers_2d, success);
      cv::resize(drawing, drawing, {}, 0.5, 0.5);
      cv::imshow("Press any to continue", drawing);
      cv::waitKey(0);
    }

    fmt::print("[{}] {}\n", success ? "success" : "failure", img_path);
    if (!success) continue;

    img_points.emplace_back(centers_2d);
    obj_points.emplace_back(centers_3d(pattern_size, static_cast<float>(center_distance_mm)));
    valid_paths.emplace_back(img_path);
  }
}

void print_yaml(const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs, double error)
{
  YAML::Emitter result;
  std::vector<double> camera_matrix_data(
    camera_matrix.begin<double>(), camera_matrix.end<double>());
  std::vector<double> distort_coeffs_data(
    distort_coeffs.begin<double>(), distort_coeffs.end<double>());

  result << YAML::BeginMap;
  result << YAML::Comment(fmt::format("重投影误差: {:.4f}px", error));
  result << YAML::Key << "camera_matrix";
  result << YAML::Value << YAML::Flow << camera_matrix_data;
  result << YAML::Key << "distort_coeffs";
  result << YAML::Value << YAML::Flow << distort_coeffs_data;
  result << YAML::Newline;
  result << YAML::EndMap;

  fmt::print("\n{}\n", result.c_str());
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_folder = cli.get<std::string>(0);
  auto config_path = cli.get<std::string>("config-path");
  bool show_gui = cli.get<bool>("show") && (std::getenv("DISPLAY") != nullptr);
  bool tele_mode = cli.get<bool>("tele");

  cv::Size img_size;
  std::vector<std::vector<cv::Point3f>> obj_points;
  std::vector<std::vector<cv::Point2f>> img_points;
  std::vector<std::string> valid_paths;
  load(input_folder, config_path, show_gui, img_size, obj_points, img_points, valid_paths);

  if (obj_points.size() < 5) {
    fmt::print("ERROR: 有效图片仅 {} 张（建议至少 15 张不同角度/位置的标定板照片）\n", obj_points.size());
    return 1;
  }

  cv::Mat camera_matrix, distort_coeffs;
  std::vector<cv::Mat> rvecs, tvecs;
  auto criteria = cv::TermCriteria(
    cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 50, 1e-6);
  int flags = cv::CALIB_FIX_K3;
  if (tele_mode) flags |= cv::CALIB_ZERO_TANGENT_DIST | cv::CALIB_FIX_PRINCIPAL_POINT;
  cv::calibrateCamera(
    obj_points, img_points, img_size, camera_matrix, distort_coeffs, rvecs, tvecs, flags,
    criteria);

  double error_sum = 0;
  size_t total_points = 0;
  for (size_t i = 0; i < obj_points.size(); i++) {
    std::vector<cv::Point2f> reprojected_points;
    cv::projectPoints(
      obj_points[i], rvecs[i], tvecs[i], camera_matrix, distort_coeffs, reprojected_points);

    double img_err = 0.0;
    for (size_t j = 0; j < reprojected_points.size(); j++)
      img_err += cv::norm(img_points[i][j] - reprojected_points[j]);
    error_sum += img_err;
    total_points += reprojected_points.size();
    fmt::print("  {} -> mean err = {:.3f} px\n", valid_paths[i], img_err / reprojected_points.size());
  }
  auto error = error_sum / total_points;

  fmt::print("\nValid images: {}, Mean reprojection error: {:.4f} px\n", obj_points.size(), error);
  print_yaml(camera_matrix, distort_coeffs, error);
}
