#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>

#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"
#include "tools/opencv_compat.hpp"

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{camera         |                          | 可选：从指定节点读取内参（camera_left / camera_right）}"
  "{show           | false                    | 逐张弹窗预览识别结果 }"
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

Eigen::Quaterniond read_q(const std::string & q_path)
{
  std::ifstream q_file(q_path);
  double w, x, y, z;
  q_file >> w >> x >> y >> z;
  return {w, x, y, z};
}

void load(
  const std::string & input_folder, const std::string & config_path,
  const std::string & camera_node, bool show_gui, std::vector<double> & R_gimbal2imubody_data,
  std::vector<cv::Mat> & R_gimbal2world_list, std::vector<cv::Mat> & t_gimbal2world_list,
  std::vector<cv::Mat> & rvecs, std::vector<cv::Mat> & tvecs)
{
  auto yaml = YAML::LoadFile(config_path);
  std::string pattern_type =
    yaml["pattern_type"] ? yaml["pattern_type"].as<std::string>() : "chessboard";
  auto pattern_cols = yaml["pattern_cols"].as<int>();
  auto pattern_rows = yaml["pattern_rows"].as<int>();
  auto center_distance_mm = yaml["center_distance_mm"].as<double>();
  R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();

  YAML::Node cam = (!camera_node.empty() && yaml[camera_node]) ? yaml[camera_node] : yaml;
  auto camera_matrix_data =
    (cam["camera_matrix"] ? cam["camera_matrix"] : yaml["camera_matrix"]).as<std::vector<double>>();
  auto distort_coeffs_data =
    (cam["distort_coeffs"] ? cam["distort_coeffs"] : yaml["distort_coeffs"]).as<std::vector<double>>();

  cv::Size pattern_size(pattern_cols, pattern_rows);
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_gimbal2imubody(R_gimbal2imubody_data.data());
  cv::Matx33d camera_matrix(camera_matrix_data.data());
  cv::Mat distort_coeffs(distort_coeffs_data);

  for (int i = 1; true; i++) {
    auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    auto q_path = fmt::format("{}/{}.txt", input_folder, i);
    auto img = cv::imread(img_path);
    if (img.empty()) break;
    Eigen::Quaterniond q = read_q(q_path);

    Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
    Eigen::Matrix3d R_gimbal2world =
      R_gimbal2imubody.transpose() * R_imubody2imuabs * R_gimbal2imubody;
    Eigen::Vector3d ypr = tools::eulers(R_gimbal2world, 2, 1, 0) * 57.3;

    std::vector<cv::Point2f> centers_2d;
    auto success = detect_pattern(img, pattern_type, pattern_size, centers_2d);

    if (show_gui) {
      auto drawing = img.clone();
      tools::draw_text(drawing, fmt::format("yaw   {:.2f}", ypr[0]), {40, 40}, {0, 0, 255});
      tools::draw_text(drawing, fmt::format("pitch {:.2f}", ypr[1]), {40, 80}, {0, 0, 255});
      tools::draw_text(drawing, fmt::format("roll  {:.2f}", ypr[2]), {40, 120}, {0, 0, 255});
      cv::drawChessboardCorners(drawing, pattern_size, centers_2d, success);
      cv::resize(drawing, drawing, {}, 0.5, 0.5);
      cv::imshow("Press any to continue", drawing);
      cv::waitKey(0);
    }

    fmt::print("[{}] {} (ypr={:+.1f},{:+.1f},{:+.1f})\n", success ? "success" : "failure", img_path, ypr[0], ypr[1], ypr[2]);
    if (!success) continue;

    cv::Mat t_gimbal2world = (cv::Mat_<double>(3, 1) << 0, 0, 0);
    cv::Mat R_gimbal2world_cv;
    cv::eigen2cv(R_gimbal2world, R_gimbal2world_cv);
    cv::Mat rvec, tvec;
    auto centers_3d_ = centers_3d(pattern_size, static_cast<float>(center_distance_mm));
    cv::solvePnP(
      centers_3d_, centers_2d, camera_matrix, distort_coeffs, rvec, tvec, false, cv::SOLVEPNP_IPPE);

    R_gimbal2world_list.emplace_back(R_gimbal2world_cv);
    t_gimbal2world_list.emplace_back(t_gimbal2world);
    rvecs.emplace_back(rvec);
    tvecs.emplace_back(tvec);
  }
}

void print_yaml(
  const std::vector<double> & R_gimbal2imubody_data, const cv::Mat & R_camera2gimbal,
  const cv::Mat & t_camera2gimbal, const Eigen::Vector3d & ypr)
{
  YAML::Emitter result;
  std::vector<double> R_camera2gimbal_data(
    R_camera2gimbal.begin<double>(), R_camera2gimbal.end<double>());
  std::vector<double> t_camera2gimbal_data(
    t_camera2gimbal.begin<double>(), t_camera2gimbal.end<double>());

  result << YAML::BeginMap;
  result << YAML::Key << "R_gimbal2imubody";
  result << YAML::Value << YAML::Flow << R_gimbal2imubody_data;
  result << YAML::Newline;
  result << YAML::Newline;
  result << YAML::Comment(fmt::format(
    "相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", ypr[0], ypr[1], ypr[2]));
  result << YAML::Key << "R_camera2gimbal";
  result << YAML::Value << YAML::Flow << R_camera2gimbal_data;
  result << YAML::Key << "t_camera2gimbal";
  result << YAML::Value << YAML::Flow << t_camera2gimbal_data;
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
  auto camera_node = cli.get<std::string>("camera");
  bool show_gui = cli.get<bool>("show") && (std::getenv("DISPLAY") != nullptr);

  std::vector<double> R_gimbal2imubody_data;
  std::vector<cv::Mat> R_gimbal2world_list, t_gimbal2world_list;
  std::vector<cv::Mat> rvecs, tvecs;
  load(
    input_folder, config_path, camera_node, show_gui, R_gimbal2imubody_data, R_gimbal2world_list,
    t_gimbal2world_list, rvecs, tvecs);

  if (rvecs.size() < 5) {
    fmt::print("ERROR: 有效手眼标定图片仅 {} 张（建议 15~20 张不同云台姿态）\n", rvecs.size());
    return 1;
  }

  cv::Mat R_camera2gimbal, t_camera2gimbal;
  cv::calibrateHandEye(
    R_gimbal2world_list, t_gimbal2world_list, rvecs, tvecs, R_camera2gimbal, t_camera2gimbal,
    cv::CALIB_HAND_EYE_PARK);
  t_camera2gimbal /= 1e3;

  Eigen::Matrix3d R_camera2gimbal_eigen;
  cv::cv2eigen(R_camera2gimbal, R_camera2gimbal_eigen);
  Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  Eigen::Matrix3d R_camera2ideal = R_gimbal2ideal * R_camera2gimbal_eigen;
  Eigen::Vector3d ypr = tools::eulers(R_camera2ideal, 1, 0, 2) * 57.3;

  // 校验：用标定出的 R/t 把每帧标定板中心投影回世界系，看静止标定板在世界系的角度标准差（越小越准！）
  auto eval_scatter = [&](const char * label, const cv::Mat & R_c2g, const cv::Mat & t_c2g_m) {
    std::vector<double> yaws, pitches;
    for (size_t i = 0; i < rvecs.size(); ++i) {
      cv::Mat p_cam = tvecs[i] / 1e3; // m
      cv::Mat p_w = R_gimbal2world_list[i] * (R_c2g * p_cam + t_c2g_m);
      double x = p_w.at<double>(0), y = p_w.at<double>(1), z = p_w.at<double>(2);
      yaws.push_back(std::atan2(y, x) * 57.2957795);
      pitches.push_back(-std::atan2(z, std::hypot(x, y)) * 57.2957795);
    }
    auto stats = [](const std::vector<double> & v) {
      double m = 0, s2 = 0;
      for (double x : v) m += x;
      m /= v.size();
      for (double x : v) s2 += (x - m) * (x - m);
      return std::pair<double, double>{m, std::sqrt(s2 / v.size())};
    };
    auto [ym, ys] = stats(yaws);
    auto [pm, ps] = stats(pitches);
    fmt::print("  [World target scatter - {}] yaw={:+.2f}±{:.3f}deg, pitch={:+.2f}±{:.3f}deg\n",
               label, ym, ys, pm, ps);
  };
  eval_scatter("Tsai-Lenz", R_camera2gimbal, t_camera2gimbal);
  cv::Mat R_ideal = (cv::Mat_<double>(3, 3) << 0, 0, 1, -1, 0, 0, 0, -1, 0);
  cv::Mat t_zero = (cv::Mat_<double>(3, 1) << 0.10, 0.0, 0.08);
  eval_scatter("Ideal_R  ", R_ideal, t_zero);

  // 针对窄视场长焦镜头：同时用 PARK 和 DANIILIDIS 对比，并用世界系静止点最小二乘校验
  for (auto [mname, method] : std::vector<std::pair<const char*, cv::HandEyeCalibrationMethod>>{
         {"PARK", cv::CALIB_HAND_EYE_PARK},
         {"HORAUD", cv::CALIB_HAND_EYE_HORAUD},
         {"DANIILIDIS", cv::CALIB_HAND_EYE_DANIILIDIS}}) {
    cv::Mat Rm, tm;
    cv::calibrateHandEye(R_gimbal2world_list, t_gimbal2world_list, rvecs, tvecs, Rm, tm, method);
    tm /= 1e3;
    Eigen::Matrix3d Re;
    cv::cv2eigen(Rm, Re);
    Eigen::Vector3d ym = tools::eulers(R_gimbal2ideal * Re, 1, 0, 2) * 57.3;
    fmt::print("  [{}] ypr=({:+.2f},{:+.2f},{:+.2f})deg ", mname, ym[0], ym[1], ym[2]);
    eval_scatter(mname, Rm, tm);
  }

  print_yaml(R_gimbal2imubody_data, R_camera2gimbal, t_camera2gimbal, ypr);
}
