#include "tools/ground_extractor.hpp"
#include <rclcpp/rclcpp.hpp>
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <vector>
#include <string>
#include <stdexcept>
#include <cmath>

namespace fs = std::filesystem;

template <typename Point>
static void SaveNonempty(const fs::path& file, const pcl::PointCloud<Point>& cloud) {
  if (cloud.empty()) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("ground_extractor"), "Skip empty PCD: " << file);
    return;
  }
  if (pcl::io::savePCDFileBinary(file.string(), cloud) != 0)
    throw std::runtime_error("Cannot write " + file.string());
}

template <typename Point>
static void ProcessCloud(const pcl::PCLPointCloud2& data, const fs::path& input, const fs::path& output,
                         const groundmap::Options& opt, double x0, double y0, double tile_size) {
  pcl::PointCloud<Point> cloud;
  pcl::fromPCLPointCloud2(data, cloud);
  if (cloud.empty()) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("ground_extractor"), "Skip empty input: " << input);
    return;
  }
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ground_extractor"), "Processing " << input << " points=" << cloud.size());
  auto result = tools::ExtractGround(cloud, opt, x0, y0, tile_size);
  const fs::path dir = output / input.stem();
  fs::create_directories(dir);
  SaveNonempty(dir / "ground.pcd", result.ground);
  SaveNonempty(dir / "non_ground.pcd", result.non_ground);
  SaveNonempty(dir / "ground_grid.pcd", *result.ground_grid);

  std::ofstream csv(dir / "dem.csv");
  if (!csv) throw std::runtime_error("Cannot create dem.csv in " + dir.string());
  csv << "ix,iy,x,y,elevation,confidence,seed,point_count,variance,low_quantile_10\n";
  csv << std::setprecision(12);
  const auto& dem = result.dem;
  for (int iy=0; iy<dem.height; ++iy) for (int ix=0; ix<dem.width; ++ix) {
    const auto& c=dem.cells[static_cast<std::size_t>(iy)*dem.width+ix];
    csv << ix << ',' << iy << ','
        << dem.x0+(ix+0.5)*dem.resolution << ','
        << dem.y0+(iy+0.5)*dem.resolution << ',';
    if (groundmap::valid(c.elevation)) csv << c.elevation;
    csv << ',' << c.confidence << ',' << int(c.seed) << ',' << c.count << ',' << c.variance() << ',';
    if (groundmap::valid(c.q10)) csv << c.q10;
    csv << '\n';
  }
  std::ofstream meta(dir / "summary.txt");
  meta << "source=" << input.string() << "\npoints=" << cloud.size()
       << "\nground=" << result.ground.size()
       << "\nnon_ground=" << result.non_ground.size()
       << "\nground_grid=" << result.ground_grid->size()
       << "\nresolution=" << opt.resolution << "\n";
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ground_extractor"), "Done " << input.filename() << " ground=" << result.ground.size()
                  << " non_ground=" << result.non_ground.size()
                  << " grid=" << result.ground_grid->size());
}

static void Process(const fs::path& input, const fs::path& output,
                    const groundmap::Options& opt, double x0, double y0, double tile_size) {
  pcl::PCLPointCloud2 cloud;
  if (pcl::io::loadPCDFile(input.string(), cloud) < 0)
    throw std::runtime_error("Cannot read " + input.string());
  const bool has_intensity = std::any_of(cloud.fields.begin(), cloud.fields.end(),
      [](const auto& field) { return field.name == "intensity"; });
  if (has_intensity)
    ProcessCloud<pcl::PointXYZI>(cloud, input, output, opt, x0, y0, tile_size);
  else
    ProcessCloud<pcl::PointXYZ>(cloud, input, output, opt, x0, y0, tile_size);
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::Node nh("ground_extractor");
  try {
    std::string input, output;
    input = nh.declare_parameter<std::string>("input", "");
    output = nh.declare_parameter<std::string>("output_dir", "");
    if (input.empty() || output.empty()) throw std::invalid_argument("input/output_dir required");
    groundmap::Options opt;
    opt.resolution = nh.declare_parameter<decltype(opt.resolution)>("resolution", opt.resolution);
    opt.min_points = nh.declare_parameter<decltype(opt.min_points)>("min_points", opt.min_points);
    opt.max_std = nh.declare_parameter<decltype(opt.max_std)>("max_std", opt.max_std);
    opt.slope = nh.declare_parameter<decltype(opt.slope)>("slope", opt.slope);
    opt.height_offset = nh.declare_parameter<decltype(opt.height_offset)>("height_offset", opt.height_offset);
    opt.obstacle_threshold = nh.declare_parameter<decltype(opt.obstacle_threshold)>("obstacle_threshold", opt.obstacle_threshold);
    opt.max_morph_radius = nh.declare_parameter<decltype(opt.max_morph_radius)>("max_morph_radius", opt.max_morph_radius);
    opt.interpolation_steps = nh.declare_parameter<decltype(opt.interpolation_steps)>("interpolation_steps", opt.interpolation_steps);
    opt.confidence_decay = nh.declare_parameter<decltype(opt.confidence_decay)>("confidence_decay", opt.confidence_decay);
    opt.min_confidence = nh.declare_parameter<decltype(opt.min_confidence)>("min_confidence", opt.min_confidence);
    opt.refinement_iterations = nh.declare_parameter<decltype(opt.refinement_iterations)>("refinement_iterations", opt.refinement_iterations);
    opt.max_interpolation_step = nh.declare_parameter<decltype(opt.max_interpolation_step)>("max_interpolation_step", opt.max_interpolation_step);
    double x0=std::numeric_limits<double>::quiet_NaN();
    double y0=x0, tile_size=x0;
    x0 = nh.declare_parameter<double>("tile_origin_x", x0);
    y0 = nh.declare_parameter<double>("tile_origin_y", y0);
    if (std::isnan(x0) != std::isnan(y0))
      throw std::invalid_argument("tile_origin_x and tile_origin_y must be provided together");
    tile_size = nh.declare_parameter<double>("tile_size", tile_size);
    fs::path in(input), out(output);
    if (!fs::exists(in)) throw std::runtime_error("Input not found: " + input);
    fs::create_directories(out);
    if (fs::is_directory(in)) {
      std::vector<fs::path> files;
      for (const auto& e : fs::directory_iterator(in))
        if (e.is_regular_file() && e.path().extension()==".pcd") files.push_back(e.path());
      std::sort(files.begin(), files.end());
      if (files.empty()) throw std::runtime_error("No .pcd files in " + input);
      for (const auto& p : files) Process(p,out,opt,x0,y0,tile_size);
    } else Process(in,out,opt,x0,y0,tile_size);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("ground_extractor"), "Ground extraction failed: " << e.what());
    return 1;
  }
  return 0;
}
