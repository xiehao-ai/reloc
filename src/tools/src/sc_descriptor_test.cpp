#include <cmath>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// Configure the include directory in CMake to point to your project's Scancontext.h.
#include "Scancontext.h"

namespace {
void Usage(const char* exe) {
  std::cerr << "Usage: " << exe
            << " <scan_context.bin> <query.pcd> <db_index> [pc_max_radius]\n"
            << "Example: " << exe
            << " /data/db/scan_context.bin /data/query.pcd 123 80.0\n";
}
}

int main(int argc, char** argv) {
  if (argc != 4 && argc != 5) {
    Usage(argv[0]);
    return 1;
  }

  try {
    const std::string db_path = argv[1];
    const std::string query_path = argv[2];
    const std::string index_arg = argv[3];
    std::size_t parsed = 0;
    const unsigned long long raw_index = std::stoull(index_arg, &parsed, 10);
    if (index_arg.empty() || index_arg[0] == '-' || parsed != index_arg.size()) {
      std::cerr << "Invalid non-negative database index: " << index_arg << '\n';
      return 2;
    }
    const std::size_t index = static_cast<std::size_t>(raw_index);
    if (static_cast<unsigned long long>(index) != raw_index) {
      std::cerr << "Database index out of range for size_t\n"; return 2;
    }

    SCManager sc;
    if (argc == 5) {
      const std::string radius_arg = argv[4];
      std::size_t end = 0;
      const double radius = std::stod(radius_arg, &end);
      if (end != radius_arg.size() || !std::isfinite(radius) || radius <= 0.0) {
        std::cerr << "Invalid pc_max_radius\n"; return 2;
      }
      sc.PC_MAX_RADIUS = radius;
    }

    if (!sc.LoadDatabase(db_path)) {
      std::cerr << "Failed to load Scan Context database: " << db_path << '\n';
      return 3;
    }
    const std::size_t count = sc.DatabaseSize();
    if (index >= count) {
      std::cerr << "Index " << index << " out of range [0, " << count << ")\n";
      return 4;
    }

    pcl::PointCloud<pcl::PointXYZI> query;
    if (pcl::io::loadPCDFile<pcl::PointXYZI>(query_path, query) < 0 || query.empty()) {
      std::cerr << "Failed to load non-empty PointXYZI query PCD: " << query_path << '\n';
      return 5;
    }

    // Required accessor: const Eigen::MatrixXd& GetScanContext(std::size_t index) const;
    const Eigen::MatrixXd& stored = sc.GetScanContext(index);
    Eigen::MatrixXd query_sc = sc.makeScancontext(query);
    if (stored.rows() != query_sc.rows() || stored.cols() != query_sc.cols()) {
      std::cerr << "Descriptor shape mismatch: database " << stored.rows() << 'x'
                << stored.cols() << ", query " << query_sc.rows() << 'x'
                << query_sc.cols() << '\n';
      return 6;
    }
    if (!stored.allFinite() || !query_sc.allFinite()) {
      std::cerr << "Non-finite values in descriptors\n"; return 7;
    }

    // The original API takes mutable MatrixXd&, so use local copies.
    Eigen::MatrixXd stored_copy = stored;
    auto result = sc.distanceBtnScanContext(query_sc, stored_copy);
    const double distance = result.first;
    const int shift = result.second;
    if (!std::isfinite(distance)) {
      std::cerr << "Distance is non-finite (possibly no overlapping nonzero sectors)\n";
      return 8;
    }
    const double similarity = 1.0 - distance;
    const double shift_deg = 360.0 * shift / static_cast<double>(query_sc.cols());

    std::cout << std::fixed << std::setprecision(8)
              << "database_path: " << db_path << '\n'
              << "database_size: " << count << '\n'
              << "database_index: " << index << '\n'
              << "query_path: " << query_path << '\n'
              << "query_points: " << query.size() << '\n'
              << "descriptor_shape: " << query_sc.rows() << " x " << query_sc.cols() << '\n'
              << "sc_distance: " << distance << '\n'
              << "sc_similarity_1_minus_distance: " << similarity << '\n'
              << "best_sector_shift: " << shift << '\n'
              << "best_sector_shift_deg: " << shift_deg << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 9;
  }
}
