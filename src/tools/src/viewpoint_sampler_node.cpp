#include "tools/viewpoint_sampler.hpp"
#include <rclcpp/rclcpp.hpp>
#include <iomanip>
#include <sstream>

namespace fs=std::filesystem;
static void WriteOutputs(const fs::path& dir,const std::vector<tools::Viewpoint>& views,
                         const std::vector<tools::BlockInfo>& blocks,double radius,
                         bool export_local_maps,int max_local_maps) {
  fs::create_directories(dir);
  std::ofstream csv(dir/"viewpoints.csv"),manifest(dir/"local_map_manifest.csv");
  if(!csv||!manifest)throw std::runtime_error("Cannot create output CSV files");
  csv<<"id,x,y,z,yaw,source_block,ground_z,confidence\n";
  manifest<<"id,scan_radius_m,block_ids\n";
  csv<<std::setprecision(12);manifest<<std::setprecision(12);
  tools::MapCloud cloud;cloud.reserve(views.size());
  for(const auto& v:views) {
    csv<<v.id<<','<<v.x<<','<<v.y<<','<<v.z<<",0,"<<v.source_block<<','<<v.ground_z<<','<<v.confidence<<'\n';
    manifest<<v.id<<','<<radius<<',';
    for(std::size_t i=0;i<v.local_blocks.size();++i)
      manifest<<(i?";":"")<<v.local_blocks[i];
    manifest<<'\n';
    tools::MapPoint p{};p.x=v.x;p.y=v.y;p.z=v.z;p.intensity=v.confidence;cloud.push_back(p);
  }
  if(!cloud.empty() && pcl::io::savePCDFileBinary((dir/"viewpoints.pcd").string(),cloud)!=0)
    throw std::runtime_error("Failed to write viewpoints.pcd");
  if(export_local_maps) {
    const fs::path maps=dir/"local_maps";fs::create_directories(maps);
    const int limit=max_local_maps>0?std::min<int>(max_local_maps,views.size()):static_cast<int>(views.size());
    for(int i=0;i<limit;++i) {
      const auto& v=views[i];auto local=tools::LoadLocalMap(v,blocks,radius);
      if(local->empty()) {RCLCPP_WARN_STREAM(rclcpp::get_logger("viewpoint_sampler"), "Empty local map for viewpoint "<<v.id);continue;}
      std::ostringstream name;name<<"local_map_"<<std::setfill('0')<<std::setw(6)<<v.id<<".pcd";
      if(pcl::io::savePCDFileBinary((maps/name.str()).string(),*local)!=0)
        throw std::runtime_error("Cannot save local map "+name.str());
      RCLCPP_INFO_STREAM(rclcpp::get_logger("viewpoint_sampler"), "Export local map "<<v.id<<" points="<<local->size()<<" blocks="<<v.local_blocks.size());
    }
  }
}
int main(int argc,char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::Node nh("viewpoint_sampler");
  try {
    std::string ground_dir,blocks_index,blocks_dir,output_dir;
    ground_dir = nh.declare_parameter<std::string>("ground_dir", "");
    blocks_index = nh.declare_parameter<std::string>("blocks_index", "");
    blocks_dir = nh.declare_parameter<std::string>("blocks_dir", "");
    output_dir = nh.declare_parameter<std::string>("output_dir", "");
    if(ground_dir.empty()||blocks_index.empty()||blocks_dir.empty()||output_dir.empty())
      throw std::invalid_argument("ground_dir/blocks_index/blocks_dir/output_dir required");
    tools::SamplingOptions opt;
    opt.spacing = nh.declare_parameter<decltype(opt.spacing)>("sample_spacing", opt.spacing);
    opt.lidar_height = nh.declare_parameter<decltype(opt.lidar_height)>("lidar_height", opt.lidar_height);
    opt.search_radius = nh.declare_parameter<decltype(opt.search_radius)>("ground_search_radius", opt.search_radius);
    opt.min_confidence = nh.declare_parameter<decltype(opt.min_confidence)>("min_ground_confidence", opt.min_confidence);
    opt.min_ground_points = nh.declare_parameter<decltype(opt.min_ground_points)>("min_ground_points", opt.min_ground_points);
    opt.scan_radius = nh.declare_parameter<decltype(opt.scan_radius)>("scan_radius", opt.scan_radius);
    bool export_local_maps=false;int max_local_maps=0;
    export_local_maps = nh.declare_parameter<decltype(export_local_maps)>("export_local_maps", false);
    max_local_maps = nh.declare_parameter<decltype(max_local_maps)>("max_local_maps", 0);
    auto blocks=tools::ReadBlocksIndex(blocks_index,blocks_dir);
    auto views=tools::GenerateViewpoints(ground_dir,blocks,opt);
    WriteOutputs(output_dir,views,blocks,opt.scan_radius,export_local_maps,max_local_maps);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("viewpoint_sampler"), "DONE: "<<views.size()<<" viewpoints, output="<<output_dir);
    if(views.empty())RCLCPP_WARN(rclcpp::get_logger("viewpoint_sampler"), "No valid viewpoints. Check DEM point_count, confidence and search radius.");
    return 0;
  } catch(const std::exception& e) {RCLCPP_ERROR_STREAM(rclcpp::get_logger("viewpoint_sampler"), "Viewpoint sampling failed: "<<e.what());return 1;}
}
