#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <set>
#include <tuple>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace tools {
namespace fs = std::filesystem;
using MapPoint = pcl::PointXYZI;
using MapCloud = pcl::PointCloud<MapPoint>;
struct BlockInfo {
  int id = -1;
  double min_x=0,min_y=0,max_x=0,max_y=0;
  fs::path file;
};
struct Viewpoint {
  int id=-1, source_block=-1;
  double x=0,y=0,z=0,ground_z=0,confidence=0;
  std::vector<int> local_blocks;
};
struct SamplingOptions {
  double spacing=5.0;
  double lidar_height=0.5;
  double search_radius=0.75;
  double min_confidence=0.7;
  int min_ground_points=3;
  double scan_radius=60.0;
};
inline std::vector<std::string> SplitCSV(const std::string& line) {
  std::vector<std::string> v; std::stringstream s(line); std::string part;
  while(std::getline(s,part,','))v.push_back(part);
  return v;
}
inline std::map<std::string,std::size_t> Columns(const std::string& header) {
  std::map<std::string,std::size_t> result; auto cols=SplitCSV(header);
  for(std::size_t i=0;i<cols.size();++i)result[cols[i]]=i;
  return result;
}
inline std::string Field(const std::vector<std::string>& row,const std::map<std::string,std::size_t>& cols,const std::string& key) {
  auto it=cols.find(key);
  if(it==cols.end() || it->second>=row.size())throw std::runtime_error("CSV missing column: "+key);
  return row[it->second];
}
inline std::vector<BlockInfo> ReadBlocksIndex(const fs::path& index,const fs::path& blocks_dir) {
  std::ifstream in(index);if(!in)throw std::runtime_error("Cannot open "+index.string());
  std::string line;if(!std::getline(in,line))throw std::runtime_error("Empty blocks index");
  auto cols=Columns(line);std::vector<BlockInfo> blocks;
  while(std::getline(in,line)) {
    if(line.empty())continue;
    auto r=SplitCSV(line);BlockInfo b;
    b.id=std::stoi(Field(r,cols,"id"));
    b.min_x=std::stod(Field(r,cols,"min_x"));b.min_y=std::stod(Field(r,cols,"min_y"));
    b.max_x=std::stod(Field(r,cols,"max_x"));b.max_y=std::stod(Field(r,cols,"max_y"));
    b.file=blocks_dir/Field(r,cols,"pcd_file");
    if(!fs::exists(b.file))throw std::runtime_error("Missing map block: "+b.file.string());
    blocks.push_back(b);
  }
  if(blocks.empty())throw std::runtime_error("No blocks in index");
  return blocks;
}
inline bool CircleTouchesBlock(double x,double y,double radius,const BlockInfo& b) {
  const double nx=std::clamp(x,b.min_x,b.max_x),ny=std::clamp(y,b.min_y,b.max_y);
  const double dx=x-nx,dy=y-ny;
  return dx*dx+dy*dy<=radius*radius;
}
inline std::vector<int> NearbyBlockIds(double x,double y,double radius,const std::vector<BlockInfo>& blocks) {
  std::vector<int> ids;
  for(const auto& b:blocks)if(CircleTouchesBlock(x,y,radius,b))ids.push_back(b.id);
  return ids;
}
// For one viewpoint, load only intersecting blocks, crop to XY radius and remove
// exact duplicate XYZ/intensity records from overlapping PCD blocks.
// Returned cloud is suitable as the local-map INPUT to a subsequent sensor model,
// not a physically simulated MID360 scan.
inline MapCloud::Ptr LoadLocalMap(const Viewpoint& v,const std::vector<BlockInfo>& blocks,double radius) {
  if(!(radius>0))throw std::invalid_argument("scan radius must be > 0");
  MapCloud::Ptr out(new MapCloud);
  const double r2=radius*radius;
  // Duplicate map points in overlapping blocks have identical float32 fields.
  struct PointBits { std::uint32_t x,y,z,i;
    bool operator<(const PointBits& o) const {return std::tie(x,y,z,i)<std::tie(o.x,o.y,o.z,o.i);} };
  std::set<PointBits> seen;
  for(const auto& b:blocks) {
    if(!CircleTouchesBlock(v.x,v.y,radius,b))continue;
    MapCloud part;
    if(pcl::io::loadPCDFile(b.file.string(),part)<0)
      throw std::runtime_error("Cannot load block: "+b.file.string());
    for(const auto& p:part) {
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
      const double dx=p.x-v.x,dy=p.y-v.y;
      if(dx*dx+dy*dy>r2)continue;
      PointBits k;std::memcpy(&k.x,&p.x,4);std::memcpy(&k.y,&p.y,4);
      std::memcpy(&k.z,&p.z,4);std::memcpy(&k.i,&p.intensity,4);
      if(seen.insert(k).second)out->push_back(p);
    }
  }
  out->width=static_cast<std::uint32_t>(out->size());out->height=1;out->is_dense=false;
  return out;
}
struct Candidate { Viewpoint v; double xy_distance2=std::numeric_limits<double>::infinity(); };
// Iterate per-block DEMs and retain the closest reliable observed ground cell
// to each globally aligned 5m lattice point. This automatically deduplicates
// the 5m overlap between blocks without relying on local tile origins.
inline std::vector<Viewpoint> GenerateViewpoints(const fs::path& ground_dir,
    const std::vector<BlockInfo>& blocks,const SamplingOptions& opt) {
  if(!(opt.spacing>0 && opt.search_radius>0 && opt.scan_radius>0 && opt.lidar_height>=0))
    throw std::invalid_argument("Invalid spacing/search_radius/scan_radius/lidar_height");
  std::map<std::pair<std::int64_t,std::int64_t>,Candidate> candidates;
  std::size_t found=0;
  for(const auto& b:blocks) {
    const fs::path csv=ground_dir/b.file.stem()/"dem.csv";
    if(!fs::exists(csv))continue;
    ++found;
    std::ifstream in(csv);if(!in)throw std::runtime_error("Cannot open "+csv.string());
    std::string line;if(!std::getline(in,line))continue;
    const auto cols=Columns(line);
    while(std::getline(in,line)) {
      if(line.empty())continue;
      const auto r=SplitCSV(line);
      const auto elev=Field(r,cols,"elevation");if(elev.empty())continue;
      const double z=std::stod(elev),x=std::stod(Field(r,cols,"x")),y=std::stod(Field(r,cols,"y"));
      const double confidence=std::stod(Field(r,cols,"confidence"));
      const int count=std::stoi(Field(r,cols,"point_count"));
      if(!std::isfinite(z)||!std::isfinite(x)||!std::isfinite(y)||
         confidence<opt.min_confidence||count<opt.min_ground_points)continue;
      const std::int64_t ix=std::llround(x/opt.spacing),iy=std::llround(y/opt.spacing);
      const double gx=static_cast<double>(ix)*opt.spacing,gy=static_cast<double>(iy)*opt.spacing;
      const double dx=x-gx,dy=y-gy,d2=dx*dx+dy*dy;
      if(d2>opt.search_radius*opt.search_radius)continue;
      auto& c=candidates[{ix,iy}];
      if(d2<c.xy_distance2 || (d2==c.xy_distance2 && confidence>c.v.confidence)) {
        c.xy_distance2=d2;
        c.v.x=gx;c.v.y=gy;c.v.ground_z=z;c.v.z=z+opt.lidar_height;
        c.v.confidence=confidence;c.v.source_block=b.id;
      }
    }
  }
  if(!found)throw std::runtime_error("No dem.csv files found under "+ground_dir.string());
  std::vector<Viewpoint> result;result.reserve(candidates.size());
  for(auto& kv:candidates) {
    if(!std::isfinite(kv.second.xy_distance2))continue;
    auto v=std::move(kv.second.v);
    v.id=static_cast<int>(result.size());
    v.local_blocks=NearbyBlockIds(v.x,v.y,opt.scan_radius,blocks);
    if(!v.local_blocks.empty())result.push_back(std::move(v));
  }
  return result;
}
} // namespace tools
