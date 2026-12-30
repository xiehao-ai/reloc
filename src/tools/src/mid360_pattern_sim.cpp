#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include <chrono>
#include <iomanip>
#include <omp.h>


using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
struct Ray { Eigen::Vector3d dir; double time; };
struct Key { int x,y,z; bool operator==(const Key& b) const { return x==b.x && y==b.y && z==b.z; } };
struct Hash { size_t operator()(const Key& k) const { uint64_t a=static_cast<uint32_t>(k.x)*73856093ull; uint64_t b=static_cast<uint32_t>(k.y)*19349663ull; uint64_t c=static_cast<uint32_t>(k.z)*83492791ull; return static_cast<size_t>(a^b^c); } };
struct Options {
 std::string map, csv, output="mid360_sim.pcd", pose_file="";
 double x=0,y=0,z=0,roll=0,pitch=0,yaw=0,min_range=0.1,max_range=80,voxel=0.15,duration=0.1,point_rate=200000;
 size_t start_index=0; int stride=1; bool sensor_frame=true;
};
static void Help(){ std::cout << "mid360_pattern_sim --map map.pcd --csv mid360.csv --output scan.pcd --x 0 --y 0 --z 0 [--roll DEG --pitch DEG --yaw DEG --duration SEC --point-rate HZ --voxel M --min-range M --max-range M --start-index N --stride N --frame sensor|map]\n"; }



static bool Parse(int argc, char** argv, Options& o)
{
    for (int i = 1; i < argc; ++i)
    {
        std::string k = argv[i];

        // 1. 跳过 roslaunch 自动附加的 ROS 参数
        // 例如：
        // __name:=mid360_sim
        // __log:=/home/xxx/mid360_sim.log
        // __ns:=/xxx
        // _private_param:=value
        // /topic1:=/topic2
        if (k.find(":=") != std::string::npos)
        {
            continue;
        }

        // 2. 帮助信息
        if (k == "--help" || k == "-h")
        {
            Help();
            return false;
        }

        // 3. 检查参数格式
        if (k.rfind("--", 0) != 0)
        {
            std::cerr << "Unknown argument: " << k << "\n";
            return false;
        }

        // 4. 检查参数值是否存在
        if (i + 1 >= argc)
        {
            std::cerr << "Missing value for " << k << "\n";
            return false;
        }

        std::string v = argv[++i];

        try
        {
            if      (k == "--map")         o.map = v;
            else if (k == "--csv")         o.csv = v;
            else if (k == "--output")      o.output = v;
            else if (k == "--x")           o.x = std::stod(v);
            else if (k == "--y")           o.y = std::stod(v);
            else if (k == "--z")           o.z = std::stod(v);
            else if (k == "--roll")        o.roll = std::stod(v);
            else if (k == "--pitch")       o.pitch = std::stod(v);
            else if (k == "--yaw")         o.yaw = std::stod(v);
            else if (k == "--duration")    o.duration = std::stod(v);
            else if (k == "--point-rate")  o.point_rate = std::stod(v);
            else if (k == "--voxel")       o.voxel = std::stod(v);
            else if (k == "--min-range")   o.min_range = std::stod(v);
            else if (k == "--max-range")   o.max_range = std::stod(v);
            else if (k == "--start-index") o.start_index = std::stoull(v);
            else if (k == "--stride")      o.stride = std::stoi(v);
            else if (k == "--frame")
            {
                if (v != "sensor" && v != "map")
                {
                    std::cerr << "Invalid frame: " << v
                              << ", expected sensor or map\n";
                    return false;
                }
                o.sensor_frame = (v == "sensor");
            }
            else
            {
                std::cerr << "Unknown option: " << k << "\n";
                return false;
            }
        }
        catch (const std::exception& e)
        {
            std::cerr << "Invalid value for " << k
                      << ": " << e.what() << "\n";
            return false;
        }
    }

    // 5. 参数合法性检查
    if (o.map.empty() || o.csv.empty())
    {
        std::cerr << "Missing --map or --csv\n";
        return false;
    }

    if (o.voxel <= 0 ||
        o.duration <= 0 ||
        o.point_rate <= 0 ||
        o.stride <= 0 ||
        o.min_range < 0 ||
        o.max_range <= o.min_range)
    {
        std::cerr << "Invalid simulation parameters\n";
        return false;
    }

    return true;
}


static std::vector<Ray> ReadPattern(const std::string&path){
 std::ifstream in(path); if(!in)throw std::runtime_error("Cannot open CSV: "+path);
 std::vector<Ray> rays; std::string line; constexpr double rad=3.14159265358979323846/180.0;
 while(std::getline(in,line)){
  if(line.empty()||line[0]=='#')continue;
  std::replace(line.begin(),line.end(),',',' '); std::istringstream ss(line);
  double t,az,zen; if(!(ss>>t>>az>>zen))continue; // header
  // Original Livox plugin: zenith_rotation = CSV_zenith - 90 deg;
  // Rz(azimuth)*Ry(zenith_rotation)*unit_x.
  double a=az*rad, b=(zen-90.0)*rad;
  Eigen::Vector3d d(std::cos(a)*std::cos(b),std::sin(a)*std::cos(b),-std::sin(b));
  rays.push_back({d.normalized(),t});
 }
 if(rays.empty())throw std::runtime_error("No valid rays in CSV");
 return rays;
}
class VoxelMap {
 double s_; std::unordered_map<Key,std::vector<int>,Hash> cells_; const Cloud& cloud_;
 Key key(const Eigen::Vector3d&p) const {return {int(std::floor(p.x()/s_)),int(std::floor(p.y()/s_)),int(std::floor(p.z()/s_))};}
public:
 VoxelMap(const Cloud&c,double s):s_(s),cloud_(c){cells_.reserve(c.size()/3);for(size_t i=0;i<c.size();++i){const auto&p=c[i];if(pcl::isFinite(p))cells_[key(Eigen::Vector3d(p.x,p.y,p.z))].push_back(int(i));}}
 bool cast(const Eigen::Vector3d&o,const Eigen::Vector3d&d,double minr,double maxr,Point&hit) const {
  // 3D Amanatides-Woo voxel traversal, exact voxel ordering.
  Eigen::Vector3d start=o+d*minr; Key k=key(start);
  int step[3]; double tmax[3],tdelta[3];
  const double p[3]={start.x(),start.y(),start.z()},v[3]={d.x(),d.y(),d.z()};int cell[3]={k.x,k.y,k.z};
  for(int j=0;j<3;++j){ if(std::abs(v[j])<1e-12){step[j]=0;tmax[j]=tdelta[j]=std::numeric_limits<double>::infinity();}else{step[j]=v[j]>0?1:-1;double boundary=(cell[j]+(step[j]>0?1:0))*s_;tmax[j]=(boundary-p[j])/v[j];tdelta[j]=s_/std::abs(v[j]);}}
  double t=0,limit=maxr-minr;const double max_dist_to_ray=s_*0.8660254038; // approximate occupied-voxel hit tolerance
  while(t<=limit){
   auto it=cells_.find(k);
   if(it!=cells_.end()){
    double best=std::numeric_limits<double>::infinity();int idx=-1;
    for(int n:it->second){const auto&q=cloud_[n];Eigen::Vector3d vq(q.x-o.x(),q.y-o.y(),q.z-o.z());double along=vq.dot(d);if(along<minr||along>maxr)continue;double lateral=(vq-along*d).norm();if(lateral<best){best=lateral;idx=n;}}
    if(idx>=0&&best<=max_dist_to_ray){hit=cloud_[idx];return true;}
   }
   int j=0;if(tmax[1]<tmax[j])j=1;if(tmax[2]<tmax[j])j=2;
   t=tmax[j];if(!std::isfinite(t))break;
   cell[j]+=step[j];tmax[j]+=tdelta[j];k={cell[0],cell[1],cell[2]};
  }
  return false;
 }
};


int main(int argc, char** argv)
{
    Options opt;
    if (!Parse(argc, argv, opt))
    {
        Help();
        return 2;
    }

    using Clock = std::chrono::steady_clock;

    auto elapsed_ms = [](Clock::time_point start,
                         Clock::time_point end) -> double
    {
        return std::chrono::duration<double, std::milli>(
            end - start).count();
    };

    const auto t_total_start = Clock::now();

    try
    {
        // 1. 加载地图
        const auto t0 = Clock::now();

        Cloud map;
        if (pcl::io::loadPCDFile<Point>(opt.map, map) < 0)
            throw std::runtime_error("Cannot load map PCD");

        const auto t1 = Clock::now();

        // 2. 读取 MID360 CSV
        auto rays = ReadPattern(opt.csv);

        const auto t2 = Clock::now();

        // 3. 构建体素索引
        VoxelMap vox(map, opt.voxel);

        const auto t3 = Clock::now();

        // 4. 初始化扫描姿态
        constexpr double rad =
            3.14159265358979323846 / 180.0;

        Eigen::Matrix3d R =
            (Eigen::AngleAxisd(
                opt.yaw * rad, Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(
                opt.pitch * rad, Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(
                opt.roll * rad, Eigen::Vector3d::UnitX()))
                .toRotationMatrix();

        Eigen::Vector3d origin(opt.x, opt.y, opt.z);

        size_t count = static_cast<size_t>(
            std::llround(opt.duration * opt.point_rate));

                
        const size_t emitted_rays =
            (count + static_cast<size_t>(opt.stride) - 1) /
            static_cast<size_t>(opt.stride);

        // 每条射线都有独立的结果槽位
        std::vector<Point> results(emitted_rays);

        // 0 表示未命中，1 表示命中
        std::vector<uint8_t> valid(emitted_rays, 0);

        // 限制 OpenMP 线程数，可按需调整
        const int num_threads = omp_get_max_threads();

        std::cout << "OpenMP threads: "
                << num_threads << std::endl;

        // 开始计时
        const auto t_scan_start = Clock::now();

        // 并行投射，每个线程处理不同的射线
        #pragma omp parallel for schedule(static)
        for (std::int64_t j = 0;
            j < static_cast<std::int64_t>(emitted_rays);
            ++j)
        {
            const size_t i =
                static_cast<size_t>(j) *
                static_cast<size_t>(opt.stride);

            const auto& ray =
                rays[(opt.start_index + i) % rays.size()];

            const Eigen::Vector3d world_dir = R * ray.dir;

            Point p;

            // vox 只读访问，线程之间没有写入冲突
            if (!vox.cast(origin,
                        world_dir,
                        opt.min_range,
                        opt.max_range,
                        p))
            {
                continue;
            }

            Eigen::Vector3d pos(p.x, p.y, p.z);

            if (opt.sensor_frame)
            {
                pos = R.transpose() * (pos - origin);
            }

            Point q;
            q.x = static_cast<float>(pos.x());
            q.y = static_cast<float>(pos.y());
            q.z = static_cast<float>(pos.z());
            q.intensity = p.intensity;

            results[static_cast<size_t>(j)] = q;
            valid[static_cast<size_t>(j)] = 1;
        }

        // 并行扫描完成后，单线程按原始顺序收集命中点
        Cloud out;
        out.reserve(emitted_rays);

        size_t hits = 0;

        for (size_t j = 0; j < emitted_rays; ++j)
        {
            if (!valid[j])
                continue;

            out.push_back(results[j]);
            ++hits;
        }


        const auto t_scan_end = Clock::now();

        // 6. 保存点云
        out.width = static_cast<uint32_t>(out.size());
        out.height = 1;
        out.is_dense = true;

        const auto t_save_start = Clock::now();

        if (pcl::io::savePCDFileBinary(opt.output, out) < 0)
            throw std::runtime_error("Cannot save PCD");

        const auto t_total_end = Clock::now();

        // 7. 统计
        // const size_t emitted_rays =
        //     (count + opt.stride - 1) / opt.stride;

        const double load_ms = elapsed_ms(t0, t1);
        const double csv_ms = elapsed_ms(t1, t2);
        const double voxel_ms = elapsed_ms(t2, t3);
        const double scan_ms =
            elapsed_ms(t_scan_start, t_scan_end);
        const double save_ms =
            elapsed_ms(t_save_start, t_total_end);
        const double total_ms =
            elapsed_ms(t_total_start, t_total_end);

        const double hit_rate = emitted_rays > 0
            ? 100.0 * double(hits) / double(emitted_rays)
            : 0.0;

        const double rays_per_sec = scan_ms > 0
            ? double(emitted_rays) * 1000.0 / scan_ms
            : 0.0;

        std::cout << std::fixed << std::setprecision(3);

        std::cout << "\n========== MID360 Simulation ==========\n";
        std::cout << "Map points       : " << map.size() << "\n";
        std::cout << "Pattern rows     : " << rays.size() << "\n";
        std::cout << "Emitted rays     : " << emitted_rays << "\n";
        std::cout << "Hits             : " << hits << "\n";
        std::cout << "Hit rate         : " << hit_rate << " %\n";
        std::cout << "Ray throughput   : " << rays_per_sec
                  << " rays/s\n";

        std::cout << "\n---------- Timing ----------\n";
        std::cout << "Load map         : " << load_ms << " ms\n";
        std::cout << "Read CSV         : " << csv_ms << " ms\n";
        std::cout << "Build voxel map  : " << voxel_ms << " ms\n";
        std::cout << "Ray casting      : " << scan_ms << " ms\n";
        std::cout << "Save PCD         : " << save_ms << " ms\n";
        std::cout << "Total            : " << total_ms << " ms\n";
        std::cout << "----------------------------------------\n";
        std::cout << "Output           : " << opt.output << "\n";
        std::cout << "========================================\n";

        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "ERROR: " << e.what() << "\n";
        return 1;
    }
}

