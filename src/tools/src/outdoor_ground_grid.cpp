#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <list>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
namespace fs = std::filesystem;
struct Point { float x,y,z,intensity; };
static_assert(sizeof(Point)==16);
struct Header {
  std::uint64_t points = 0;
  std::streamoff data_offset = 0;
  std::size_t point_stride = 0;
  std::array<std::size_t, 4> offsets{};
};
struct Key { std::int64_t x,y; bool operator<(const Key& b)const {return y==b.y?x<b.x:y<b.y;} bool operator==(const Key& b)const{return x==b.x&&y==b.y;} };
struct KeyHash { std::size_t operator()(const Key& k)const {auto a=std::hash<std::int64_t>{}(k.x);auto b=std::hash<std::int64_t>{}(k.y);return a^(b+0x9e3779b97f4a7c15ULL+(a<<6)+(a>>2));} };
static std::uint64_t parseUnsigned(const std::string& value, const char* field) {
  std::uint64_t result = 0;
  const char* end = value.data() + value.size();
  const auto parsed = std::from_chars(value.data(), end, result);
  if (parsed.ec != std::errc{} || parsed.ptr != end)
    throw std::runtime_error(std::string("Invalid PCD ") + field + ": " + value);
  return result;
}

static Header readHeader(const fs::path& path, bool has_intensity) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("Cannot open " + path.string());
  std::map<std::string, std::vector<std::string>> fields;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream row(line);
    std::string key;
    if (!(row >> key) || key.front() == '#') continue;
    fields[key].assign(std::istream_iterator<std::string>(row), {});
    if (key == "DATA") break;
  }
  const auto& data = fields["DATA"];
  if (data.size() != 1 || data.front() != "binary")
    throw std::runtime_error("Only DATA binary PCD is supported");
  const auto& names = fields["FIELDS"];
  const auto& sizes = fields["SIZE"];
  const auto& types = fields["TYPE"];
  const bool has_count = fields.count("COUNT") != 0;
  const auto& counts = fields["COUNT"];
  if (names.empty() || sizes.size() != names.size() || types.size() != names.size() ||
      (has_count && counts.size() != names.size()))
    throw std::runtime_error("Invalid PCD FIELDS/SIZE/TYPE/COUNT layout");

  Header header;
  std::vector<std::size_t> offsets;
  offsets.reserve(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    const auto size = parseUnsigned(sizes[i], "SIZE");
    const auto count = counts.empty() ? 1 : parseUnsigned(counts[i], "COUNT");
    if (size == 0 || count == 0 ||
        count > (std::numeric_limits<std::size_t>::max() - header.point_stride) / size)
      throw std::runtime_error("Invalid PCD point stride");
    offsets.push_back(header.point_stride);
    header.point_stride += size * count;
  }

  const std::array<const char*, 4> required{"x", "y", "z", "intensity"};
  const std::size_t required_count = has_intensity ? required.size() : required.size() - 1;
  for (std::size_t i = 0; i < required_count; ++i) {
    const auto field = std::find(names.begin(), names.end(), required[i]);
    if (field == names.end()) {
      throw std::runtime_error(std::string("Missing PCD field: ") + required[i] +
                               " (has_intensity=" + (has_intensity ? "true" : "false") + ")");
    }
    const auto idx = std::distance(names.begin(), field);
    if (sizes[idx] != "4" || types[idx] != "F" || (!counts.empty() && counts[idx] != "1"))
      throw std::runtime_error(std::string("Expected a scalar float32 PCD field: ") + required[i]);
    header.offsets[i] = offsets[idx];
  }

  const auto& points = fields["POINTS"];
  if (points.size() != 1) throw std::runtime_error("Missing or invalid PCD POINTS");
  header.points = parseUnsigned(points.front(), "POINTS");
  header.data_offset = in.tellg();
  if (header.data_offset < 0) throw std::runtime_error("Invalid PCD DATA offset");
  in.seekg(0, std::ios::end);
  const auto end = in.tellg();
  if (end < header.data_offset ||
      header.points > static_cast<std::uint64_t>(end - header.data_offset) / header.point_stride)
    throw std::runtime_error("Truncated PCD data");
  return header;
}

template<class F>
static void scan(const fs::path& path, const Header& header, std::size_t batch,
                 bool has_intensity, F&& callback) {
  std::ifstream in(path, std::ios::binary);
  if (!in.seekg(header.data_offset)) throw std::runtime_error("Cannot seek in " + path.string());
  batch = std::min<std::uint64_t>(batch, header.points);
  std::vector<char> buffer(batch * header.point_stride);
  for (std::uint64_t done = 0; done < header.points;) {
    const auto count = std::min<std::uint64_t>(batch, header.points - done);
    const auto bytes = static_cast<std::streamsize>(count * header.point_stride);
    if (!in.read(buffer.data(), bytes)) throw std::runtime_error("Truncated PCD data");
    for (std::size_t i = 0; i < count; ++i) {
      const char* record = buffer.data() + i * header.point_stride;
      Point point{};
      std::memcpy(&point.x, record + header.offsets[0], sizeof(float));
      std::memcpy(&point.y, record + header.offsets[1], sizeof(float));
      std::memcpy(&point.z, record + header.offsets[2], sizeof(float));
      if (has_intensity) std::memcpy(&point.intensity, record + header.offsets[3], sizeof(float));
      callback(point);
    }
    done += count;
  }
}
static std::string filename(std::size_t id,const char* ext){std::ostringstream s;s<<"block_"<<std::setfill('0')<<std::setw(6)<<id<<ext;return s.str();}
static void writeHeader(std::ostream& out, std::uint64_t points, bool has_intensity) {
  out << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
      << "FIELDS x y z" << (has_intensity ? " intensity" : "") << '\n'
      << "SIZE 4 4 4" << (has_intensity ? " 4" : "") << '\n'
      << "TYPE F F F" << (has_intensity ? " F" : "") << '\n'
      << "COUNT 1 1 1" << (has_intensity ? " 1" : "") << '\n'
      << "WIDTH " << points << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
      << points << "\nDATA binary\n";
}
class WriterCache {
 struct Entry {std::ofstream out;std::list<std::size_t>::iterator pos;};
 fs::path dir_;std::size_t cap_;std::list<std::size_t> lru_;std::unordered_map<std::size_t,Entry> active_;
public:
 WriterCache(fs::path dir,std::size_t cap):dir_(std::move(dir)),cap_(std::max<std::size_t>(1,cap)){}
  void append(std::size_t id,const Point& p, std::size_t point_size){
  auto it=active_.find(id);
  if(it==active_.end()){
   if(active_.size()>=cap_){auto old=lru_.back();lru_.pop_back();auto oi=active_.find(old);oi->second.out.close();if(!oi->second.out)throw std::runtime_error("Write failure closing temporary block");active_.erase(oi);}
   lru_.push_front(id);Entry e;e.pos=lru_.begin();e.out.open(dir_/filename(id,".bin"),std::ios::binary|std::ios::app);
   if(!e.out)throw std::runtime_error("Cannot open temporary block");it=active_.emplace(id,std::move(e)).first;
  }else{lru_.erase(it->second.pos);lru_.push_front(id);it->second.pos=lru_.begin();}
  it->second.out.write(reinterpret_cast<const char*>(&p),point_size);if(!it->second.out)throw std::runtime_error("Temporary block write failed");
 }
 void close(){for(auto& kv:active_){kv.second.out.close();if(!kv.second.out)throw std::runtime_error("Temporary block close failed");}active_.clear();lru_.clear();}
};
int main(int argc,char** argv){
 rclcpp::init(argc, argv);
  rclcpp::Node nh("outdoor_map_sampler");
 try{
  std::string input,output;input = nh.declare_parameter<std::string>("input_pcd", "");output = nh.declare_parameter<std::string>("output_dir", "");
  double size=100.0,overlap=5.0;int batch=1000000,max_open=32;
  size = nh.declare_parameter<decltype(size)>("block_size", size);overlap = nh.declare_parameter<decltype(overlap)>("overlap", overlap);batch = nh.declare_parameter<int>("batch_points", batch);max_open = nh.declare_parameter<int>("max_open_files", max_open);
  bool has_intensity = true;
  has_intensity = nh.declare_parameter<decltype(has_intensity)>("has_intensity", has_intensity);
  if(input.empty()||output.empty()||size<=0||overlap<0||overlap>=size||batch<=0||max_open<=0)throw std::runtime_error("Invalid parameters");
  const auto header = readHeader(input, has_intensity);
  const std::size_t point_size = (has_intensity ? 4 : 3) * sizeof(float);
  const double stride = size - overlap;
  const fs::path root(output), blocks = root / "blocks", tmp_root = root / "_tmp_blocks";
  const fs::path tmp = tmp_root / "data";
  const fs::path index = root / "blocks_index.csv";
  if (fs::exists(root)) {
    for (const auto& entry : fs::directory_iterator(root)) {
      const auto& path = entry.path();
      if ((path.filename() != blocks.filename() && path.filename() != tmp_root.filename()) ||
          !fs::is_directory(entry.symlink_status()) || !fs::is_empty(path))
        throw std::runtime_error("Output directory contains existing files: " + output);
    }
  }
  double minx=std::numeric_limits<double>::infinity(),miny=minx,maxx=-minx,maxy=-minx;std::uint64_t finite=0;
  RCLCPP_INFO_STREAM(rclcpp::get_logger("outdoor_map_sampler"), "Pass 1/3: bounds: "<<input);
  scan(input,header,batch,has_intensity,[&](const Point& p){if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return;
   minx=std::min(minx,double(p.x));miny=std::min(miny,double(p.y));maxx=std::max(maxx,double(p.x));maxy=std::max(maxy,double(p.y));++finite;});
  if(!finite)throw std::runtime_error("No finite XYZ points");
  // Fixed 50m windows with 45m stride: adjacent windows overlap exactly 5m.
  // For any coordinate, candidate window starts at floor((v-origin)/stride) and previous window.
  auto memberships=[&](double x,double y,auto&& fn){
   std::int64_t ix=static_cast<std::int64_t>(std::floor((x-minx)/stride));
   std::int64_t iy=static_cast<std::int64_t>(std::floor((y-miny)/stride));
   for(std::int64_t j=iy-1;j<=iy;++j)for(std::int64_t i=ix-1;i<=ix;++i){
    if(i<0||j<0)continue;
    double dx=x-(minx+double(i)*stride),dy=y-(miny+double(j)*stride);
    if(dx>=0&&dy>=0&&dx<size&&dy<size)fn(Key{i,j});
   }
  };
  std::map<Key,std::uint64_t> counts;std::uint64_t assigned=0;
  RCLCPP_INFO(rclcpp::get_logger("outdoor_map_sampler"), "Pass 2/3: count block memberships");
  scan(input,header,batch,has_intensity,[&](const Point& p){if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return;
   memberships(p.x,p.y,[&](Key k){++counts[k];++assigned;});});
  std::map<Key,std::size_t> ids;std::size_t id=0;for(auto& kv:counts)ids[kv.first]=id++;
  RCLCPP_INFO_STREAM(rclcpp::get_logger("outdoor_map_sampler"), "Finite points="<<finite<<", blocks="<<counts.size()<<", total block records (with overlap)="<<assigned);
  fs::create_directories(tmp_root);
  if (!fs::create_directory(tmp)) throw std::runtime_error("Temporary block directory already exists: " + tmp.string());
  fs::create_directories(blocks);
  if (!fs::is_empty(blocks) || fs::exists(index)) {
    fs::remove(tmp);
    throw std::runtime_error("Output directory contains existing files: " + output);
  }
  RCLCPP_INFO(rclcpp::get_logger("outdoor_map_sampler"), "Pass 3/3: stream points to temporary block files");WriterCache cache(tmp,max_open);
  scan(input,header,batch,has_intensity,[&](const Point& p){if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return;
   memberships(p.x,p.y,[&](Key k){cache.append(ids.at(k),p,point_size);});});cache.close();
  const fs::path tmp_index = tmp / index.filename();
  std::ofstream csv(tmp_index);if(!csv)throw std::runtime_error("Cannot write CSV");
  csv<<"id,grid_x,grid_y,min_x,min_y,max_x,max_y,points,pcd_file\n";csv<<std::setprecision(12);
  std::vector<char> copybuf(4*1024*1024);
  for(auto& kv:counts){auto bid=ids.at(kv.first);auto src=tmp/filename(bid,".bin"),dst=blocks/filename(bid,".pcd");
   std::ifstream in(src,std::ios::binary);if(!in)throw std::runtime_error("Missing temp block: "+src.string());
   std::ofstream out(dst,std::ios::binary);if(!out)throw std::runtime_error("Cannot create "+dst.string());
   writeHeader(out,kv.second,has_intensity);while(in){in.read(copybuf.data(),copybuf.size());auto n=in.gcount();if(n)out.write(copybuf.data(),n);}
   if(!in.eof()||!out)throw std::runtime_error("PCD conversion I/O failure: "+dst.string());
   out.close();if(!out)throw std::runtime_error("PCD close failure");
   if(fs::file_size(src)!=kv.second*point_size)throw std::runtime_error("Block point count mismatch: "+src.string());
   double x=minx+double(kv.first.x)*stride,y=miny+double(kv.first.y)*stride;
   csv<<bid<<','<<kv.first.x<<','<<kv.first.y<<','<<x<<','<<y<<','<<x+size<<','<<y+size<<','<<kv.second<<','<<dst.filename().string()<<'\n';
   fs::remove(src);
  }
  csv.close();
  if (!csv) throw std::runtime_error("Cannot finish writing block index");
  fs::rename(tmp_index, index);
  fs::remove(tmp);
  std::error_code cleanup_error;
  fs::remove(tmp_root, cleanup_error);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("outdoor_map_sampler"), "DONE: "<<counts.size()<<" PCD blocks saved to "<<blocks<<"; index="<<index);
  return 0;
 }catch(const std::exception& e){RCLCPP_ERROR_STREAM(rclcpp::get_logger("outdoor_map_sampler"), "Split failed: "<<e.what());return 1;}
}
