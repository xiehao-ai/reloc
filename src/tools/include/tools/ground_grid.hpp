#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

namespace groundmap {
struct Point { double x=0,y=0,z=0; };
struct Options {
  double resolution=0.5;
  int min_points=3;
  double max_std=0.18;             // height standard deviation, metres
  double slope=0.30;               // allowed terrain gradient, m/m
  double height_offset=0.20;       // PMF and point classification base threshold, m
  double obstacle_threshold=0.10;  // stricter threshold in non-seed cells, m
  int max_morph_radius=16;         // in grid cells, 0 disables PMF
  int interpolation_steps=80;
  double confidence_decay=0.97;
  double min_confidence=0.035;
  int refinement_iterations=2;
  double max_interpolation_step=0.32; // max vertical height change between adjacent cells during interpolation
};
struct Cell {
  int count=0;
  double min_z=std::numeric_limits<double>::infinity();
  double mean=0,m2=0,q10=std::numeric_limits<double>::quiet_NaN();
  double elevation=std::numeric_limits<double>::quiet_NaN();
  double confidence=0;
  bool seed=false, observed=false;
  double variance() const { return count>1 ? m2/static_cast<double>(count) : 0.0; }
};
struct Result {
  double x0=0,y0=0,resolution=0;
  int width=0,height=0;
  std::vector<Cell> cells;
  std::vector<std::uint8_t> is_ground;
  int cell_index(double x,double y) const {
    int ix=static_cast<int>(std::floor((x-x0)/resolution));
    int iy=static_cast<int>(std::floor((y-y0)/resolution));
    if(ix<0||iy<0||ix>=width||iy>=height) return -1;
    return iy*width+ix;
  }
};
inline bool valid(double v) { return std::isfinite(v); }
inline std::vector<double> minmax_filter(const std::vector<double>& a,int w,int h,int radius,bool minimum) {
  // Separable filter; invalid pixels are ignored. O(N * radius), suitable for 100-m tiles.
  if(radius==0) return a;
  const double invalid=std::numeric_limits<double>::quiet_NaN();
  std::vector<double> temp(a.size(),invalid),out(a.size(),invalid);
  auto choose=[&](double v,double z){return minimum ? std::min(v,z):std::max(v,z);};
  for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
    double best=invalid;
    for(int k=std::max(0,x-radius);k<=std::min(w-1,x+radius);++k) {
      double z=a[y*w+k]; if(valid(z)) best=valid(best)?choose(best,z):z;
    }
    temp[y*w+x]=best;
  }
  for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
    double best=invalid;
    for(int k=std::max(0,y-radius);k<=std::min(h-1,y+radius);++k) {
      double z=temp[k*w+x]; if(valid(z)) best=valid(best)?choose(best,z):z;
    }
    out[y*w+x]=best;
  }
  return out;
}
inline std::vector<double> percentile_cells(const std::vector<Point>& points,Result& result,
                                              const std::vector<std::uint8_t>* only_ground=nullptr) {
  std::vector<std::vector<double>> heights(result.cells.size());
  for(size_t i=0;i<points.size();++i) {
    if(only_ground && !(*only_ground)[i]) continue;
    int id=result.cell_index(points[i].x,points[i].y);
    if(id>=0 && valid(points[i].z)) heights[id].push_back(points[i].z);
  }
  std::vector<double> out(result.cells.size(),std::numeric_limits<double>::quiet_NaN());
  for(size_t i=0;i<heights.size();++i) {
    auto& z=heights[i];
    if(z.empty()) continue;
    size_t k=static_cast<size_t>(std::floor(0.1*(z.size()-1)));
    std::nth_element(z.begin(),z.begin()+k,z.end());
    out[i]=z[k];
  }
  return out;
}
inline void interpolate(Result& res,const Options& opt) {
  const int w=res.width,h=res.height;
  // Multi-source local propagation. Observed elevations are fixed; confidence decays with distance.
  // Candidate propagation is delayed to avoid treating no-data as observed ground.
  std::queue<int> q;
  std::vector<int> steps(res.cells.size(),-1);
  for(size_t i=0;i<res.cells.size();++i) if(res.cells[i].seed && valid(res.cells[i].elevation)) {
    q.push(static_cast<int>(i)); steps[i]=0;
  }
  const int dx[]={1,-1,0,0},dy[]={0,0,1,-1};
  while(!q.empty()) {
    int id=q.front();q.pop(); int x=id%w,y=id/w;
    if(steps[id]>=opt.interpolation_steps) continue;
    for(int k=0;k<4;++k) {
      int xx=x+dx[k],yy=y+dy[k]; if(xx<0||yy<0||xx>=w||yy>=h) continue;
      int nb=yy*w+xx;
      if(steps[nb]>=0) continue;
      steps[nb]=steps[id]+1;
      res.cells[nb].elevation=res.cells[id].elevation;
      res.cells[nb].confidence=res.cells[id].confidence*opt.confidence_decay;
      q.push(nb);
    }
  }
  // Smooth only interpolated cells, with a local height-change limit to avoid implausible edges.
  std::vector<double> next(res.cells.size());
  for(int it=0;it<opt.interpolation_steps;++it) {
    for(size_t i=0;i<res.cells.size();++i) next[i]=res.cells[i].elevation;
    for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
      int id=y*w+x; auto& c=res.cells[id];
      if(c.seed||steps[id]<0) continue;
      double sw=0,sz=0;
      for(int k=0;k<4;++k) {
        int xx=x+dx[k],yy=y+dy[k];if(xx<0||yy<0||xx>=w||yy>=h)continue;
        int nb=yy*w+xx;
        const Cell& n=res.cells[nb];
        if(!valid(n.elevation) || n.confidence<opt.min_confidence)continue;
        double diff=n.elevation-c.elevation;
        double z=c.elevation+std::clamp(diff,-opt.max_interpolation_step,opt.max_interpolation_step);
        double weight=std::max(opt.min_confidence,n.confidence);
        sw+=weight;sz+=weight*z;
      }
      if(sw>0)next[id]=sz/sw;
    }
    for(size_t i=0;i<res.cells.size();++i)
      if(!res.cells[i].seed && valid(next[i]))res.cells[i].elevation=next[i];
  }
}
inline Result segment(const std::vector<Point>& input,const Options& opt=Options{},
                      double tile_x0=std::numeric_limits<double>::quiet_NaN(),
                      double tile_y0=std::numeric_limits<double>::quiet_NaN(),
                      double tile_size=std::numeric_limits<double>::quiet_NaN()) {
  if(input.empty())throw std::invalid_argument("point cloud is empty");
  if(opt.resolution<=0||opt.min_points<1||opt.interpolation_steps<0||opt.slope<0)
    throw std::invalid_argument("invalid options");
  double minx=std::numeric_limits<double>::infinity(),miny=minx,maxx=-minx,maxy=-minx;
  for(const auto& p:input) if(valid(p.x)&&valid(p.y)&&valid(p.z)) {
    minx=std::min(minx,p.x);miny=std::min(miny,p.y);
    maxx=std::max(maxx,p.x);maxy=std::max(maxy,p.y);
  }
  if(!valid(minx))throw std::invalid_argument("no finite XYZ points");
  Result r;
  r.x0=valid(tile_x0)?tile_x0:std::floor(minx/opt.resolution)*opt.resolution;
  r.y0=valid(tile_y0)?tile_y0:std::floor(miny/opt.resolution)*opt.resolution;
  const double extent_x=valid(tile_size)?tile_size:std::max(opt.resolution,maxx-r.x0+opt.resolution);
  const double extent_y=valid(tile_size)?tile_size:std::max(opt.resolution,maxy-r.y0+opt.resolution);
  r.resolution=opt.resolution;
  r.width=static_cast<int>(std::ceil(extent_x/opt.resolution));
  r.height=static_cast<int>(std::ceil(extent_y/opt.resolution));
  if(r.width<=0||r.height<=0||static_cast<double>(r.width)*r.height>2e7)
    throw std::invalid_argument("invalid tile size / grid too large");
  r.cells.resize(static_cast<size_t>(r.width)*r.height);
  r.is_ground.assign(input.size(),0);
  for(const auto& p:input) {
    if(!valid(p.x)||!valid(p.y)||!valid(p.z)) continue;
    int id=r.cell_index(p.x,p.y);if(id<0)continue;
    auto& c=r.cells[id];c.count++;c.min_z=std::min(c.min_z,p.z);
    double d=p.z-c.mean;c.mean+=d/c.count;c.m2+=d*(p.z-c.mean);
  }
  auto heights=percentile_cells(input,r);
  for(size_t i=0;i<r.cells.size();++i) {r.cells[i].q10=heights[i];r.cells[i].observed=r.cells[i].count>0;}
  // Progressive morphological opening: remove small elevated objects from low-quantile terrain grid.
  // Ground selection requires BOTH low variance and agreement with PMF reference.
  std::vector<std::uint8_t> accepted(r.cells.size(),1);
  if(opt.max_morph_radius>0) {
    for(int radius=1;radius<=opt.max_morph_radius;radius*=2) {
      auto eroded=minmax_filter(heights,r.width,r.height,radius,true);
      auto opened=minmax_filter(eroded,r.width,r.height,radius,false);
      double tol=opt.height_offset+opt.slope*radius*opt.resolution;
      for(size_t i=0;i<r.cells.size();++i)
        if(valid(heights[i])&&valid(opened[i])&&heights[i]-opened[i]>tol)accepted[i]=0;
    }
  }
  for(size_t i=0;i<r.cells.size();++i) {
    auto& c=r.cells[i];
    c.seed=(c.count>=opt.min_points && std::sqrt(c.variance())<=opt.max_std
             && valid(heights[i]) && accepted[i]);
    if(c.seed) {c.elevation=heights[i];c.confidence=std::min(1.0,c.count/20.0);}
  }
  interpolate(r,opt);
  auto classify=[&](){
    for(size_t k=0;k<input.size();++k) {
      r.is_ground[k]=0;
      if(!valid(input[k].x)||!valid(input[k].y)||!valid(input[k].z))continue;
      int id=r.cell_index(input[k].x,input[k].y);
      if(id<0)continue;
      const auto& c=r.cells[id];
      if(!valid(c.elevation)||c.confidence<opt.min_confidence)continue;
      // Do not silently absorb very low outliers as ground.
      double t=c.seed?opt.height_offset:opt.obstacle_threshold;
      double diff=input[k].z-c.elevation;
      if(diff>=-t && diff<=t)r.is_ground[k]=1;
    }
  };
  classify();
  for(int pass=0;pass<opt.refinement_iterations;++pass) {
    auto refined=percentile_cells(input,r,&r.is_ground);
    int new_seeds=0;
    for(size_t i=0;i<r.cells.size();++i) {
      if(!valid(refined[i]))continue;
      // Keep only plausible updates, suppress sudden jumps to elevated false ground.
      if(valid(r.cells[i].elevation) && std::abs(refined[i]-r.cells[i].elevation)>opt.height_offset)continue;
      r.cells[i].elevation=refined[i];r.cells[i].seed=true;
      r.cells[i].confidence=std::max(r.cells[i].confidence,0.65);
      ++new_seeds;
    }
    if(new_seeds==0)break;
    interpolate(r,opt);classify();
  }
  return r;
}
} // namespace groundmap