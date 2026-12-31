#include <plan_env/grid_map.h>
#include <iomanip>
#include <sstream>
#include <boost/property_tree/json_parser.hpp>

using Eigen::Vector3d;
using Eigen::Vector3i;

void GridMap::allocateCounts() {
  const auto n=md_.occupancy_buffer_.size();
  const auto size=mp_.map_voxel_num_;
  radius_=std::min<double>(size.head<2>().maxCoeff(),ceil(nav_radius_/mp_.resolution_));
  height_=std::min<double>(size.z(),ceil(nav_half_height_/mp_.resolution_));
  const uint64_t capacity=uint64_t(std::min(size.x(),2*radius_+1))*
      std::min(size.y(),2*radius_+1)*std::min(size.z(),2*height_+1);
  if(capacity>UINT16_MAX) wide_.assign(n,0);
  else counts_.assign(n,0);
  fixed_.assign(n,0);
  hits_.assign(n,0);
  changed_.assign((n+Block-1)/Block,1);
}

// Reconstruct an output strip from raw cells, including contributions across
// both edges. Two sliding sums per column avoid expanding solid walls voxel by voxel.
void GridMap::rebuild(int x0,int x1,int y0,int y1) {
  if(x0>=x1 || y0>=y1) return;
  const auto n=mp_.map_voxel_num_;
  const int r=radius_, h=height_, nz=n.z();
  struct Sum {
    int wall=0, live=0;
    void add(const Sum& a,int sign) { wall+=sign*a.wall;live+=sign*a.live; }
  };
  vector<Sum> strip(n.y()*nz), row(nz);
  auto accumulate=[&](int x,int sign) {
    if(x<0 || x>=n.x()) return;
    for(int y=std::max(0,y0-r);y<std::min(n.y(),y1+r);++y) {
      int i=toAddress(Vector3i(x,y,0));
      for(int z=0;z<nz;++z,++i) {
        if(md_.occupancy_buffer_[i]<=mp_.min_occupancy_log_) continue;
        auto& cell=strip[y*nz+z];
        if(!prior_flags_.empty() && (prior_flags_[i]&StaticWall)) cell.wall+=sign;
        else cell.live+=sign;
      }
    }
  };
  for(int x=x0-r;x<x0+r;++x) accumulate(x,1);
  for(int x=x0;x<x1;++x) {
    accumulate(x+r,1);
    std::fill(row.begin(),row.end(),Sum{});
    auto move=[&](int y,int sign) {
      if(y>=0 && y<n.y())
        for(int z=0;z<nz;++z) row[z].add(strip[y*nz+z],sign);
    };
    for(int y=y0-r;y<y0+r;++y) move(y,1);
    for(int y=y0;y<y1;++y) {
      move(y+r,1);
      Sum sum;
      for(int z=0;z<h;++z) sum.add(row[z],1);
      int i=toAddress(Vector3i(x,y,0));
      for(int z=0;z<nz;++z,++i) {
        if(z+h<nz) sum.add(row[z+h],1);
        fixed_[i]=sum.wall>0;
        setCount(i,sum.live);
        if(z>=h) sum.add(row[z-h],-1);
      }
      move(y-r,-1);
    }
    accumulate(x-r,-1);
  }
}

void GridMap::adjust(const Vector3i& id,int delta) {
  const auto n=mp_.map_voxel_num_;
  const Vector3i pad(radius_,radius_,height_);
  const Vector3i lo=(id-pad).cwiseMax(0),hi=(id+pad).cwiseMin(n-Vector3i::Ones());
  for(int x=lo.x();x<=hi.x();++x)
    for(int y=lo.y();y<=hi.y();++y) {
      int i=toAddress(Vector3i(x,y,lo.z()));
      for(int z=lo.z();z<=hi.z();++z,++i) {
        const unsigned old=count(i);
        if((delta<0 && !old) || (delta>0 && wide_.empty() && old==UINT16_MAX))
          throw std::logic_error("动态膨胀计数异常");
        setCount(i,old+delta);
      }
    }
}

void GridMap::updateCell(const Vector3i& id,double value) {
  const int i=toAddress(id);
  if(incremental_) {
    if(!prior_flags_.empty() && (prior_flags_[i]&StaticWall)) return;
    const int delta=int(value>mp_.min_occupancy_log_)-int(md_.occupancy_buffer_[i]>mp_.min_occupancy_log_);
    if(delta) {
      const auto start=ros::WallTime::now();
      adjust(id,delta);
      ++flips_;
      inflate_ms_+=(ros::WallTime::now()-start).toSec()*1000;
    }
    dirty(i);
  }
  md_.occupancy_buffer_[i]=value;
}

void GridMap::seed(const Vector3i& id) {
  const int i=toAddress(id);
  Vector3d pos;
  indexToPos(id,pos);
  const auto state=walls_ ? walls_->classify(pos) :
      projected_->at(id+Vector3i(shift_.x(),shift_.y(),0));
  prior_flags_[i]=state==plan_env::PriorCell::Unknown ? 0 :
      Seeded | (walls_ && state==plan_env::PriorCell::Occupied ? StaticWall:0);
  md_.occupancy_buffer_[i]=state==plan_env::PriorCell::Unknown ?
      mp_.clamp_min_log_-mp_.unknown_flag_ :
      (state==plan_env::PriorCell::Occupied ? mp_.clamp_max_log_:mp_.clamp_min_log_);
  hits_[i]=0;
  if(!trip_free_seen_.empty()) trip_free_seen_[i]=-std::numeric_limits<float>::infinity();
  md_.flag_traverse_[i]=md_.flag_rayend_[i]=0;
  md_.count_hit_[i]=md_.count_hit_and_miss_[i]=0;
  dirty(i);
}

void GridMap::slide(const Vector3d& p) {
  const auto start=ros::WallTime::now();
  slide_ms_=0;
  const auto n=mp_.map_voxel_num_;
  Vector3i id;
  posToIndex(p,id);
  Eigen::Vector2i delta=id.head<2>()-n.head<2>()/2;
  if(delta.isZero()) return;
  // An evicted voxel only influences retained cells within radius_ of the
  // outgoing edge. Both halos are rebuilt below, so no per-hit subtraction
  // is needed, even for dense prior strips. Overlap keeps its physical slots.
  shift_+=delta;
  for(int k=0;k<2;++k) {
    ring_[k]=(shift_[k]%n[k]+n[k])%n[k];
    mp_.map_origin_[k]=lattice_[k]+shift_[k]*mp_.resolution_;
  }
  mp_.map_min_boundary_=mp_.map_origin_;
  mp_.map_max_boundary_=mp_.map_origin_+mp_.map_size_;
  for(int x=0;x<n.x();++x) for(int y=0;y<n.y();++y) {
    if(x+delta.x()>=0 && x+delta.x()<n.x() && y+delta.y()>=0 && y+delta.y()<n.y()) continue;
    for(int z=0;z<n.z();++z) seed(Vector3i(x,y,z));
  }
  // Recompute only the entering strip and both affected halos, even on diagonal moves.
  int x0=0,x1=n.x(),y0=0,y1=n.y();
  for(int k=0;k<2;++k) if(delta[k]) {
    int& a=k?y0:x0; int& b=k?y1:x1;
    const int lo=std::min(n[k],radius_+std::max(0,-delta[k]));
    const int hi=std::max(lo,n[k]-radius_-std::max(0,delta[k]));
    if(k==0) { rebuild(0,lo,y0,y1);rebuild(hi,n.x(),y0,y1); }
    else { rebuild(x0,x1,0,lo);rebuild(x0,x1,hi,n.y()); }
    a=lo;b=hi;
  }
  slide_ms_=(ros::WallTime::now()-start).toSec()*1000;
}

bool GridMap::inWindow(const Vector3d& p,double reserve) const {
  const Vector3d d=p-origin();
  const double edge=ceil(nav_radius_/mp_.resolution_)*mp_.resolution_+reserve;
  return d.head<2>().minCoeff()>=edge &&
      (mp_.map_size_-d).head<2>().minCoeff()>edge && d.z()>=0 && d.z()<mp_.map_size_.z();
}

plan_env::PriorCell GridMap::priorFootprint(const Vector3d& p) const {
  using plan_env::PriorCell;
  if (!projected_ || !p.allFinite() || (p.array()<nav_min_.array()).any() ||
      (p.array()>nav_max_.array()).any()) return PriorCell::Unknown;
  const Vector3i id=((p-lattice_)*mp_.resolution_inv_).array().floor().cast<int>();
  const int body_r=std::min(radius_,int(ceil(nav_body_xy_/mp_.resolution_)));
  const int body_h=std::min(height_,int(ceil(nav_body_z_/mp_.resolution_)));
  bool unknown=false;
  // Match checkPath: obstacles block the entire inflation envelope. Unknown
  // evidence blocks the measured body, without counting the radius twice.
  for(int x=-radius_;x<=radius_;++x)
    for(int y=-radius_;y<=radius_;++y)
      for(int z=-height_;z<=height_;++z) {
        const auto state=projected_->at(id+Vector3i(x,y,z));
        if(state==PriorCell::Occupied) return state;
        if(state==PriorCell::Unknown && abs(x)<=body_r && abs(y)<=body_r && abs(z)<=body_h)
          unknown=true;
      }
  return unknown ? PriorCell::Unknown : PriorCell::Free;
}

bool GridMap::globalClear(const Vector3d& a,const Vector3d& b,Vector3d& blocked) {
  if(!a.allFinite() || !b.allFinite() || (b.array()<nav_min_.array()).any() ||
     (b.array()>nav_max_.array()).any()) {blocked=b;return false;}
  const int steps=std::max(1,int(ceil((b-a).norm()/(mp_.resolution_*.5))));
  for(int i=0;i<=steps;++i) {
    blocked=a+(b-a)*(double(i)/steps);
    if((blocked.array()<nav_min_.array()).any() || (blocked.array()>nav_max_.array()).any() ||
       blocked.z()<mp_.ground_height_+nav_half_height_ ||
       blocked.z()>mp_.virtual_ceil_height_-nav_half_height_) return false;
    if(walls_) {
      const Vector3d center=lattice_+(((blocked-lattice_)*mp_.resolution_inv_).array().floor()+.5).matrix()*mp_.resolution_;
      if(!walls_->clearBox(center,Vector3d(radius_,radius_,height_)*mp_.resolution_)) return false;
    } else if(inWindow(blocked)) {
      // Live rays may already have cleared an obstacle in the original grid.
      if(getInflateOccupancy(blocked)!=0) return false;
    } else if(priorFootprint(blocked)!=plan_env::PriorCell::Free) return false;
  }
  return true;
}

// Only the map queue mutates voxels. The FSM pins a version for one complete callback.
void GridMap::startWorker() {
  if(!concurrent_) return;
  commit();
  fsm_thread_=std::this_thread::get_id();
  beginRead();
  worker_=std::thread([this] {
    while(!quitting_ && ros::ok()) queue_.callOne(ros::WallDuration(.01));
  });
}

void GridMap::stopWorker() {
  if(worker_.joinable()) {
    quitting_=true;
    queue_.disable();
    worker_.join();
  }
}

void GridMap::commit() {
  if(!concurrent_) return;
  const auto start=ros::WallTime::now();
  auto previous=std::atomic_load(&latest_);
  auto next=std::make_shared<View>();
  if(previous) next->pages=previous->pages;
  else next->pages.resize(changed_.size());
  for(size_t k=0;k<changed_.size();++k) if(changed_[k]) {
    auto page=std::make_shared<Page>();
    for(int j=0;j<Block;++j) {
      const size_t i=k*Block+j;
      if(i>=fixed_.size()) break;
      const bool seeded=prior_flags_[i]&Seeded;
      page->flags[j]=(md_.occupancy_buffer_inflate_[i]?Inflated:0) |
          ((walls_ && !seeded) || md_.occupancy_buffer_[i]<mp_.clamp_min_log_-1e-3 ? Unknown:0) |
          (md_.occupancy_buffer_[i]>mp_.min_occupancy_log_?Occupied:0) |
          ((prior_flags_[i]&StaticWall)?Wall:0) | (seeded?FromPrior:0);
      page->log_odds[j]=md_.occupancy_buffer_[i];
      page->hits[j]=hits_[i];
    }
    next->pages[k]=page;
    changed_[k]=0;
  }
  next->origin=mp_.map_origin_;next->ring=ring_;
  next->odom=last_odom_wall_;next->epoch=epoch_;
  next->version=version_;next->aligned=prior_alignment_ok_;
  next->ray_ms=ray_ms_;next->inflate_ms=inflate_ms_;next->slide_ms=slide_ms_;
  {
    std::lock_guard<std::mutex> lock(fence_);
    // Never refresh the observation on an alignment-only update or a rejected cloud.
    if(previous && version_!=previous->version) last_cloud_wall_=ros::WallTime::now();
    next->cloud=last_cloud_wall_;
    next->commit_ms=commit_ms_=(ros::WallTime::now()-start).toSec()*1000;
    std::atomic_store(&latest_,shared_ptr<const View>(next));
  }
  if(mp_.show_occ_time_ && previous && next->version!=previous->version)
    ROS_INFO_STREAM("[grid_map] commit_ms="<<commit_ms_);
}

void GridMap::beginRead() {
  if(reader()) pinned_=std::atomic_load(&latest_);
}

bool GridMap::expired() const {
  auto now=ros::WallTime::now();
  return !pinned_ || !pinned_->aligned || pinned_->cloud.isZero() || pinned_->odom.isZero() ||
    (now-pinned_->cloud).toSec()>mp_.odom_depth_timeout_ ||
    (now-pinned_->odom).toSec()>mp_.odom_depth_timeout_;
}

uint64_t GridMap::version() const {return reader() ? pinned_->version:version_;}

int GridMap::lookup(const Vector3d& p) const {
  if(!pinned_ || !inWindow(p)) return -1;
  if((p.array()<nav_min_.array()).any() || (p.array()>nav_max_.array()).any() ||
     p.z()<mp_.ground_height_+nav_half_height_ || p.z()>mp_.virtual_ceil_height_-nav_half_height_) return 1;
  const auto n=mp_.map_voxel_num_;
  const Vector3i id=((p-pinned_->origin)*mp_.resolution_inv_).array().floor().cast<int>();
  const auto& r=pinned_->ring;
  const int i=(((id.x()+r.x())%n.x())*n.y()+(id.y()+r.y())%n.y())*n.z()+id.z();
  return (pinned_->pages[i/Block]->flags[i%Block]&(Inflated|Unknown))!=0;
}

std::string GridMap::globalWall(const Vector3d& p) const {
  if(!walls_) return {};
  const Vector3d center=lattice_+(((p-lattice_)*mp_.resolution_inv_).array().floor()+.5).matrix()*mp_.resolution_;
  std::string nearest;
  double best=std::numeric_limits<double>::infinity();
  for(int dx=-radius_;dx<=radius_;++dx) for(int dy=-radius_;dy<=radius_;++dy)
    for(int dz=-height_;dz<=height_;++dz) {
      const Vector3d q=center+Vector3d(dx,dy,dz)*mp_.resolution_;
      if((p-q).squaredNorm()>=best) continue;
      auto name=walls_->wallId(q);
      if(!name.empty()) {best=(p-q).squaredNorm();nearest=name;}
    }
  return nearest;
}

std::string GridMap::reason(const Vector3d& p,const std::string& occupied) {
  if(!p.allFinite() || (p.array()<nav_min_.array()).any() || (p.array()>nav_max_.array()).any() ||
      p.z()<mp_.ground_height_+nav_half_height_ || p.z()>mp_.virtual_ceil_height_-nav_half_height_)
    return "OUT_OF_BOUNDS";
  if(rolling_ && !inWindow(p)) {
    const bool hit=walls_ ? !globalWall(p).empty() : priorFootprint(p)==plan_env::PriorCell::Occupied;
    return hit ? occupied : "MAP_UNKNOWN";
  }
  if(!reader() && !isInMap(p)) return "OUT_OF_BOUNDS";
  Vector3i id;
  posToIndex(p,id);
  if(reader()) {
    const auto n=mp_.map_voxel_num_;
    const auto& r=pinned_->ring;
    const int i=(((id.x()+r.x())%n.x())*n.y()+(id.y()+r.y())%n.y())*n.z()+id.z();
    if(!(pinned_->pages[i/Block]->flags[i%Block]&Inflated)) return "MAP_UNKNOWN";
  } else if(!md_.occupancy_buffer_inflate_[toAddress(id)] && isUnknownBlocking(id)) return "MAP_UNKNOWN";
  return occupied;
}

std::string GridMap::evidence(const Vector3d& p) {
  std::ostringstream out;
  out<<std::setprecision(12)<<",\"version\":"<<version();
  if(!p.allFinite()) return out.str();
  out<<",\"blocked\":["<<p.x()<<","<<p.y()<<","<<p.z()<<"]";
  if(getOdomDepthTimeout()) return out.str();
  const bool view=reader();
  out<<",\"ray_ms\":"<<(view?pinned_->ray_ms:ray_ms_)<<",\"inflate_ms\":"<<(view?pinned_->inflate_ms:inflate_ms_)
     <<",\"slide_ms\":"<<(view?pinned_->slide_ms:slide_ms_)<<",\"commit_ms\":"<<(view?pinned_->commit_ms:commit_ms_);
  if(prior_required_) {
    out<<",\"map_from_odom\":[";
    for(int k=0;k<12;++k) out<<(k?",":"")<<prior_map_from_odom_.matrix()(k/4,k%4);
    out<<"]";
  }
  if(rolling_ && !inWindow(p)) {
    if(!walls_) {
      out<<",\"source\":\""<<(priorFootprint(p)==plan_env::PriorCell::Occupied?"PriorGrid":"Unknown")<<"\"";
      return out.str();
    }
    const auto name=globalWall(p);
    if(!name.empty()) out<<",\"source\":\"StaticWall\",\"wall_id\":\""
                        <<boost::property_tree::json_parser::create_escapes(name)<<"\"";
    return out.str();
  }
  Vector3i id;posToIndex(p,id);
  const int r=ceil(nav_radius_/mp_.resolution_),h=ceil(nav_half_height_/mp_.resolution_);
  const Vector3i pad(r,r,h),n=mp_.map_voxel_num_;
  const Vector3i lo=(id-pad).cwiseMax(0),hi=(id+pad).cwiseMin(n-Vector3i::Ones());
  unsigned cover=0, fixed=0;
  double best=std::numeric_limits<double>::infinity();
  std::string nearest;
  for(int x=lo.x();x<=hi.x();++x) for(int y=lo.y();y<=hi.y();++y)
    for(int z=lo.z();z<=hi.z();++z) {
      Vector3i q(x,y,z);
      const int i=view ? (((x+pinned_->ring.x())%n.x())*n.y()+(y+pinned_->ring.y())%n.y())*n.z()+z:toAddress(q);
      const auto* page=view?pinned_->pages[i/Block].get():nullptr;
      if(view ? !(page->flags[i%Block]&Occupied) : md_.occupancy_buffer_[i]<=mp_.min_occupancy_log_) continue;
      bool wall=view ? page->flags[i%Block]&Wall : !prior_flags_.empty() && (prior_flags_[i]&StaticWall);
      const bool seeded=view ? page->flags[i%Block]&FromPrior : !prior_flags_.empty() && (prior_flags_[i]&Seeded);
      if(wall) ++fixed;else ++cover;
      Vector3d c;indexToPos(q,c);
      double dist=(p-c).norm();
      if(dist>=best) continue;
      best=dist;
      const auto tick=view?page->hits[i%Block]:(hits_.empty()?0:hits_[i]);
      const double log_odds=view?page->log_odds[i%Block]:md_.occupancy_buffer_[i];
      const Vector3d gap=(p-c).cwiseAbs()-(pad.cast<double>().array()+.5).matrix()*mp_.resolution_;
      std::ostringstream item;
      item<<",\"source\":\""<<(wall?"StaticWall":(tick || walls_)?"LiveCloud":
          (prior_required_ && incremental_ && seeded)?"PriorGrid":"Unknown")
          <<"\",\"cell\":["<<c.x()<<","<<c.y()<<","<<c.z()<<"],\"distance_m\":"<<dist
          <<",\"clearance_m\":"<<gap.maxCoeff()<<",\"probability\":"<<1./(1.+exp(-log_odds));
      if(wall) item<<",\"wall_id\":\""<<boost::property_tree::json_parser::create_escapes(walls_->wallId(c))<<"\"";
      if(tick) item<<",\"hit_ns\":"<<((view?pinned_->epoch:epoch_).toNSec()+uint64_t(tick-1)*1000000);
      nearest=item.str();
    }
  out<<",\"dynamic_count\":"<<cover<<",\"wall_count\":"<<fixed<<nearest;
  return out.str();
}
