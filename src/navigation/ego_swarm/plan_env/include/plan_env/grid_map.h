#ifndef _GRID_MAP_H
#define _GRID_MAP_H

#include <Eigen/Eigen>
#include <ros/callback_queue.h>
#include <atomic>
#include <thread>
#include <Eigen/StdVector>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <random>
#include <traj_utils/CheckTrajectory.h>
#include <nav_msgs/Odometry.h>
#include <queue>
#include <ros/ros.h>
#include <tuple>
#include <std_msgs/String.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/Marker.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>

#include <plan_env/raycast.h>
#include <plan_env/virtual_walls.h>

#define logit(x) (log((x) / (1 - (x))))

using namespace std;

// voxel hashing
template <typename T>
struct matrix_hash : std::unary_function<T, size_t> {
  std::size_t operator()(T const& matrix) const {
    size_t seed = 0;
    for (size_t i = 0; i < matrix.size(); ++i) {
      auto elem = *(matrix.data() + i);
      seed ^= std::hash<typename T::Scalar>()(elem) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    return seed;
  }
};

// constant parameters

struct MappingParameters {

  /* map properties */
  Eigen::Vector3d map_origin_, map_size_;
  Eigen::Vector3d map_min_boundary_, map_max_boundary_;  // map range in pos
  Eigen::Vector3i map_voxel_num_;                        // map range in index
  Eigen::Vector3d local_update_range_;
  double resolution_, resolution_inv_;
  double obstacles_inflation_;
  string frame_id_;
  int pose_type_;

  /* camera parameters */
  double cx_, cy_, fx_, fy_;

  /* time out */
  double odom_depth_timeout_;
  // Safe initialisation for direct construction outside a ROS launch.
  double entry_length_m_ = .20;
  int entry_frames_ = 3, max_path_points_ = 2000;

  /* depth image projection filtering */
  double depth_filter_maxdist_, depth_filter_mindist_, depth_filter_tolerance_;
  int depth_filter_margin_;
  bool use_depth_filter_;
  double k_depth_scaling_factor_;
  int skip_pixel_;

  /* raycasting */
  double p_hit_, p_miss_, p_min_, p_max_, p_occ_;  // occupancy probability
  double prob_hit_log_, prob_miss_log_, clamp_min_log_, clamp_max_log_,
      min_occupancy_log_;                   // logit of occupancy probability
  double min_ray_length_, max_ray_length_;  // range of doing raycasting

  /* local map update and clear */
  int local_map_margin_;

  /* visualization and computation time display */
  double visualization_truncate_height_, virtual_ceil_height_, ground_height_, virtual_ceil_yp_, virtual_ceil_yn_;
  bool show_occ_time_;

  /* active mapping */
  double unknown_flag_;
};

// intermediate mapping data for fusion

struct MappingData {
  // main map data, occupancy of each voxel and Euclidean distance

  std::vector<double> occupancy_buffer_;
  std::vector<char> occupancy_buffer_inflate_;

  // camera position and pose data

  Eigen::Vector3d camera_pos_, last_camera_pos_;
  Eigen::Matrix3d camera_r_m_, last_camera_r_m_;
  Eigen::Matrix4d cam2body_;

  // depth image data

  cv::Mat depth_image_, last_depth_image_;
  int image_cnt_;

  // flags of map state

  bool occ_need_update_, local_updated_;
  bool has_first_depth_;
  bool has_odom_, has_cloud_;

  // odom_depth_timeout_
  ros::Time last_occ_update_time_;
  bool flag_depth_odom_timeout_;
  bool flag_use_depth_fusion;

  // depth image projected point cloud

  vector<Eigen::Vector3d> proj_points_;
  int proj_points_cnt;

  // flag buffers for speeding up raycasting

  vector<short> count_hit_, count_hit_and_miss_;
  vector<char> flag_traverse_, flag_rayend_;
  queue<Eigen::Vector3i> cache_voxel_;

  // range of updating grid

  Eigen::Vector3i local_bound_min_, local_bound_max_;

  // computation time

  double fuse_time_, max_fuse_time_;
  int update_num_;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class GridMap {
public:
  GridMap() {}
  bool timing() const {return mp_.show_occ_time_;}
  bool rolling() const { return rolling_; }
  bool incremental() const { return incremental_; }
  // 对照测试切换膨胀算法时保持拒段、去重和悬停策略一致。
  bool segmentFeedback() const { return incremental_ || (column_inflation_ && walls_); }
  bool inWindow(const Eigen::Vector3d& p, double reserve=0) const;
  bool globalClear(const Eigen::Vector3d& a, const Eigen::Vector3d& b, Eigen::Vector3d& blocked);
  std::string evidence(const Eigen::Vector3d& p);
  std::string globalWall(const Eigen::Vector3d& p) const;
  std::string reason(const Eigen::Vector3d& p, const std::string& occupied);
  uint64_t version() const;
  void beginRead();
  bool mapBusy() const { return busy_.load(); }
  bool concurrent() const { return concurrent_; }
  void startWorker();
  void stopWorker();
  void commit();
  std::unique_lock<std::mutex> publication() {
    std::unique_lock<std::mutex> guard(fence_);
    beginRead();
    return guard;
  }
  bool reader() const { return concurrent_ && std::this_thread::get_id()==fsm_thread_; }
  ~GridMap() {stopWorker();}

  enum { POSE_STAMPED = 1, ODOMETRY = 2, INVALID_IDX = -10000 };

  // occupancy map management
  void resetBuffer();
  void resetBuffer(Eigen::Vector3d min, Eigen::Vector3d max);

  inline void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id);
  inline void indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos);
  inline int toAddress(const Eigen::Vector3i& id);
  inline int toAddress(int& x, int& y, int& z);
  inline bool isInMap(const Eigen::Vector3d& pos);
  inline bool isInMap(const Eigen::Vector3i& idx);

  inline void setOccupancy(Eigen::Vector3d pos, double occ = 1);
  inline void setOccupied(Eigen::Vector3d pos);
  inline int getOccupancy(Eigen::Vector3d pos);
  inline int getOccupancy(Eigen::Vector3i id);
  inline int getInflateOccupancy(Eigen::Vector3d pos);

  inline void boundIndex(Eigen::Vector3i& id);
  inline bool isUnknown(const Eigen::Vector3i& id);
  inline bool isUnknown(const Eigen::Vector3d& pos);
  inline bool isUnknownBlocking(Eigen::Vector3i id);
  inline bool isUnknownBlocking(const Eigen::Vector3d& pos);
  inline bool isKnownFree(const Eigen::Vector3i& id);
  inline bool isKnownOccupied(const Eigen::Vector3i& id);

  void initMap(ros::NodeHandle& nh);
  void initMap(ros::NodeHandle& nh, const ros::NodeHandle& params, bool trip_grid);

  void publishMap();
  void publishMapInflate(bool all_info = false);

  void publishDepth();

  bool hasDepthObservation();
  bool odomValid();
  void getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size);
  inline double getResolution();
  Eigen::Vector3d getOrigin();
  int getVoxelNum();
  bool getOdomDepthTimeout() { if(reader()) return expired(); return (prior_required_ && !prior_alignment_ok_) || last_cloud_wall_.isZero() || last_odom_wall_.isZero() || (ros::WallTime::now()-last_cloud_wall_).toSec()>mp_.odom_depth_timeout_ || (ros::WallTime::now()-last_odom_wall_).toSec()>mp_.odom_depth_timeout_; }
  // Diagnostics only. A missing timestamp is not an age measured from startup.
  std::string inputFault(double &age) const
  {
    if(reader()) return expired() ? "snapshot_stale" : "unknown";
    if (prior_required_ && !prior_alignment_ok_) return "prior";
    if (last_cloud_wall_.isZero()) return "no_cloud";
    if (last_odom_wall_.isZero()) return "no_odom";
    const auto now = ros::WallTime::now();
    const double cloud = (now - last_cloud_wall_).toSec();
    const double odom = (now - last_odom_wall_).toSec();
    if (cloud > mp_.odom_depth_timeout_) { age = cloud; return "cloud"; }
    if (odom > mp_.odom_depth_timeout_) { age = odom; return "odom"; }
    return "unknown";
  }
  double getOdomDepthTimeoutSec() { return mp_.odom_depth_timeout_; }

  typedef std::shared_ptr<GridMap> Ptr;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  friend class GridMapUnknownSpaceTest;
  bool incremental_=false, rolling_=false, concurrent_=false;
  Eigen::Vector2i ring_=Eigen::Vector2i::Zero();
  Eigen::Vector3d lattice_=Eigen::Vector3d::Zero();
  Eigen::Vector2i shift_=Eigen::Vector2i::Zero();
  int radius_=0, height_=0;
  uint64_t version_=0;
  size_t flips_=0;
  double ray_ms_=0, inflate_ms_=0, slide_ms_=0, commit_ms_=0;
  vector<uint16_t> counts_;
  vector<uint32_t> wide_;
  vector<uint8_t> fixed_;
  vector<uint32_t> hits_;
  ros::Time epoch_;
  void allocateCounts();
  void rebuild(int x0,int x1,int y0,int y1);
  void adjust(const Eigen::Vector3i& id,int delta);
  void updateCell(const Eigen::Vector3i& id,double value);
  void slide(const Eigen::Vector3d& pos);
  void seed(const Eigen::Vector3i& id);
  plan_env::PriorCell priorFootprint(const Eigen::Vector3d& p) const;
  unsigned count(int i) const {return wide_.empty()?counts_[i]:wide_[i];}
  void setCount(int i,unsigned n) {
    if(wide_.empty()) counts_[i]=n; else wide_[i]=n;
    md_.occupancy_buffer_inflate_[i]=fixed_[i] || n;
    dirty(i);
  }
  static constexpr int Block=256;
  enum SnapshotFlag : uint8_t { Inflated=1, Unknown=2, Occupied=4, Wall=8, FromPrior=16 };
  struct Page {
    std::array<uint8_t,Block> flags{};
    std::array<float,Block> log_odds{};
    std::array<uint32_t,Block> hits{};
  };
  struct View {
    vector<shared_ptr<const Page>> pages;
    Eigen::Vector3d origin;
    Eigen::Vector2i ring;
    ros::WallTime cloud,odom;
    uint64_t version=0;
    bool aligned=false;
    ros::Time epoch;
    double ray_ms=0,inflate_ms=0,slide_ms=0,commit_ms=0;
  };
  shared_ptr<const View> latest_, pinned_;
  vector<uint8_t> changed_;
  void dirty(int i) {if(concurrent_) changed_[i/Block]=1;}
  std::thread::id fsm_thread_;
  std::atomic<bool> busy_{false}, quitting_{false};
  ros::CallbackQueue queue_;
  std::thread worker_;
  std::mutex fence_;
  bool expired() const;
  int lookup(const Eigen::Vector3d& p) const;
  Eigen::Vector3d origin() const {return reader() && pinned_ ? pinned_->origin : mp_.map_origin_;}

  typedef message_filters::sync_policies::ExactTime<sensor_msgs::PointCloud2,nav_msgs::Odometry> CloudOdomPolicy;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> nav_cloud_sub_;
  std::shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> nav_sensor_sub_;
  std::shared_ptr<message_filters::Synchronizer<CloudOdomPolicy>> nav_cloud_sync_;
  void cloudOdomCallback(const sensor_msgs::PointCloud2ConstPtr &c,const nav_msgs::OdometryConstPtr &o){
    if(!incremental_) { odomCallback(o);cloudCallback(c);return; }
    if(concurrent_) busy_=true;
    if(!c->data.empty() && (!prior_required_ || (prior_alignment_ok_ && prior_projected_)) &&
       c->header.frame_id==mp_.frame_id_ && c->header.stamp==o->header.stamp &&
       (ros::Time::now()-c->header.stamp).toSec()<=.3) {
      odomCallback(o);
      if(last_odom_stamp_==c->header.stamp) cloudCallback(c);
    }
    if(concurrent_) {commit(); busy_=false;}
  }
  ros::WallTime last_cloud_wall_, last_odom_wall_;
  ros::Time last_cloud_stamp_, last_odom_stamp_;
  ros::ServiceServer check_service_;
  double nav_radius_, nav_half_height_, nav_body_xy_, nav_body_z_;
  Eigen::Vector3d nav_min_, nav_max_;
  bool nav_unknown_above_free_;
  bool column_inflation_ = false;
  enum PriorFlag : uint8_t { Seeded = 1, SeenLive = 2, StaticWall = 4 };
  std::vector<uint8_t> prior_flags_;
  bool prior_required_ = false;
  bool prior_alignment_ok_ = false;
  bool prior_transform_changed_ = false;
  bool prior_projected_ = false;
  bool prior_reported_ready_ = false;
  bool prior_confirmed_ = false;
  bool prior_localized_ = false;
  ros::WallTime prior_status_at_;
  Eigen::Isometry3d prior_map_from_odom_ = Eigen::Isometry3d::Identity();
  std::string prior_map_id_;
  std::unique_ptr<plan_env::VirtualWalls> walls_;
  std::unique_ptr<plan_env::PriorGrid> prior_grid_;
  std::unique_ptr<const plan_env::ProjectedPrior> projected_;
  std::unique_ptr<tf2_ros::Buffer> prior_tf_;
  std::unique_ptr<tf2_ros::TransformListener> prior_tf_listener_;
  ros::Subscriber prior_result_sub_, prior_status_sub_;
  ros::Publisher prior_ready_pub_;
  ros::WallTimer prior_timer_;
  void initPrior(const ros::NodeHandle& params);
  ros::ServiceServer entry_service_;
  ros::Time trip_start_;
  unsigned trip_frames_ = 0;
  // Seconds since the trip started. Only allocated for the task's own map.
  std::vector<float> trip_free_seen_;
  bool entryObserved(const Eigen::Vector3d& center);
  bool checkEntry(traj_utils::CheckTrajectory::Request&, traj_utils::CheckTrajectory::Response&);
  void refreshPrior(const ros::WallTimerEvent&);
  void onPriorRelocResult(const std_msgs::String::ConstPtr& message);
  void onPriorRelocStatus(const std_msgs::String::ConstPtr& message);
  bool projectPrior(const Eigen::Isometry3d& map_from_odom);
  void inflateNavigationMap();
  bool onlyPriorFree(int address) const {
    return !prior_flags_.empty() && prior_flags_[address] == Seeded &&
           md_.occupancy_buffer_[address] <= mp_.min_occupancy_log_;
  }
  std::string unknownColumnReason(const Eigen::Vector3d& pos);
  bool checkPath(traj_utils::CheckTrajectory::Request&, traj_utils::CheckTrajectory::Response&);
  MappingParameters mp_;
  MappingData md_;

  // get depth image and camera pose
  void depthPoseCallback(const sensor_msgs::ImageConstPtr& img,
                         const geometry_msgs::PoseStampedConstPtr& pose);
  void extrinsicCallback(const nav_msgs::OdometryConstPtr& odom);
  void depthOdomCallback(const sensor_msgs::ImageConstPtr& img, const nav_msgs::OdometryConstPtr& odom);
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& img);
  void odomCallback(const nav_msgs::OdometryConstPtr& odom);

  // update occupancy by raycasting
  void updateOccupancyCallback(const ros::TimerEvent& /*event*/);
  void visCallback(const ros::TimerEvent& /*event*/);

  // main update process
  void projectDepthImage();
  void raycastProcess();
  void clearAndInflateLocalMap();

  inline void inflatePoint(const Eigen::Vector3i& pt, int step, vector<Eigen::Vector3i>& pts);
  int setCacheOccupancy(Eigen::Vector3d pos, int occ);
  Eigen::Vector3d closetPointInMap(const Eigen::Vector3d& pt, const Eigen::Vector3d& camera_pt);

  // typedef message_filters::sync_policies::ExactTime<sensor_msgs::Image,
  // nav_msgs::Odometry> SyncPolicyImageOdom; typedef
  // message_filters::sync_policies::ExactTime<sensor_msgs::Image,
  // geometry_msgs::PoseStamped> SyncPolicyImagePose;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, nav_msgs::Odometry>
      SyncPolicyImageOdom;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, geometry_msgs::PoseStamped>
      SyncPolicyImagePose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyImagePose>> SynchronizerImagePose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyImageOdom>> SynchronizerImageOdom;

  ros::NodeHandle node_;
  shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> depth_sub_;
  shared_ptr<message_filters::Subscriber<geometry_msgs::PoseStamped>> pose_sub_;
  shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;
  SynchronizerImagePose sync_image_pose_;
  SynchronizerImageOdom sync_image_odom_;

  ros::Subscriber indep_cloud_sub_, indep_odom_sub_, extrinsic_sub_;
  ros::Publisher map_pub_, map_inf_pub_;
  ros::Timer occ_timer_, vis_timer_;

  //
  uniform_real_distribution<double> rand_noise_;
  normal_distribution<double> rand_noise2_;
  default_random_engine eng_;
};

/* ============================== definition of inline function
 * ============================== */

inline int GridMap::toAddress(const Eigen::Vector3i& id) {
  if(rolling_) {
    const auto& n=mp_.map_voxel_num_;
    return (((id.x()+ring_.x())%n.x())*n.y()+(id.y()+ring_.y())%n.y())*n.z()+id.z();
  }
  return id(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) + id(1) * mp_.map_voxel_num_(2) + id(2);
}

inline int GridMap::toAddress(int& x, int& y, int& z) {
  if(rolling_) return toAddress(Eigen::Vector3i(x,y,z));
  return x * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) + y * mp_.map_voxel_num_(2) + z;
}

inline void GridMap::boundIndex(Eigen::Vector3i& id) {
  Eigen::Vector3i id1;
  id1(0) = max(min(id(0), mp_.map_voxel_num_(0) - 1), 0);
  id1(1) = max(min(id(1), mp_.map_voxel_num_(1) - 1), 0);
  id1(2) = max(min(id(2), mp_.map_voxel_num_(2) - 1), 0);
  id = id1;
}

inline bool GridMap::isUnknown(const Eigen::Vector3i& id) {
  Eigen::Vector3i id1 = id;
  boundIndex(id1);
  return md_.occupancy_buffer_[toAddress(id1)] < mp_.clamp_min_log_ - 1e-3;
}

inline bool GridMap::isUnknown(const Eigen::Vector3d& pos) {
  Eigen::Vector3i idc;
  posToIndex(pos, idc);
  return isUnknown(idc);
}

// Unknown space blocks navigation, except (allow_unknown_above) an unknown cell whose column below
// reaches observed free space first: the lidar (vertical FOV -7..+52 deg) never sees straight up and
// open sky returns nothing, so the column above the vehicle stays unknown outdoors. Not limited to
// cells above the lidar: during a climb the cells just left behind fall into the downward blind cone
// and must stay passable. Use RAW evidence for the supporting voxel: a known-free ray near the
// ground may lie inside the ground's inflation shell. Projecting that shell upward would turn it
// into an infinitely tall obstacle. Collision inflation is still checked at the queried position.
// Unknown cells with a raw obstacle, or nothing observed, below them still block.
inline bool GridMap::isUnknownBlocking(Eigen::Vector3i id) {
  boundIndex(id);
  if (walls_ && !(prior_flags_[toAddress(id)] & Seeded)) return true;
  if (!isUnknown(id)) return false;
  if (!nav_unknown_above_free_) return true;
  for (int z = id(2) - 1; z >= 0; --z) {
    Eigen::Vector3i below(id(0), id(1), z);
    if (!isUnknown(below) && !onlyPriorFree(toAddress(below))) return getOccupancy(below) != 0;
  }
  return true;
}

inline bool GridMap::isUnknownBlocking(const Eigen::Vector3d& pos) {
  Eigen::Vector3i idc;
  posToIndex(pos, idc);
  return isUnknownBlocking(idc);
}

inline bool GridMap::isKnownFree(const Eigen::Vector3i& id) {
  Eigen::Vector3i id1 = id;
  boundIndex(id1);
  int adr = toAddress(id1);

  // return md_.occupancy_buffer_[adr] >= mp_.clamp_min_log_ &&
  //     md_.occupancy_buffer_[adr] < mp_.min_occupancy_log_;
  if (walls_ && !(prior_flags_[adr] & Seeded)) return false;
  return md_.occupancy_buffer_[adr] >= mp_.clamp_min_log_ && md_.occupancy_buffer_inflate_[adr] == 0;
}

inline bool GridMap::isKnownOccupied(const Eigen::Vector3i& id) {
  Eigen::Vector3i id1 = id;
  boundIndex(id1);
  int adr = toAddress(id1);

  return md_.occupancy_buffer_inflate_[adr] == 1;
}

inline void GridMap::setOccupied(Eigen::Vector3d pos) {
  if (!isInMap(pos)) return;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  if(incremental_) {setOccupancy(pos,1);return;}
  md_.occupancy_buffer_inflate_[id(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) +
                                id(1) * mp_.map_voxel_num_(2) + id(2)] = 1;
}

inline void GridMap::setOccupancy(Eigen::Vector3d pos, double occ) {
  if (occ != 1 && occ != 0) {
    cout << "occ value error!" << endl;
    return;
  }

  if (!isInMap(pos)) return;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  if (walls_ && (prior_flags_[toAddress(id)] & StaticWall)) return;
  if(incremental_) updateCell(id,occ ? mp_.clamp_max_log_:mp_.clamp_min_log_);
  else md_.occupancy_buffer_[toAddress(id)] = occ;
}

inline int GridMap::getOccupancy(Eigen::Vector3d pos) {
  if (!isInMap(pos)) return -1;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  return md_.occupancy_buffer_[toAddress(id)] > mp_.min_occupancy_log_ ? 1 : 0;
}

inline int GridMap::getInflateOccupancy(Eigen::Vector3d pos) {
  if(!pos.allFinite()) return -1;
  if(reader()) return lookup(pos);
  if(rolling_ && !inWindow(pos)) return -1;
  if (!isInMap(pos)) return -1;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  if ((pos.array()<nav_min_.array()).any() || (pos.array()>nav_max_.array()).any()) return 1;
  if (pos.z() < mp_.ground_height_ + nav_half_height_ || pos.z() > mp_.virtual_ceil_height_ - nav_half_height_) return 1;
  return isUnknownBlocking(id) || int(md_.occupancy_buffer_inflate_[toAddress(id)]);
}

inline int GridMap::getOccupancy(Eigen::Vector3i id) {
  if (id(0) < 0 || id(0) >= mp_.map_voxel_num_(0) || id(1) < 0 || id(1) >= mp_.map_voxel_num_(1) ||
      id(2) < 0 || id(2) >= mp_.map_voxel_num_(2))
    return -1;

  return md_.occupancy_buffer_[toAddress(id)] > mp_.min_occupancy_log_ ? 1 : 0;
}

inline bool GridMap::isInMap(const Eigen::Vector3d& pos) {
  if (pos(0) < mp_.map_min_boundary_(0) + 1e-4 || pos(1) < mp_.map_min_boundary_(1) + 1e-4 ||
      pos(2) < mp_.map_min_boundary_(2) + 1e-4) {
    // cout << "less than min range!" << endl;
    return false;
  }
  if (pos(0) > mp_.map_max_boundary_(0) - 1e-4 || pos(1) > mp_.map_max_boundary_(1) - 1e-4 ||
      pos(2) > mp_.map_max_boundary_(2) - 1e-4) {
    return false;
  }
  return true;
}

inline bool GridMap::isInMap(const Eigen::Vector3i& idx) {
  if (idx(0) < 0 || idx(1) < 0 || idx(2) < 0) {
    return false;
  }
  if (idx(0) > mp_.map_voxel_num_(0) - 1 || idx(1) > mp_.map_voxel_num_(1) - 1 ||
      idx(2) > mp_.map_voxel_num_(2) - 1) {
    return false;
  }
  return true;
}

inline void GridMap::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id) {
  for (int i = 0; i < 3; ++i) id(i) = floor((pos(i) - origin()(i)) * mp_.resolution_inv_);
}

inline void GridMap::indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos) {
  for (int i = 0; i < 3; ++i) pos(i) = (id(i) + 0.5) * mp_.resolution_ + origin()(i);
}

inline void GridMap::inflatePoint(const Eigen::Vector3i& pt, int step, vector<Eigen::Vector3i>& pts) {
  int num = 0;

  /* ---------- + shape inflate ---------- */
  // for (int x = -step; x <= step; ++x)
  // {
  //   if (x == 0)
  //     continue;
  //   pts[num++] = Eigen::Vector3i(pt(0) + x, pt(1), pt(2));
  // }
  // for (int y = -step; y <= step; ++y)
  // {
  //   if (y == 0)
  //     continue;
  //   pts[num++] = Eigen::Vector3i(pt(0), pt(1) + y, pt(2));
  // }
  // for (int z = -1; z <= 1; ++z)
  // {
  //   pts[num++] = Eigen::Vector3i(pt(0), pt(1), pt(2) + z);
  // }

  /* ---------- all inflate ---------- */
  for (int x = -step; x <= step; ++x)
    for (int y = -step; y <= step; ++y)
      for (int z = -step; z <= step; ++z) {
        pts[num++] = Eigen::Vector3i(pt(0) + x, pt(1) + y, pt(2) + z);
      }
}

inline double GridMap::getResolution() { return mp_.resolution_; }

#endif
