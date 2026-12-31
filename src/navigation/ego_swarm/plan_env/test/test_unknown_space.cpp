#include <gtest/gtest.h>
#include <plan_env/grid_map.h>
#include <fstream>
#include <unistd.h>

// Exercise the actual map policy and CheckTrajectory on a private master, without flight inputs.
class GridMapUnknownSpaceTest : public ::testing::Test {
protected:
  GridMap map;
  void SetUp() override {
    ros::Time::init();
    map.mp_.resolution_ = 0.1;
    map.mp_.resolution_inv_ = 10.;
    map.mp_.map_origin_ = Eigen::Vector3d(-2., -2., -1.);
    map.mp_.map_size_ = Eigen::Vector3d(4., 4., 4.);
    map.mp_.map_min_boundary_ = map.mp_.map_origin_;
    map.mp_.map_max_boundary_ = map.mp_.map_origin_ + map.mp_.map_size_;
    map.mp_.map_voxel_num_ = Eigen::Vector3i(40, 40, 40);
    map.mp_.clamp_min_log_ = -2.;
    map.mp_.min_occupancy_log_ = 1.;
    map.mp_.ground_height_ = -1.;
    map.mp_.virtual_ceil_height_ = 3.;
    map.mp_.odom_depth_timeout_ = 100.;
    map.mp_.frame_id_ = "uav_odom";
    map.md_.occupancy_buffer_.assign(40*40*40, -2.01);
    map.md_.occupancy_buffer_inflate_.assign(40*40*40, 0);
    map.nav_min_ = Eigen::Vector3d(-1.5, -1.5, .4);
    map.nav_max_ = Eigen::Vector3d(1.5, 1.5, 2.5);
    map.nav_radius_ = .4;
    map.nav_half_height_ = .3;
    map.nav_body_xy_ = .27;
    map.nav_body_z_ = .15;
    map.nav_unknown_above_free_ = true;
    map.last_cloud_wall_ = map.last_odom_wall_ = ros::WallTime::now();
  }
  Eigen::Vector3d point(double z) { return Eigen::Vector3d(-.047704, -.333470, z); }
  void evidence(const Eigen::Vector3d& pos, bool occupied, bool inflated) {
    Eigen::Vector3i id; map.posToIndex(pos, id);
    const int adr = map.toAddress(id);
    map.md_.occupancy_buffer_[adr] = occupied ? 2. : -2.;
    map.md_.occupancy_buffer_inflate_[adr] = inflated;
  }
  void groundRays() {
    // Observed free rays under the entire test10 takeoff footprint, near inflated ground.
    for(int x=15;x<=23;++x) for(int y=15;y<=23;++y) {
      const int adr = map.toAddress(Eigen::Vector3i(x,y,10));
      map.md_.occupancy_buffer_[adr] = -2.;
      map.md_.occupancy_buffer_inflate_[adr] = 0;
    }
    evidence(point(.05), false, true);
  }
  traj_utils::CheckTrajectory::Response check() {
    traj_utils::CheckTrajectory::Request req;
    req.path.header.frame_id = "uav_odom";
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x = -.047704;
    pose.pose.position.y = -.033470;
    pose.pose.position.z = .968028;
    req.path.poses.push_back(pose);
    traj_utils::CheckTrajectory::Response res;
    map.checkPath(req,res);
    return res;
  }
  void strict() { map.nav_unknown_above_free_ = false; }
  void compareColumnInflation(int x, int y, int z, int single_layer = -1) {
    map.mp_.map_voxel_num_ = Eigen::Vector3i(x,y,z);
    auto& cells = map.md_.occupancy_buffer_;
    auto& inflated = map.md_.occupancy_buffer_inflate_;
    cells.assign(x*y*z, -2.01);
    inflated.assign(cells.size(), 0);
    if (single_layer >= 0) {
      cells[((x/2)*y+y/2)*z+single_layer] = 2.;
    } else {
      std::mt19937 generator(40);
      for (auto& v : cells) {
        const auto n = generator() % 1000;
        if (n < 2) v = 2.;
        else if (n < 100) v = map.mp_.min_occupancy_log_;
      }
      for (int i : {0,x-1}) for (int j : {0,y-1}) for (int k : {0,z-1})
        cells[(i*y+j)*z+k] = 2.;
    }
    map.column_inflation_ = false;
    map.inflateNavigationMap();
    const auto reference = inflated;
    std::fill(inflated.begin(), inflated.end(), 2);
    map.column_inflation_ = true;
    map.inflateNavigationMap();
    EXPECT_EQ(inflated, reference);
    std::fill(cells.begin(), cells.end(), -2.01);
    map.inflateNavigationMap();
    EXPECT_EQ(std::count(inflated.begin(), inflated.end(), 0), int(inflated.size()));
  }
  void largeHall() {
    const auto path=std::string(__FILE__).substr(0,std::string(__FILE__).find_last_of('/'))+"/large_walls_test.json";
    ros::NodeHandle nh("~large");
    nh.setParam("/uav_nav/config/bounds_min",std::vector<double>{0.,0.,0.});
    nh.setParam("/uav_nav/config/bounds_max",std::vector<double>{200.,100.,11.7});
    nh.setParam("/uav_nav/config/body_half_extent",std::vector<double>{.27,.27,.15});
    nh.setParam("/uav_nav/config/map_id","large");
    nh.setParam("grid_map/frame_id","uav_odom");
    nh.setParam("grid_map/prior_map_sha256",std::string(64,'a'));
    nh.setParam("grid_map/virtual_walls_file",path);
    nh.setParam("grid_map/virtual_walls_sha256","81bfc119f0df76f09d848401c5c73c70f0ed9cb0c1e197746ae876205c9a9333");
    nh.setParam("grid_map/rolling",true);
    nh.setParam("grid_map/incremental",true);
    nh.setParam("grid_map/map_size_x",200.);
    nh.setParam("grid_map/map_size_y",100.);
    nh.setParam("grid_map/map_size_z",13.);
    nh.setParam("grid_map/virtual_ceil_height",12.);
    nh.setParam("grid_map/ground_height",-1.);
    nh.setParam("grid_map/nav_half_height",.3);
    nh.setParam("grid_map/resolution",.1);
    nh.setParam("fsm/planning_horizon",3.);
    nh.setParam("grid_map/skip_pixel",2);
    map.initMap(nh);
    ASSERT_EQ(map.md_.occupancy_buffer_.size(),160u*160*130);
    ASSERT_TRUE(map.projectPrior(Eigen::Isometry3d::Identity()));
    Eigen::Vector3d obstacle;
    EXPECT_TRUE(map.globalClear({2.,2.,2.},{198.,2.,2.},obstacle));
    EXPECT_FALSE(map.globalClear({2.,20.5,2.},{98.,20.5,2.},obstacle));
    EXPECT_LT(obstacle.x(),90.);
    EXPECT_FALSE(map.inWindow({90.,20.,2.}));
    map.slide({90.,20.,2.});
    EXPECT_EQ(map.getInflateOccupancy({89.8,20.3,2.}),1);
    EXPECT_EQ(map.getInflateOccupancy({88.,20.3,2.}),0);
    map.slide({184.,92.,11.});
    EXPECT_EQ(map.getInflateOccupancy({184.,92.,11.6}),1);
    EXPECT_EQ(map.getInflateOccupancy({184.,92.,11.}),0);
    map.slide({2.,2.,2.});
    EXPECT_EQ(map.getInflateOccupancy({2.,2.,2.}),0);
  }
  void compareCounts() {
    const auto n=map.mp_.map_voxel_num_;
    const int r=map.radius_,h=map.height_;
    std::vector<unsigned> counts(map.counts_.size()+map.wide_.size(),0);
    std::vector<char> expected(counts.size(),0);
    for(int x=0;x<n.x();++x) for(int y=0;y<n.y();++y) for(int z=0;z<n.z();++z) {
      int i=map.toAddress(x,y,z);
      if(map.md_.occupancy_buffer_[i]<=map.mp_.min_occupancy_log_) continue;
      for(int a=std::max(0,x-r);a<=std::min(n.x()-1,x+r);++a)
        for(int b=std::max(0,y-r);b<=std::min(n.y()-1,y+r);++b)
          for(int c=std::max(0,z-h);c<=std::min(n.z()-1,z+h);++c) {
            int j=map.toAddress(a,b,c);
            expected[j]=1;
            if(!(map.prior_flags_[i]&GridMap::StaticWall)) ++counts[j];
          }
    }
    ASSERT_EQ(expected,map.md_.occupancy_buffer_inflate_);
    for(size_t i=0;i<counts.size();++i) ASSERT_EQ(counts[i],map.count(i))<<i;
  }

  void randomCounts(int z) {
    map.incremental_=true;
    map.mp_.map_voxel_num_=Eigen::Vector3i(21,19,z);
    const auto size=21*19*z;
    map.md_.occupancy_buffer_.assign(size,-2.);
    map.md_.occupancy_buffer_inflate_.assign(size,0);
    map.prior_flags_.assign(size,GridMap::Seeded);
    map.allocateCounts();
    map.md_.occupancy_buffer_[0]=2.;
    map.inflateNavigationMap();
    compareCounts();
    map.updateCell(Eigen::Vector3i::Zero(),-2.);
    std::mt19937 random(z);
    for(int run=0;run<10;++run) {
      std::vector<Eigen::Vector3i> changed;
      for(int k=0;k<100;++k) {
        Eigen::Vector3i id(random()%21,random()%19,random()%z);
        changed.push_back(id);
        map.updateCell(id,2.);
        map.updateCell(id,2.);
      }
      compareCounts();
      for(const auto& id:changed) map.updateCell(id,1.);
      compareCounts();
    }
  }

  void rollingPrior() {
    using Eigen::Vector3d;
    // 5 cm source with two isolated obstacles, two unknowns and a free path
    // beyond the initial 4 m window. No obstacle is a permanent wall.
    std::string payload(160*80*80,1);
    for (int x:{59,139}) payload[(x*80+41)*80+39]=2;
    for (int x:{15,91}) payload[(x*80+41)*80+39]=0;
    char path[]="/tmp/ego-prior-XXXXXX";
    const int fd=mkstemp(path);
    ASSERT_NE(fd,-1);
    close(fd);
    const std::string sha="dd285664e37e952b36dd10155408619651a4f4c7cf5c278fde6e6ee95b56bcc6";
    {
      std::ofstream file(path,std::ios::binary);
      file<<"EGO_PRIOR_1 uav_map 0.05 -2 -2 -1 160 80 80 "<<std::string(64,'a')
          <<" 6991c01b8d46ab10d998a5001ab365f254e01afea899799e8b9ea87fb0efdfe1";
      for(int i=0;i<4;++i) file<<" "<<std::string(64,'b');
      file<<'\n'<<payload;
    }
    ros::NodeHandle nh("~points");
    map.node_=nh;
    nh.setParam("/uav_nav/config/map_id","test");
    nh.setParam("grid_map/prior_map_sha256",std::string(64,'a'));
    nh.setParam("grid_map/prior_grid_file",std::string(path));
    nh.setParam("grid_map/prior_grid_sha256",std::string(64,'b'));
    nh.setParam("grid_map/virtual_walls_active_sha256","obsolete");
    EXPECT_THROW(map.initPrior(nh),std::runtime_error);
    EXPECT_EQ(nh.param<std::string>("grid_map/prior_grid_active_sha256","missing"),"");
    nh.setParam("grid_map/prior_grid_sha256",sha);
    ASSERT_NO_THROW(map.initPrior(nh));
    unlink(path);
    EXPECT_EQ(nh.param<std::string>("grid_map/prior_grid_active_sha256","missing"),sha);
    EXPECT_EQ(nh.param<std::string>("grid_map/virtual_walls_active_sha256","missing"),"");
    strict();
    map.nav_max_.x()=5.5;
    map.incremental_=map.rolling_=true;
    map.lattice_=map.mp_.map_origin_;
    map.allocateCounts();
    const auto n=map.md_.occupancy_buffer_.size();
    map.mp_.clamp_max_log_=2.;
    map.mp_.unknown_flag_=.01;
    map.mp_.show_occ_time_=false;
    map.mp_.prob_hit_log_=3.;
    map.mp_.prob_miss_log_=-.6;
    map.mp_.max_ray_length_=4.5;
    map.mp_.local_update_range_.setConstant(5.);
    map.md_.count_hit_.assign(n,0);
    map.md_.count_hit_and_miss_.assign(n,0);
    map.md_.flag_rayend_.assign(n,-1);
    map.md_.flag_traverse_.assign(n,-1);
    ASSERT_TRUE(map.projectPrior(Eigen::Isometry3d::Identity()));
    map.prior_grid_.reset();
    map.prior_alignment_ok_=true;
    const Vector3d near(.95,.05,.95), far(4.95,.05,.95), unknown(-1.25,.05,.95);
    Vector3d blocked;
    EXPECT_TRUE(map.globalClear({.05,.95,.95},{5.25,.95,.95},blocked));
    EXPECT_FALSE(map.globalClear({3.25,.05,.95},far,blocked));
    EXPECT_EQ(map.reason(blocked,"PATH_BLOCKED"),"PATH_BLOCKED");
    EXPECT_NE(map.evidence(blocked).find("PriorGrid"),std::string::npos);
    EXPECT_FALSE(map.globalClear({1.55,.05,.95},{3.25,.05,.95},blocked));
    EXPECT_EQ(map.reason(blocked,"PATH_BLOCKED"),"MAP_UNKNOWN");
    EXPECT_EQ(map.getInflateOccupancy(unknown),1);
    EXPECT_FALSE(map.globalClear({.05,.05,.95},near,blocked));
    EXPECT_NE(map.evidence(near).find("PriorGrid"),std::string::npos);
    auto ray=[&](double x) {
      map.md_.proj_points_.assign(1,Vector3d(x,.05,.95));
      map.md_.proj_points_cnt=1;
      map.raycastProcess();
    };
    map.md_.camera_pos_=Vector3d(-1.55,.05,.95);
    for(int i=0;i<5;++i) ray(1.75);
    EXPECT_EQ(map.getInflateOccupancy(unknown),0);
    EXPECT_TRUE(map.globalClear({.05,.05,.95},near,blocked));
    map.slide({.35,.25,1.});
    EXPECT_EQ(map.getInflateOccupancy(near),0);
    compareCounts();
    map.md_.camera_pos_=Vector3d(-.25,.05,.95);
    map.last_odom_stamp_=ros::Time(1,0);
    ray(.95);
    EXPECT_NE(map.evidence(near).find("LiveCloud"),std::string::npos);
    for (const auto& pos:std::vector<Vector3d>{{1.65,-.25,1.},{3.35,.35,1.},{4.85,.15,1.}}) {
      map.slide(pos);
      compareCounts();
    }
    EXPECT_EQ(map.getInflateOccupancy(far),1);
    map.slide(Vector3d::Zero());
    compareCounts();
    EXPECT_EQ(map.getInflateOccupancy(near),1);
    EXPECT_EQ(map.getInflateOccupancy(unknown),1);
    EXPECT_NE(map.evidence(near).find("PriorGrid"),std::string::npos);

    // A newly observed free voxel can have no prior data. The FSM must
    // attribute the older pinned obstacle without inspecting mutable flags.
    map.concurrent_=true;
    ++map.version_;
    map.commit();
    map.fsm_thread_=std::this_thread::get_id();
    map.beginRead();
    EXPECT_EQ(map.lookup(unknown),1);
    EXPECT_EQ(map.lookup(near),1);
    map.fsm_thread_=std::thread::id();
    map.md_.camera_pos_=Vector3d(-1.55,.05,.95);
    for(int i=0;i<5;++i) ray(1.75);
    ++map.version_;
    map.commit();
    map.fsm_thread_=std::this_thread::get_id();
    EXPECT_EQ(map.lookup(unknown),1);
    EXPECT_EQ(map.lookup(near),1);
    EXPECT_NE(map.evidence(near).find("PriorGrid"),std::string::npos);
    map.beginRead();
    EXPECT_EQ(map.lookup(unknown),0);
    EXPECT_EQ(map.lookup(near),0);
    EXPECT_TRUE(map.globalClear({.05,.05,.95},near,blocked));
  }

  void exerciseWalls(bool incremental=false) {
    const auto path = std::string(__FILE__).substr(0,std::string(__FILE__).find_last_of('/')) + "/virtual_walls_test.json";
    const auto sha = "7d46fd6e7014234a4fb3941f58df1c0fdc15d32ec0d5032ffec95497d06d6d9c";
    std::string map_sha(64,'a');
    EXPECT_THROW(plan_env::VirtualWalls(path,sha,"wrong",map_sha), std::runtime_error);
    EXPECT_THROW(plan_env::VirtualWalls(path,map_sha,"rack",map_sha), std::runtime_error);
    ros::NodeHandle nh("~exclusive");
    nh.setParam("grid_map/virtual_walls_file",path);
    nh.setParam("grid_map/prior_grid_file","legacy.bin");
    EXPECT_THROW(map.initPrior(nh),std::runtime_error);
    map.walls_.reset(new plan_env::VirtualWalls(path,sha,"rack",map_sha));
    const auto n = map.md_.occupancy_buffer_.size();
    map.prior_flags_.assign(n,0);
    map.mp_.clamp_max_log_=2.;
    map.mp_.prob_hit_log_=3.;
    map.mp_.prob_miss_log_=-.6;
    map.mp_.max_ray_length_=4.5;
    map.mp_.local_update_range_.setConstant(5.);
    map.md_.count_hit_.assign(n,0);
    map.md_.count_hit_and_miss_.assign(n,0);
    map.md_.flag_rayend_.assign(n,-1);
    map.md_.flag_traverse_.assign(n,-1);
    map.md_.camera_pos_=Eigen::Vector3d(-.65,.05,.95);
    if(incremental) {
      map.incremental_=map.rolling_=true;
      map.lattice_=map.mp_.map_origin_;
      map.allocateCounts();
    }
    ASSERT_TRUE(map.projectPrior(Eigen::Isometry3d::Identity()));
    Eigen::Vector3d wall(.95,.05,.95), near(.65,.05,.95), hit(.05,.05,.95), outside(-1.25,.05,.95);
    EXPECT_EQ(map.getInflateOccupancy(near),1);
    EXPECT_EQ(map.getInflateOccupancy(hit),0);
    map.setOccupancy(outside,0);
    EXPECT_EQ(map.getInflateOccupancy(outside),1);
    auto update = [&](const Eigen::Vector3d& p) {
      map.md_.proj_points_.assign(1,p);
      map.md_.proj_points_cnt=1;
      map.raycastProcess();
      if(!incremental) map.inflateNavigationMap();
    };
    update(hit);
    EXPECT_EQ(map.getOccupancy(hit),1);
    EXPECT_EQ(map.getInflateOccupancy(Eigen::Vector3d(-.25,.05,.95)),1);
    for(int i=0;i<12;++i) update(Eigen::Vector3d(1.35,.05,.95));
    EXPECT_EQ(map.getInflateOccupancy(hit),0);
    map.setOccupancy(wall,0);
    map.resetBuffer();
    EXPECT_EQ(map.getOccupancy(wall),1);
    EXPECT_EQ(map.getInflateOccupancy(near),1);
    if(incremental) {
      map.setOccupancy(hit,1);
      EXPECT_NE(map.evidence(hit).find("dynamic_count"),std::string::npos);
      map.trip_free_seen_.assign(n,1.f);
      for(const auto& c:std::vector<Eigen::Vector3d>{{.3,.2,1.},{-.4,-.3,1.},{.0,.0,1.},
           {3.,3.,1.},{0.,0.,1.},{100.,50.,1.},{200.,100.,1.},{0.,0.,1.}}) {
        map.slide(c);
        compareCounts();
      }
      EXPECT_EQ(map.getInflateOccupancy(hit),0);
      EXPECT_EQ(map.getInflateOccupancy(near),1);
      EXPECT_TRUE(std::all_of(map.trip_free_seen_.begin(),map.trip_free_seen_.end(),
          [](float v){return !std::isfinite(v);}));
      EXPECT_NE(map.evidence(near).find("rack"),std::string::npos);
      map.concurrent_=true;
      map.mp_.show_occ_time_=false;
      map.prior_alignment_ok_=true;
      map.commit();
      map.fsm_thread_=std::this_thread::get_id();
      map.beginRead();
      EXPECT_EQ(map.lookup(hit),0);
      map.updateCell(Eigen::Vector3i(20,20,19),2.);
      ++map.version_;
      map.commit();
      EXPECT_EQ(map.lookup(hit),0);
      map.beginRead();
      EXPECT_EQ(map.lookup(hit),1);
      map.concurrent_=false;
    }
    map.prior_required_=true;
    map.prior_alignment_ok_=false;
    EXPECT_FALSE(check().valid);
  }
  void inflateOnly(const Eigen::Vector3d& pos) {
    Eigen::Vector3i id;map.posToIndex(pos,id);
    map.md_.occupancy_buffer_inflate_[map.toAddress(id)]=1;
  }
};

TEST_F(GridMapUnknownSpaceTest, LargeHallUsesOnlyLocalVolume) { largeHall(); }
TEST_F(GridMapUnknownSpaceTest, IncrementalMatchesRawCounts) {
  for(int z:{1,64,128,129,160}) randomCounts(z);
}
TEST_F(GridMapUnknownSpaceTest, RollingWallsAndSnapshot) { exerciseWalls(true); }
TEST_F(GridMapUnknownSpaceTest, RollingPriorAndSnapshot) { rollingPrior(); }
TEST_F(GridMapUnknownSpaceTest, VirtualWalls) { exerciseWalls(); }

TEST_F(GridMapUnknownSpaceTest, ColumnInflationMatchesOriginalAtEdgesAndAfterClearing) {
  compareColumnInflation(400,200,60);
  compareColumnInflation(13,17,64);
  compareColumnInflation(3,5,1);
}

TEST_F(GridMapUnknownSpaceTest, TallColumnsMatchOriginalAcrossWordBoundary) {
  for (int layer : {0, 60, 61, 62, 63, 64, 65, 66, 67, 127}) {
    SCOPED_TRACE(layer);
    compareColumnInflation(13, 17, 128, layer);
  }
  compareColumnInflation(13, 17, 65);
  compareColumnInflation(400, 170, 70);
  compareColumnInflation(400, 170, 85);
}

TEST(GridMapGeometry, ShiftedRackGridUsesFullHeightAndReportsActualCenter) {
  ros::NodeHandle nh("~rack");
  nh.setParam("/uav_nav/config/bounds_min", std::vector<double>{-9.6, -8.1, -.5});
  nh.setParam("/uav_nav/config/bounds_max", std::vector<double>{29.6, 8.1, 7.2});
  nh.setParam("/uav_nav/config/body_half_extent", std::vector<double>{.27, .27, .15});
  nh.setParam("grid_map/skip_pixel", 2);
  nh.setParam("grid_map/resolution", .1);
  nh.setParam("grid_map/ground_height", -1.);
  nh.setParam("grid_map/virtual_ceil_height", 7.5);
  nh.setParam("grid_map/map_size_x", 40.);
  nh.setParam("grid_map/map_size_y", 17.);
  nh.setParam("grid_map/map_size_z", 8.5);
  nh.setParam("grid_map/map_center_x", 10.);
  nh.setParam("grid_map/column_inflation", true);
  GridMap grid;
  grid.initMap(nh);
  double active;
  ASSERT_TRUE(nh.getParam("grid_map/map_center_x_active", active));
  EXPECT_TRUE(nh.param("grid_map/column_inflation_active", false));
  EXPECT_FALSE(nh.param("grid_map/incremental_active", true));
  EXPECT_FALSE(nh.param("grid_map/rolling_active", true));
  EXPECT_FALSE(nh.param("grid_map/concurrent_active", true));
  EXPECT_FALSE(grid.segmentFeedback());  // 普通柱状任务保持原有回退行为。
  EXPECT_EQ(nh.param("grid_map/column_inflation_layers", 0), 85);
  EXPECT_DOUBLE_EQ(active, 10.);
  EXPECT_EQ(grid.getOrigin(), Eigen::Vector3d(-10., -8.5, -1.));
  Eigen::Vector3i index;
  grid.posToIndex(Eigen::Vector3d(29.95, 8.45, 7.45), index);
  EXPECT_EQ(index, Eigen::Vector3i(399, 169, 84));
  EXPECT_EQ(grid.toAddress(index), 5780000 - 1);
  EXPECT_TRUE(grid.isInMap(index));
  EXPECT_TRUE(grid.isUnknown(index));
  EXPECT_FALSE(grid.isInMap(Eigen::Vector3d(30.01, 0., 0.)));
  EXPECT_FALSE(grid.isInMap(Eigen::Vector3d(-10.01, 0., 0.)));
}

TEST(GridMapGeometry, TooTallColumnsAreRejectedBeforeActivation) {
  ros::NodeHandle nh("~too_tall");
  nh.setParam("/uav_nav/config/bounds_min", std::vector<double>{-1., -1., 0.});
  nh.setParam("/uav_nav/config/bounds_max", std::vector<double>{1., 1., 10.});
  nh.setParam("/uav_nav/config/body_half_extent", std::vector<double>{.27, .27, .15});
  nh.setParam("grid_map/skip_pixel", 2);
  nh.setParam("grid_map/resolution", .1);
  nh.setParam("grid_map/map_size_x", 4.);
  nh.setParam("grid_map/map_size_y", 4.);
  nh.setParam("grid_map/map_size_z", 12.9);
  nh.setParam("grid_map/column_inflation", true);
  GridMap grid;
  EXPECT_THROW(grid.initMap(nh), std::runtime_error);
  EXPECT_FALSE(nh.hasParam("grid_map/column_inflation_active"));
}

TEST_F(GridMapUnknownSpaceTest, FreeRayInGroundInflationDoesNotBlockSky) {
  evidence(point(.05), false, true);
  EXPECT_FALSE(map.isUnknownBlocking(point(.768028)));
}
TEST_F(GridMapUnknownSpaceTest, EntirelyUnobservedColumnStillBlocks) {
  EXPECT_TRUE(map.isUnknownBlocking(point(.768028)));
}
TEST_F(GridMapUnknownSpaceTest, FirstRawObstacleBlocksDespiteFreeRayBelow) {
  evidence(point(.05), false, false);
  evidence(point(.45), true, true);
  EXPECT_TRUE(map.isUnknownBlocking(point(.768028)));
}
TEST_F(GridMapUnknownSpaceTest, StrictIndoorPolicyStillBlocksUnknown) {
  evidence(point(.05), false, false);
  strict();
  EXPECT_TRUE(map.isUnknownBlocking(point(.768028)));
}
TEST_F(GridMapUnknownSpaceTest, QueryInflationStillBlocksCollision) {
  evidence(point(.05), false, true);
  evidence(point(.768028), false, true);
  EXPECT_EQ(map.getInflateOccupancy(point(.768028)),1);
}
TEST_F(GridMapUnknownSpaceTest, RecordedTakeoffFootprintAboveFreeGroundRaysPasses) {
  groundRays();
  const auto res=check();
  EXPECT_TRUE(res.valid) << res.reason;
}
TEST_F(GridMapUnknownSpaceTest, OccupiedTakeoffEnvelopeStillRejected) {
  groundRays();
  evidence(Eigen::Vector3d(-.047704,-.033470,.968028), false, true);
  const auto res=check();
  EXPECT_FALSE(res.valid);
  EXPECT_NE(res.reason.find("occupied inflated footprint"),std::string::npos);
}
TEST_F(GridMapUnknownSpaceTest, MissingFootprintColumnReportsWhyItBlocks) {
  groundRays();
  evidence(point(.05), true, true);
  const auto res=check();
  EXPECT_FALSE(res.valid);
  EXPECT_NE(res.reason.find("raw=occupied"),std::string::npos) << res.reason;
}

TEST_F(GridMapUnknownSpaceTest, KnownCollisionTakesPriorityOverUnknownCenter) {
  // No supporting rays: the centre is unknown as well as inside an observed obstacle's inflation.
  inflateOnly(Eigen::Vector3d(-.047704,-.033470,.968028));
  const auto res=check();
  EXPECT_FALSE(res.valid);
  EXPECT_NE(res.reason.find("occupied inflated footprint"),std::string::npos) << res.reason;
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "grid_map_unknown_space_test",
            ros::init_options::AnonymousName | ros::init_options::NoSigintHandler |
            ros::init_options::NoRosout);
  ::testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
