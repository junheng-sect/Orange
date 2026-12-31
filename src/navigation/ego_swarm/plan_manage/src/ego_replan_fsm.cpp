
#include <plan_manage/ego_replan_fsm.h>
#include <iomanip>
#include <unistd.h>
#include <fstream>
#include <sstream>

namespace ego_planner
{

  // Passive evidence only. The existing nav_status stream still drives the executor.
  void EGOReplanFSM::reportNavFault(const std::string &state, const std::string &reason,
                                    double actual, double limit)
  {
    // Both strings are fixed internal identifiers. Do not serialize "never received" as a gap.
    std::ostringstream out;
    out << std::setprecision(17) << "{\"state\":\"" << state << "\",\"reason\":\"" << reason
        << "\",\"stamp\":" << ros::Time::now().toSec();
    if (actual >= 0.0) out << ",\"actual\":" << actual << ",\"limit\":" << limit;
    out << "}";
    std_msgs::String msg;
    msg.data = out.str();
    nav_fault_pub_.publish(msg);
  }

  void EGOReplanFSM::init(ros::NodeHandle &nh)
  {
    current_wp_ = 0;
    cancel_sub_=nh.subscribe("cancel",1,&EGOReplanFSM::cancelCallback,this);
    arrived_sub_=nh.subscribe("/uav_nav/arrived",1,&EGOReplanFSM::arrivedCallback,this);
    nav_status_pub_=nh.advertise<std_msgs::String>("nav_status",1);
    segment_result_pub_=nh.advertise<std_msgs::String>("segment_result",8);
    nav_fault_pub_=nh.advertise<std_msgs::String>("nav_fault",1);
    odom_pos_.setZero();odom_vel_.setZero();odom_acc_.setZero();odom_orient_.setIdentity();
    flag_escape_emergency_=true;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;

    /*  fsm param  */
    nh.param("fsm/flight_type", target_type_, -1);
    nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);
    nh.param("fsm/thresh_no_replan_meter", no_replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizen_, -1.0);
    nh.param("fsm/planning_horizen_time", planning_horizen_time_, -1.0);
    double collision_period_s;
    if (!nh.getParam("fsm/collision_period_s", collision_period_s) ||
        !nh.getParam("fsm/collision_step_s", collision_step_s_) ||
        !nh.getParam("fsm/emergency_time", emergency_time_) ||
        !(collision_step_s_ > 0 && collision_step_s_ <= collision_period_s && collision_period_s < emergency_time_))
      throw std::invalid_argument("invalid collision timing");

    // The gateway can verify local exit even if this process cannot send a final status.
    std::string boot;
    if (std::ifstream("/proc/sys/kernel/random/boot_id") >> boot) {
      nav_process_pub_ = nh.advertise<std_msgs::String>("/uav_nav/planner_process", 1, true);
      std_msgs::String process;
      process.data = boot + " " + std::to_string(getpid());
      nav_process_pub_.publish(process);
    }
    nh.param("fsm/odom_age_s", odom_age_s_, 0.3);
    nh.param("fsm/waypoint_m", waypoint_m_, 0.15);
    nh.param("fsm/settled_mps", settled_mps_, 0.1);
    nh.param("fsm/start_drift_m", start_drift_m_, 0.1);
    nh.param("fsm/short_leg_m", short_leg_m_, 0.2);
    nh.param("fsm/max_path_goals", max_path_goals_, 50);
    nh.param("fsm/future_s", future_s_, 0.05);
    nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    // A short run of failures is retried every 10 ms tick (random init often succeeds quickly).
    // Past that the map only changes with each cloud (10 Hz); retrying every tick on an unchanged map
    // repeats the same failure, burns about one core and floods /rosout.
    nh.param("fsm/fail_fast_retries", fail_fast_retries_, 10);
    nh.param("/uav_nav/config/allow_short_goals", allow_short_goals_, false);
    nh.param("fsm/fail_retry_interval", fail_retry_interval_, 0.1);

    have_trigger_ = !flag_realworld_experiment_;

    nh.param("fsm/waypoint_num", waypoint_num_, -1);
    for (int i = 0; i < waypoint_num_; i++)
    {
      nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new EGOPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);
    if(grid()->rolling() && target_type_!=TARGET_TYPE::HOVER_SEGMENT)
      throw std::invalid_argument("滚动窗口仅支持悬停航段");
    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    /* callback */
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &EGOReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(collision_period_s), &EGOReplanFSM::checkCollisionCallback, this);

    odom_sub_ = nh.subscribe("odom_world", 1, &EGOReplanFSM::odometryCallback, this);

    bspline_pub_ = nh.advertise<traj_utils::Bspline>("planning/bspline", 10);
    data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("planning/data_display", 100);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      double yaw_rate_deg;
      nh.param("/uav_nav/config/yaw_rate_deg", yaw_rate_deg, 10.0);
      path_yaw_rate_ = yaw_rate_deg * std::acos(-1.0) / 180.0;
      path_sub_ = nh.subscribe("/uav_nav/planner_path", 1, &EGOReplanFSM::pathCallback, this);
      path_start_sub_ = nh.subscribe("/uav_nav/path_start", 1, &EGOReplanFSM::pathStartCallback, this);
      path_traj_pub_ = nh.advertise<traj_utils::PathTrajectory>("/uav_nav/path_trajectory", 2);
      waypoint_sub_ = nh.subscribe("/move_base_simple/goal", 1, &EGOReplanFSM::waypointCallback, this);
    }
    else if (target_type_ == TARGET_TYPE::HOVER_SEGMENT)
    {
      if(grid()->rolling() && (!nh.getParam("/uav/_ego/config/planner_timeout_s",response_s_) ||
          !(response_s_>0 && std::isfinite(response_s_))))
        throw std::invalid_argument("缺少控制响应时间");
      waypoint_sub_ = nh.subscribe("segment", 1, &EGOReplanFSM::segmentCallback, this);
      // 标准段、返顶及其他任务使用原始参数。只有专用的同列升降输入可以换档。
      const auto &pp = planner_manager_->pp_;
      base_limits_ = {pp.max_vel_, pp.max_acc_, pp.max_vel_z_, pp.max_acc_z_};
      const bool enabled = nh.param("fsm/row_enabled", false);
      const int level = nh.param("fsm/row_level", 0);
      const bool velocity_only = nh.param("fsm/row_velocity_only", false);
      const bool z_only = nh.param("fsm/row_z_only", false);
      if (level < 0 || level > 4 || (!enabled && (level || velocity_only)) ||
          (z_only && (!enabled || level != 2 || velocity_only)))
        throw std::invalid_argument("MN 升降档位无效");
      const double v_scale = 1.0 + 0.25 * level;
      const double a_scale = velocity_only ? 1.0 : v_scale;
      row_limits_ = {z_only ? base_limits_.v : base_limits_.v * v_scale,
                     z_only ? base_limits_.a : base_limits_.a * a_scale,
                     base_limits_.vz * v_scale, base_limits_.az * a_scale};
      if(grid()->rolling()) {
        const auto& lim=enabled ? row_limits_:base_limits_;
        const double speed=std::max(lim.v,lim.vz);
        const double brake=std::min(lim.a,lim.az);
        if(!(brake>0 && speed>0) || !grid()->inWindow(Eigen::Vector3d::Zero(),
           planning_horizen_+speed*response_s_+speed*speed/(2*brake)))
          throw std::invalid_argument("滚动窗口不能覆盖本趟前瞻与制动距离");
      }
      if (enabled)
        row_sub_ = nh.subscribe("row_segment", 1, &EGOReplanFSM::rowCallback, this);
      // 发布实际使用值供底座交叉验证，不能仅核对 launch 传入值。
      XmlRpc::XmlRpcValue profile;
      profile["enabled"] = enabled;
      profile["level"] = level;
      profile["velocity_only"] = velocity_only;
      profile["z_only"] = z_only;
      profile["max_vel"] = row_limits_.v;
      profile["max_acc"] = row_limits_.a;
      profile["max_vel_z"] = row_limits_.vz;
      profile["max_acc_z"] = row_limits_.az;
      nh.setParam("row_profile", profile);
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &EGOReplanFSM::triggerCallback, this);

      ROS_INFO("Wait for 1 second.");
      int count = 0;
      while (ros::ok() && count++ < 1000)
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      ROS_WARN("Waiting for trigger from [n3ctrl] from RC");

      while (ros::ok() && (!have_odom_ || !have_trigger_))
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      readGivenWps();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << '\n';
  }

  void EGOReplanFSM::readGivenWps()
  {
    if (waypoint_num_ <= 0)
    {
      ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];

      // end_pt_ = wps_.back();
    }

    // bool success = planner_manager_->planGlobalTrajWaypoints(
    //   odom_pos_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
    //   wps_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    // plan first global waypoint
    wp_id_ = 0;
    planNextWaypoint(wps_[wp_id_]);

    // if (success)
    // {

    //   /*** display ***/
    //   constexpr double step_size_t = 0.1;
    //   int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    //   std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    //   for (int i = 0; i < i_end; i++)
    //   {
    //     gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    //   }

    //   end_vel_.setZero();
    //   have_target_ = true;
    //   have_new_target_ = true;

    //   /*** FSM ***/
    //   // if (exec_state_ == WAIT_TARGET)
    //   //changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    //   // trigger_ = true;
    //   // else if (exec_state_ == EXEC_TRAJ)
    //   //   changeFSMExecState(REPLAN_TRAJ, "TRIG");

    //   // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
    //   ros::Duration(0.001).sleep();
    //   visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    //   ros::Duration(0.001).sleep();
    // }
    // else
    // {
    //   ROS_ERROR("Unable to generate global trajectory!");
    // }
  }

  void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
  {
    const bool held = target_type_ == TARGET_TYPE::HOVER_SEGMENT;
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    const bool success = planner_manager_->planGlobalTraj(
        held ? init_pt_ : odom_pos_, held ? zero : odom_vel_, zero, next_wp, zero, zero);

    // visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {
      end_pt_ = next_wp;

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      if(held) result("OPTIMIZATION_FAILED");
      ROS_ERROR("Unable to generate global trajectory!");
    }
  }

  void EGOReplanFSM::cancelCallback(const std_msgs::EmptyConstPtr&)
  {
    rejected_=false;
    if (target_type_ == TARGET_TYPE::HOVER_SEGMENT)
      segment_stamp_ = ros::Time::now();
    // Mission can settle within its 15 cm tolerance before the spline's exact
    // endpoint. Preserve an explicitly confirmed arrival across either ordering
    // of its arrived/cancel publications; an unrelated cancellation clears it.
    if (exec_state_ != WAIT_TARGET &&
        (arrived_wall_.isZero() || (ros::WallTime::now()-arrived_wall_).toSec()>0.3))
      have_completed_anchor_ = false;
    have_target_=false;have_trigger_=false;have_new_target_=false;
    short_goal_ = false;
    if (path_mode_)
      path_identity_.path_stamp = ros::Time::now();
    path_mode_ = path_pending_ = path_next_ready_ = false;
    path_handoff_ = ros::Time(0);
    exec_state_=WAIT_TARGET;planner_manager_->local_data_.start_time_=ros::Time(0);
  }

  void EGOReplanFSM::arrivedCallback(const std_msgs::EmptyConstPtr&)
  {
    auto &info = planner_manager_->local_data_;
    if (!have_requested_goal_ || !have_odom_ || info.traj_id_ <= 0 || info.duration_ <= 0.0 ||
        (ros::WallTime::now()-odom_wall_).toSec()>odom_age_s_ ||
        (odom_pos_-requested_goal_).norm()>waypoint_m_ || odom_vel_.norm()>settled_mps_ ||
        (info.position_traj_.evaluateDeBoorT(info.duration_)-requested_goal_).norm()>1e-6)
      return;
    arrived_wall_ = ros::WallTime::now();
    completed_anchor_ = requested_goal_;
    have_completed_anchor_ = true;
  }

  void EGOReplanFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << '\n';
    init_pt_ = odom_pos_;
  }

  void EGOReplanFSM::result(const std::string& code,const Eigen::Vector3d* blocked)
  {
    if(target_type_!=TARGET_TYPE::HOVER_SEGMENT || rejected_ || !grid()->segmentFeedback()) return;
    const bool reject=code!="ACCEPTED";
    std::ostringstream json;
    json<<std::setprecision(15)<<"{\"sec\":"<<segment_stamp_.sec<<",\"nsec\":"<<segment_stamp_.nsec
        <<",\"row\":"<<(row_request_?"true":"false")<<",\"code\":\""<<code<<"\",\"phase\":"<<int(exec_state_);
    auto point=[&](const char* name,const Eigen::Vector3d& p) {
      if(p.allFinite()) json<<",\""<<name<<"\":["<<p.x()<<","<<p.y()<<","<<p.z()<<"]";
    };
    if(!reject && grid()->rolling())
      json<<",\"pending_verification\":"<<(grid()->inWindow(request_goal_)?"false":"true");
    if(have_odom_) point("measured",odom_pos_);
    point("start",request_start_);
    point("goal",request_goal_);
    if(blocked) json<<grid()->evidence(*blocked);
    json<<"}";
    std_msgs::String msg;
    msg.data=json.str();
    segment_result_pub_.publish(msg);
    if(reject) {
      rejected_=true;
      have_target_=have_trigger_=have_new_target_=false;
      exec_state_=WAIT_TARGET;
      nav_fault_pub_.publish(msg);
      ROS_WARN_STREAM("EGO 航段拒绝 "<<msg.data);
    }
  }

  bool EGOReplanFSM::verifiedSpline()
  {
    auto map=grid();
    if(!map->rolling()) return true;
    auto& info=planner_manager_->local_data_;
    const auto& pp=planner_manager_->pp_;
    if(map->getOdomDepthTimeout()) { result("MAP_STALE");return false; }
    const int steps=std::max(1,int(ceil(info.duration_/collision_step_s_)));
    for(int i=0;i<=steps;++i) {
      const double t=info.duration_*i/steps;
      const Eigen::Vector3d p=info.position_traj_.evaluateDeBoorT(t);
      const double v=std::max(odom_vel_.norm(),info.velocity_traj_.evaluateDeBoorT(t).norm());
      const double d=v*response_s_+v*v/(2*std::min(pp.max_acc_,pp.max_acc_z_));
      if(!std::isfinite(d) || !map->inWindow(p,d) || map->getInflateOccupancy(p)!=0) {
        result(map->inWindow(p,d)?map->reason(p,"PATH_BLOCKED"):"MAP_UNKNOWN",&p);
        return false;
      }
    }
    return true;
  }

  // Preserve the measured pose and check every voxel between it and the held command.
  bool EGOReplanFSM::clearHandoff(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    auto map = planner_manager_->grid_map_;
    if(map->getInflateOccupancy(from)!=0) { blocked_=from;return false; }
    if(map->getInflateOccupancy(to)!=0) { blocked_=to;return false; }
    const Eigen::Vector3d lo = from.cwiseMin(to), hi = from.cwiseMax(to);
    Eigen::Vector3i first, last;
    map->posToIndex(lo, first);
    map->posToIndex(hi, last);
    for (int x = first.x(); x <= last.x(); ++x)
      for (int y = first.y(); y <= last.y(); ++y)
        for (int z = first.z(); z <= last.z(); ++z)
        {
          Eigen::Vector3d p;
          map->indexToPos(Eigen::Vector3i(x, y, z), p);
          blocked_=p.cwiseMax(lo).cwiseMin(hi);
          if (map->getInflateOccupancy(blocked_) != 0)
            return false;
        }
    return true;
  }

  void EGOReplanFSM::segmentCallback(const geometry_msgs::PoseArrayConstPtr &msg)
  {
    acceptSegment(msg, false);
  }

  void EGOReplanFSM::rowCallback(const geometry_msgs::PoseArrayConstPtr &msg)
  {
    acceptSegment(msg, true);
  }

  void EGOReplanFSM::acceptSegment(const geometry_msgs::PoseArrayConstPtr &msg, bool row)
  {
    if (msg->header.frame_id != "uav_odom" || msg->poses.size() != 2 ||
        msg->header.stamp <= segment_stamp_)
      return;
    auto map = planner_manager_->grid_map_;
    map->beginRead();
    const auto &p = msg->poses.front().position;
    const auto &q = msg->poses.back().position;
    const Eigen::Vector3d start(p.x,p.y,p.z),goal(q.x,q.y,q.z);
    if(!start.allFinite() || !goal.allFinite() || exec_state_!=WAIT_TARGET) return;
    if(map->segmentFeedback()) segment_stamp_=msg->header.stamp;
    sent_spline_=false;
    request_start_=start;request_goal_=goal;row_request_=row;rejected_=false;
    if(!have_odom_ || map->getOdomDepthTimeout()) {
      result("MAP_STALE");
      ROS_WARN("EGO 未接收悬停段，里程计或地图未就绪");
      return;
    }
    const bool short_segment=(goal-start).norm()<short_leg_m_;
    std::string why;
    if(!clearHandoff(odom_pos_,start)) why=map->reason(blocked_,"START_OCCUPIED");
    else if((!map->rolling() || map->inWindow(goal)) && map->getInflateOccupancy(goal)!=0) {
      blocked_=goal;why=map->reason(goal,"GOAL_OCCUPIED");
    } else if(short_segment && !clearHandoff(start,goal)) why=map->reason(blocked_,"PATH_BLOCKED");
    else if(map->rolling() && !map->globalClear(start,goal,blocked_))
      why=map->reason(blocked_,"PATH_BLOCKED");
    if(!why.empty()) {
      result(why,&blocked_);
      ROS_WARN_STREAM("EGO 悬停段未通过膨胀图检查，实测 [" << odom_pos_.transpose()
                      << "] m，指令 [" << start.transpose() << "] m，目标 [" << goal.transpose()
                      << "] m，三点占用值 " << map->getInflateOccupancy(odom_pos_) << ", "
                      << map->getInflateOccupancy(start) << ", " << map->getInflateOccupancy(goal));
      return;
    }
    // 同列仅加快 Z 时，水平限值相同。每个受理段都要重新选择，段内重规划沿用该选择。
    if (row_limits_.v != base_limits_.v || row_limits_.vz != base_limits_.vz)
      planner_manager_->selectMotionLimits(row && !short_segment ? row_limits_ : base_limits_);
    segment_stamp_ = msg->header.stamp;
    init_pt_ = start;
    have_trigger_ = true;
    plan_fail_count_ = 0;
    short_goal_ = short_segment;
    result("ACCEPTED");
    planner_manager_->local_data_.start_time_ = ros::Time(0);
    if (short_goal_)
      startShortGoal(start, goal);
    else
      planNextWaypoint(goal);
  }

  void EGOReplanFSM::startShortGoal(const Eigen::Vector3d &start, const Eigen::Vector3d &goal)
  {
    have_completed_anchor_ = false;
    planner_manager_->planShortGoal(start, goal);
    end_pt_ = local_target_pt_ = goal;
    end_vel_.setZero();
    local_target_vel_.setZero();
    have_target_ = flag_escape_emergency_ = true;
    have_new_target_ = false;
    publishLocalTrajectory();
    changeFSMExecState(EXEC_TRAJ, "SHORT_GOAL");
  }

  void EGOReplanFSM::invalidateShortGoal()
  {
    cancelCallback(std_msgs::EmptyConstPtr());
    if (target_type_ == TARGET_TYPE::HOVER_SEGMENT)
    {
      // 执行器已缓存样条，单独清除规划器目标无法停车。持续发状态 5，等执行器制动并取消。
      flag_escape_emergency_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }
  }

  void EGOReplanFSM::waypointCallback(const geometry_msgs::PoseStampedPtr &msg)
  {

    cout << "Triggered!" << '\n';
    // trigger_ = true;
    init_pt_ = odom_pos_;

    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    if(msg->header.frame_id!="uav_odom" || !end_wp.allFinite() || !have_odom_ || planner_manager_->grid_map_->getOdomDepthTimeout() || planner_manager_->grid_map_->getInflateOccupancy(end_wp)!=0) return;
    path_mode_ = path_pending_ = path_next_ready_ = false;
    path_handoff_ = ros::Time(0);
    have_trigger_=true;
    plan_fail_count_=0; // a new goal starts with fast retries again
    requested_goal_ = end_wp; have_requested_goal_ = true;
    arrived_wall_ = ros::WallTime();

    short_goal_ = allow_short_goals_ && (odom_pos_ - end_wp).norm() < 0.2;
    if (short_goal_) {
      if (exec_state_ != WAIT_TARGET || odom_vel_.norm() > 0.05 ||
          (ros::WallTime::now() - odom_wall_).toSec() > odom_age_s_)
        return;
      startShortGoal(odom_pos_, end_wp);
      return;
    }

    if (have_completed_anchor_ && exec_state_ == WAIT_TARGET &&
        (end_wp - completed_anchor_).norm() <= 1e-6 &&
        (odom_pos_ - end_wp).norm() <= waypoint_m_ && odom_vel_.norm() <= settled_mps_ &&
        (ros::WallTime::now() - odom_wall_).toSec() <= odom_age_s_)
    {
      // Position stays at the last completed reference; the executor owns yaw.
      // Use a fresh trajectory id and the normal validation/heartbeat path.
      planner_manager_->holdPosition(end_wp);
      end_pt_ = local_target_pt_ = end_wp;
      end_vel_.setZero(); local_target_vel_.setZero();
      have_target_ = true; have_new_target_ = false;
      flag_escape_emergency_ = true;
      publishLocalTrajectory();
      changeFSMExecState(EXEC_TRAJ, "HOLD_GOAL");
      return;
    }
    have_completed_anchor_ = false;
    planNextWaypoint(end_wp);
  }

  void EGOReplanFSM::pathCallback(const nav_msgs::PathConstPtr &path)
  {
    const auto &header = path->header;
    const double age = (ros::Time::now() - header.stamp).toSec();
    if (header.frame_id != "uav_odom" || age < -future_s_ || age > odom_age_s_ ||
        header.stamp <= path_identity_.path_stamp || exec_state_ != WAIT_TARGET ||
        !have_odom_ || odom_vel_.norm() > settled_mps_ || path->poses.size() < 2 ||
        path->poses.size() > static_cast<size_t>(max_path_goals_) || planner_manager_->grid_map_->getOdomDepthTimeout())
      return;

    std::vector<Eigen::Vector3d> points;
    Eigen::Vector3d prev = odom_pos_;
    for (const auto &pose : path->poses)
    {
      const auto &p = pose.pose.position;
      Eigen::Vector3d point(p.x, p.y, p.z);
      if (!point.allFinite() || (point - prev).norm() < short_leg_m_)
        return;
      points.push_back(point);
      prev = point;
    }
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    short_goal_ = false;
    if (!planner_manager_->planGlobalTrajWaypoints(odom_pos_, zero, zero, points, zero, zero, 1.35))
      return;

    path_identity_.path_seq = header.seq;
    path_identity_.path_stamp = header.stamp;
    path_mode_ = true;
    path_pending_ = path_next_ready_ = false;
    path_handoff_ = ros::Time(0);
    requested_goal_ = end_pt_ = points.back();
    end_vel_.setZero();
    have_requested_goal_ = have_target_ = have_trigger_ = have_new_target_ = true;
    have_completed_anchor_ = false;
    arrived_wall_ = ros::WallTime(0);
    plan_fail_count_ = 0;
    changeFSMExecState(GEN_NEW_TRAJ, "PATH");
  }

  void EGOReplanFSM::pathStartCallback(const traj_utils::PathStartConstPtr &ack)
  {
    auto &info = planner_manager_->local_data_;
    if (!path_pending_ || !have_target_ || exec_state_ != EXEC_TRAJ ||
        ack->path_stamp != path_identity_.path_stamp || ack->path_seq != path_identity_.path_seq ||
        ack->trajectory_id != info.traj_id_ || planner_manager_->grid_map_->getOdomDepthTimeout() ||
        (ros::WallTime::now() - odom_wall_).toSec() > odom_age_s_ ||
        odom_vel_.norm() > settled_mps_)
      return;
    if ((info.start_pos_ - odom_pos_).norm() > start_drift_m_)
      ROS_WARN_THROTTLE(2.0, "[WARN][P19] drift during path alignment");

    path_pending_ = false;
    info.start_time_ = ros::Time::now();
    publishLocalTrajectory();
  }

  void EGOReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    if(msg->header.frame_id!="uav_odom" || msg->header.stamp<=odom_stamp_) return;
    Eigen::Quaterniond q(msg->pose.pose.orientation.w,msg->pose.pose.orientation.x,msg->pose.pose.orientation.y,msg->pose.pose.orientation.z);
    if(!q.coeffs().allFinite() || std::abs(q.norm()-1.0)>0.001) return;
    odom_stamp_=msg->header.stamp;odom_wall_=ros::WallTime::now();
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    odom_vel_=q*odom_vel_; // Standard Odometry twist is expressed in child_frame.
    if(!odom_vel_.allFinite() || !odom_pos_.allFinite()) {have_odom_=false;return;}

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const traj_utils::BsplinePtr &msg)
  {
    size_t id = msg->drone_id;
    if ((int)id == planner_manager_->pp_.drone_id)
      return;

    if (abs((ros::Time::now() - msg->start_time).toSec()) > 0.25)
    {
      ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs",
                msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      return;
    }

    /* Fill up the buffer */
    if (planner_manager_->swarm_trajs_buf_.size() <= id)
    {
      for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
      {
        OneTrajDataOfSwarm blank;
        blank.drone_id = -1;
        planner_manager_->swarm_trajs_buf_.push_back(blank);
      }
    }

    /* Test distance to the agent */
    Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
    Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
    Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
    Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
    if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
    {
      planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
      return; // if the current drone is too far to the received agent.
    }

    /* Store data */
    Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t j = 0; j < msg->knots.size(); ++j)
    {
      knots(j) = msg->knots[j];
    }
    for (size_t j = 0; j < msg->pos_pts.size(); ++j)
    {
      pos_pts(0, j) = msg->pos_pts[j].x;
      pos_pts(1, j) = msg->pos_pts[j].y;
      pos_pts(2, j) = msg->pos_pts[j].z;
    }

    planner_manager_->swarm_trajs_buf_[id].drone_id = id;

    if (msg->order % 2)
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
    }
    else
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
    }

    UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
    pos_traj.setKnot(knots);
    planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

    planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

    planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;
    // planner_manager_->swarm_trajs_buf_[id].start_time_ = ros::Time::now(); // Un-reliable time sync

    /* Check Collision */
    if (planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  void EGOReplanFSM::swarmTrajsCallback(const traj_utils::MultiBsplinesPtr &msg)
  {

    multi_bspline_msgs_buf_.traj.clear();
    multi_bspline_msgs_buf_ = *msg;

    // cout << "\033[45;33mmulti_bspline_msgs_buf.drone_id_from=" << multi_bspline_msgs_buf_.drone_id_from << " multi_bspline_msgs_buf_.traj.size()=" << multi_bspline_msgs_buf_.traj.size() << "\033[0m" << endl;

    if (!have_odom_)
    {
      ROS_ERROR("swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      ROS_ERROR("Wrong trajectory size! msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    if (msg->traj[0].order != 3) // only support B-spline order equals 3.
    {
      ROS_ERROR("Only support B-spline order equals 3.");
      return;
    }

    // Step 1. receive the trajectories
    planner_manager_->swarm_trajs_buf_.clear();
    planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

    for (size_t i = 0; i < msg->traj.size(); i++)
    {

      Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
      Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
      Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
        continue;
      }

      Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
      Eigen::VectorXd knots(msg->traj[i].knots.size());
      for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
      {
        knots(j) = msg->traj[i].knots[j];
      }
      for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
        pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
        pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[i].drone_id = i;

      if (msg->traj[i].order % 2)
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
      }

      // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
      UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
    }

    have_recv_pre_agent_ = true;
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    if (pre_s != int(new_state))
      cout << "[" << pos_call << "]: from " << state_str[pre_s] << " to " << state_str[int(new_state)] << '\n';
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    ROS_DEBUG("[FSM]: state: %s", state_str[int(exec_state_)].c_str());
  }

  void EGOReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    grid()->beginRead();
    exec_timer_.stop(); // To avoid blockage

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        ROS_DEBUG("no odom.");
      if (!have_target_)
        ROS_DEBUG("wait for goal or trigger.");
      fsm_num = 0;
    }

    std_msgs::String nav;
    if(rejected_) {
      exec_state_=WAIT_TARGET;
      have_target_=have_trigger_=false;
    }
    nav.data=rejected_ && sent_spline_ ? "5" : std::to_string(int(exec_state_));
    if(!grid()->mapBusy()) nav_status_pub_.publish(nav);
    if(have_target_ && ((ros::WallTime::now()-odom_wall_).toSec()>planner_manager_->grid_map_->getOdomDepthTimeoutSec() || planner_manager_->grid_map_->getOdomDepthTimeout())) {
      have_target_=false;have_trigger_=false;exec_state_=WAIT_TARGET;
      const double timeout = planner_manager_->grid_map_->getOdomDepthTimeoutSec();
      const double gap = (ros::WallTime::now() - odom_wall_).toSec();
      if (odom_wall_.isZero()) reportNavFault("FAULT", "no_odom", -1., timeout);
      else if (gap > timeout) reportNavFault("FAULT", "planner_odom", gap, timeout);
      else {
        double age = -1.;
        const auto reason = planner_manager_->grid_map_->inputFault(age);
        reportNavFault("FAULT", reason, age, timeout);
      }
      nav.data="FAULT";nav_status_pub_.publish(nav);
    }
    if (path_next_ready_ && have_target_ && ros::Time::now() >= path_next_.start_time_)
    {
      planner_manager_->local_data_ = path_next_;
      path_next_ready_ = false;
      path_handoff_ = ros::Time(0);
    }
    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return;
        // return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return;
      // return;
      else
      {
        // if ( planner_manager_->pp_.drone_id <= 0 )
        // {
        //   changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        // }
        // else
        // {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
        // }
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm
    {
      // cout << "id=" << planner_manager_->pp_.drone_id << " have_recv_pre_agent_=" << have_recv_pre_agent_ << endl;
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (have_odom_ && have_target_ && have_trigger_)
        {
          if (planRetryPending())
            break;
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else
          {
            ROS_ERROR_THROTTLE(1.0, "Failed to generate the first trajectory!!!");
            notePlanFailure();
            changeFSMExecState(SEQUENTIAL_START, "FSM");
          }
        }
        else
        {
          ROS_ERROR_THROTTLE(1.0, "No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      if (planRetryPending())
        break;
      bool success = planFromGlobalTraj(10); // zx-todo
      if (success)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
        publishSwarmTrajs(false);
      }
      else
      {
        if(grid()->segmentFeedback() && target_type_==TARGET_TYPE::HOVER_SEGMENT)
          result("OPTIMIZATION_FAILED");
        else {
          notePlanFailure();
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        }
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planRetryPending())
        break;
      if (planFromCurrentTraj(1))
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishSwarmTrajs(false);
      }
      else
      {
        notePlanFailure();
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      if (path_pending_)
      {
        if ((ros::WallTime::now() - path_candidate_sent_).toSec() >= 0.1)
          publishLocalTrajectory();
        break;
      }
      if (path_next_ready_)
        break;
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      ros::Time time_now = ros::Time::now();
      double t_cur = (time_now - info->start_time_).toSec();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      /* && (end_pt_ - pos).norm() < 0.5 */
      if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
          (wp_id_ < waypoint_num_ - 1) &&
          (end_pt_ - pos).norm() < no_replan_thresh_)
      {
        wp_id_++;
        planNextWaypoint(wps_[wp_id_]);
      }
      else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
      {
        if (t_cur > info->duration_ - 1e-2)
        {
          completed_anchor_ = end_pt_;
          have_completed_anchor_ = true;
          have_target_ = false;
          have_trigger_ = false;

          if (target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;
            planNextWaypoint(wps_[wp_id_]);
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
          // return;
        }
        else if (!short_goal_ && (end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_)
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      else if (t_cur > replan_thresh_)
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (target_type_ != TARGET_TYPE::HOVER_SEGMENT && enable_fail_safe_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);

  force_return:;
    exec_timer_.start();
  }

  bool EGOReplanFSM::planRetryPending()
  {
    return plan_fail_count_ >= fail_fast_retries_ && (ros::WallTime::now() - last_plan_fail_wall_).toSec() < fail_retry_interval_;
  }

  void EGOReplanFSM::notePlanFailure()
  {
    ++plan_fail_count_;
    last_plan_fail_wall_ = ros::WallTime::now();
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) //zx-todo
  {
    // 仅首条轨迹和它的重试从悬停参考静止起步，运动中重规划仍接续原样条。
    const bool held = target_type_ == TARGET_TYPE::HOVER_SEGMENT;
    if(held && !have_odom_) { result("MAP_STALE");return false; }
    if(held && !clearHandoff(odom_pos_,init_pt_)) {
      result(grid()->reason(blocked_,"START_OCCUPIED"),&blocked_);
      return false;
    }
    start_pt_ = held ? init_pt_ : odom_pos_;
    start_vel_ = (held || path_mode_) ? Eigen::Vector3d::Zero().eval() : odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times && !rejected_; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    ros::Time time_now = ros::Time::now();
    path_handoff_ = path_mode_ ? time_now + ros::Duration(0.55) : ros::Time(0);
    double t_cur = ((path_mode_ ? path_handoff_ : time_now) - info->start_time_).toSec();
    if (path_mode_ && t_cur >= info->duration_)
      return false;

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      //changeFSMExecState(EXEC_TRAJ, "FSM");
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  void EGOReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    map->beginRead();
    if (path_pending_ || path_next_ready_ || exec_state_ == WAIT_TARGET || info->start_time_.toSec() < 1e-5)
      return;

    /* ---------- check lost of depth ---------- */
    if(rejected_) return;
    if (map->getOdomDepthTimeout())
    {
      if (short_goal_) {
        invalidateShortGoal();
        return;
      }
      double age = -1.;
      const auto reason = map->inputFault(age);
      reportNavFault("5", reason, age, map->getOdomDepthTimeoutSec());
      ROS_ERROR("Depth Lost! EMERGENCY_STOP");
      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    const double time_step = collision_step_s_;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    Eigen::Vector3d p_cur = info->position_traj_.evaluateDeBoorT(t_cur);
    const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
    double t_cur_global = ros::Time::now().toSec();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (!map->rolling() && t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      bool occ = false;
      const Eigen::Vector3d check=info->position_traj_.evaluateDeBoorT(t);
      if(map->rolling()) {
        const auto& pp=planner_manager_->pp_;
        const double v=std::max(odom_vel_.norm(),info->velocity_traj_.evaluateDeBoorT(t).norm());
        if(!map->inWindow(check,v*response_s_+v*v/(2*std::min(pp.max_acc_,pp.max_acc_z_)))) {
          result("MAP_UNKNOWN",&check);
          return;
        }
      }
      occ |= map->getInflateOccupancy(check);

      for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
      {
        if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        double t_X = t_cur_global - planner_manager_->swarm_trajs_buf_.at(id).start_time_.toSec();
        Eigen::Vector3d swarm_pridicted = planner_manager_->swarm_trajs_buf_.at(id).position_traj_.evaluateDeBoorT(t_X);
        double dist = (p_cur - swarm_pridicted).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {

        if (short_goal_) {
          // The executor brakes on the invalidated trajectory. Do not use
          // the normal optimizer to detour a short, speed-limited goal.
          invalidateShortGoal();
          return;
        }
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            reportNavFault("5", "collision", t - t_cur, emergency_time_);
            ROS_WARN("Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            notePlanFailure();
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    const double progress = path_mode_ ? planner_manager_->global_data_.last_progress_time_ : 0.;
    LocalTrajData previous;
    if (path_mode_ && !path_handoff_.isZero())
      previous = planner_manager_->local_data_;
    if (path_mode_)
      getPathLocalTarget();
    else
      getLocalTarget();

    const auto plan_start=ros::WallTime::now();
    bool plan_and_refine_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj,
                                        path_mode_ ? path_yaw_rate_ : 0.0, path_handoff_);
    if (path_mode_ && !plan_and_refine_success)
      planner_manager_->global_data_.last_progress_time_ = progress;
    have_new_target_ = false;

    static bool last_refine_success = true;
    if (plan_and_refine_success || last_refine_success)
      cout << "refine_success=" << plan_and_refine_success << '\n';
    last_refine_success = plan_and_refine_success;
    if (plan_and_refine_success)
      plan_fail_count_ = 0;

    if(grid()->timing()) ROS_INFO_STREAM("plan_ms="<<(ros::WallTime::now()-plan_start).toSec()*1000);
    if (plan_and_refine_success)
    {

      auto info = &planner_manager_->local_data_;
      if (path_mode_ && exec_state_ == GEN_NEW_TRAJ)
        path_pending_ = true;
      publishLocalTrajectory();

      /* 2. publish traj to the next drone of swarm */

      /* 3. publish traj for visualization */
      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
      if (path_mode_ && !path_handoff_.isZero())
      {
        path_next_ = *info;
        path_next_ready_ = true;
        *info = previous;
      }
    }

    return plan_and_refine_success;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
  {
    return; // Single-agent integration does not advertise swarm traffic.
    auto info = &planner_manager_->local_data_;

    traj_utils::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    // cout << knots.transpose() << endl;
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        ROS_ERROR("Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
    }

    /* single-agent disabled */ broadcast_bspline_pub_.publish(bspline);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    publishLocalTrajectory();
    return true;
  }

  void EGOReplanFSM::publishLocalTrajectory()
  {
    auto info = &planner_manager_->local_data_;

    /* publish traj */
    traj_utils::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    if (path_mode_)
    {
      traj_utils::PathTrajectory message;
      message.identity = path_identity_;
      message.identity.trajectory_id = info->traj_id_;
      message.pending_start = path_pending_;
      message.spline = bspline;
      path_traj_pub_.publish(message);
      path_candidate_sent_ = ros::WallTime::now();
      return;
    }
    if(grid()->rolling()) {
      auto fence=grid()->publication();
      if(rejected_ || !verifiedSpline()) return;
      bspline_pub_.publish(bspline);
    } else bspline_pub_.publish(bspline);
    sent_spline_=true;
  }

  void EGOReplanFSM::getPathLocalTarget()
  {
    auto &ref = planner_manager_->global_data_;
    constexpr double dt = 0.08;
    double best = ref.last_progress_time_;
    double best_distance = (ref.getPosition(best) - start_pt_).norm();
    // Find the current projection locally and advance in route order. A
    // spatial search across the whole reference can skip a nearby later bend.
    for (double t = best + dt; t < ref.global_duration_; t += dt)
    {
      const double distance = (ref.getPosition(t) - start_pt_).norm();
      if (distance > best_distance + .08)
        break;
      if (distance < best_distance)
      {
        best = t;
        best_distance = distance;
      }
    }
    ref.last_progress_time_ = best;
    const double horizon = std::max(1.45, planning_horizen_ - 0.25 * plan_fail_count_);
    double length = 0.0;
    Eigen::Vector3d previous = ref.getPosition(best);
    for (double t = best + dt; t < ref.global_duration_; t += dt)
    {
      const Eigen::Vector3d point = ref.getPosition(t);
      length += (point - previous).norm();
      previous = point;
      if (length >= horizon && (point - start_pt_).norm() > .4)
      {
        local_target_pt_ = point;
        local_target_vel_ = ref.getVelocity(t);
        return;
      }
    }
    local_target_pt_ = end_pt_;
    local_target_vel_.setZero();
  }

  void EGOReplanFSM::getLocalTarget()
  {
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // Important cornor case!
        for (; t < planner_manager_->global_data_.global_duration_; t += t_step)
        {
          Eigen::Vector3d pos_t_temp = planner_manager_->global_data_.getPosition(t);
          double dist_temp = (pos_t_temp - start_pt_).norm();
          if (dist_temp < planning_horizen_)
          {
            pos_t = pos_t_temp;
            dist = (pos_t - start_pt_).norm();
            cout << "Escape cornor case \"getLocalTarget\"" << '\n';
            break;
          }
        }
      }

      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    // The loop also exhausts when the final sample lands exactly on the duration.
    // In that case retaining the previous waypoint can make a new leg appear shorter than 0.2 m.
    if (t >= planner_manager_->global_data_.global_duration_)
    {
      local_target_pt_ = end_pt_;
      planner_manager_->global_data_.last_progress_time_ = planner_manager_->global_data_.global_duration_;
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(t);
    }
  }

} // namespace ego_planner
