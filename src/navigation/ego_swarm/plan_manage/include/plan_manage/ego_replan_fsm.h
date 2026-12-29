#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include <nav_msgs/Path.h>
#include <traj_utils/PathTrajectory.h>
#include <sensor_msgs/Imu.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <vector>
#include <visualization_msgs/Marker.h>

#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <traj_utils/Bspline.h>
#include <traj_utils/MultiBsplines.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <traj_utils/DataDisp.h>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>

using std::vector;

namespace ego_planner
{

  class EGOReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP,
      SEQUENTIAL_START
    };
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFENCE_PATH = 3,
      HOVER_SEGMENT = 4
    };

    /* planning utils */
    EGOPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    traj_utils::DataDisp data_disp_;
    traj_utils::MultiBsplines multi_bspline_msgs_buf_;

    /* parameters */
    int target_type_;
    double no_replan_thresh_, replan_thresh_;
    bool allow_short_goals_ = false, short_goal_ = false;
    double waypoints_[50][3];
    int waypoint_num_, wp_id_;
    double planning_horizen_, planning_horizen_time_;
    double emergency_time_, collision_step_s_;
    double odom_age_s_, waypoint_m_, settled_mps_, short_leg_m_, start_drift_m_, future_s_;
    int max_path_goals_;
    bool flag_realworld_experiment_;
    bool enable_fail_safe_;
    double fail_retry_interval_; // min wall-clock gap between planning retries once fail_fast_retries_ is used up
    int fail_fast_retries_;      // consecutive failed ticks still retried every tick
    int plan_fail_count_{0};

    /* planning data */
    bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> wps_;
    int current_wp_;

    bool flag_escape_emergency_;
    bool have_completed_anchor_{false};
    Eigen::Vector3d completed_anchor_;
    bool have_requested_goal_{false};
    Eigen::Vector3d requested_goal_;
    ros::WallTime arrived_wall_;
    void publishLocalTrajectory();
    void pathCallback(const nav_msgs::PathConstPtr &path);
    void pathStartCallback(const traj_utils::PathStartConstPtr &ack);
    ros::Subscriber path_sub_, path_start_sub_;
    ros::Publisher path_traj_pub_;
    traj_utils::PathStart path_identity_;
    bool path_mode_{false};
    bool path_pending_{false};
    double path_yaw_rate_{0.0};
    ros::WallTime path_candidate_sent_;
    ros::Time path_handoff_;
    LocalTrajData path_next_;
    bool path_next_ready_{false};

    /* ROS utils */
    ros::Subscriber cancel_sub_;
    ros::Subscriber arrived_sub_;
    ros::Publisher nav_status_pub_, nav_fault_pub_, nav_process_pub_;
    void reportNavFault(const std::string &state, const std::string &reason, double actual, double limit);
    ros::WallTime odom_wall_;
    ros::WallTime last_plan_fail_wall_;
    ros::Time odom_stamp_;
    void cancelCallback(const std_msgs::EmptyConstPtr&);
    void arrivedCallback(const std_msgs::EmptyConstPtr&);
    ros::NodeHandle node_;
    ros::Timer exec_timer_, safety_timer_;
    ros::Subscriber waypoint_sub_, odom_sub_, swarm_trajs_sub_, broadcast_bspline_sub_, trigger_sub_;
    ros::Publisher replan_pub_, new_pub_, bspline_pub_, data_disp_pub_, swarm_trajs_pub_, broadcast_bspline_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromGlobalTraj(const int trial_times = 1);
    bool planFromCurrentTraj(const int trial_times = 1);
    bool planRetryPending();
    void notePlanFailure();

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void readGivenWps();
    void planNextWaypoint(const Eigen::Vector3d next_wp);
    void getLocalTarget();
    void getPathLocalTarget();

    /* ROS functions */
    void execFSMCallback(const ros::TimerEvent &e);
    void checkCollisionCallback(const ros::TimerEvent &e);
    void waypointCallback(const geometry_msgs::PoseStampedPtr &msg);
    EGOPlannerManager::MotionLimits base_limits_{}, row_limits_{};
    ros::Subscriber row_sub_;
    void segmentCallback(const geometry_msgs::PoseArrayConstPtr &msg);
    void rowCallback(const geometry_msgs::PoseArrayConstPtr &msg);
    void acceptSegment(const geometry_msgs::PoseArrayConstPtr &msg, bool row);
    bool clearHandoff(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    void startShortGoal(const Eigen::Vector3d &start, const Eigen::Vector3d &goal);
    void invalidateShortGoal();
    ros::Time segment_stamp_;
    ros::Publisher segment_result_pub_;
    Eigen::Vector3d request_start_,request_goal_;
    mutable Eigen::Vector3d blocked_;
    double response_s_=0;
    bool sent_spline_=false;
    bool rejected_=false, row_request_=false;
    void result(const std::string& code,const Eigen::Vector3d* blocked=nullptr);
    bool verifiedSpline();
    void triggerCallback(const geometry_msgs::PoseStampedPtr &msg);
    void odometryCallback(const nav_msgs::OdometryConstPtr &msg);
    void swarmTrajsCallback(const traj_utils::MultiBsplinesPtr &msg);
    void BroadcastBsplineCallback(const traj_utils::BsplinePtr &msg);

    bool checkCollision();
    void publishSwarmTrajs(bool startup_pub);

  public:
    EGOReplanFSM(/* args */)
    {
    }
    ~EGOReplanFSM()
    {
    }

    void init(ros::NodeHandle &nh);
    GridMap::Ptr grid() { return planner_manager_->grid_map_; }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner

#endif
