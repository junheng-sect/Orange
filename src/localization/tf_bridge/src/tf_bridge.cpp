#include "tf_bridge/tf_bridge.hpp"
#include <json/json.h>
#include <sstream>
#include <stdexcept>

namespace tf_bridge {
namespace {
geometry_msgs::TransformStamped edge(const std::string& parent,const std::string& child,
                                    ros::Time stamp,const geometry_msgs::Transform& t) {
  geometry_msgs::TransformStamped out;
  out.header.frame_id=parent;
  out.child_frame_id=child;
  out.header.stamp=stamp;
  out.transform=t;
  return out;
}
}

Bridge::Bridge() {
  ros::NodeHandle p("~");
  std::string expected;
  if (!p.getParam("session",session_) || session_.empty() ||
      !p.getParam("limits/session_id",expected) || session_!=expected ||
      !p.getParam("limits/signature",signature_) || signature_.empty() ||
      !p.getParam("limits/thresholds_sha256",digest_) || digest_.empty() ||
      !p.getParam("limits/localization/future_s",limits_.future) ||
      !p.getParam("limits/localization/odom_timeout_s",limits_.pose) ||
      !p.getParam("limits/localization/reloc_status_s",limits_.reloc) ||
      !p.getParam("limits/stale_s",limits_.status))
    throw std::runtime_error("底座会话或门限快照缺失");
  for (double x : {limits_.pose,limits_.status,limits_.future,limits_.reloc})
    if (!std::isfinite(x) || x<=0) throw std::runtime_error("门限无效");
  slow_.setCallbackQueue(&services_);
  out_.session_id=session_;
  out_.site_signature=signature_;
  out_.thresholds_sha256=digest_;
  status_pub_=nh_.advertise<map_manager::FrameStatus>("/map/frame_status",2);
  config_sub_=nh_.subscribe("/map/site_config",1,&Bridge::configure,this);
  heartbeat_=nh_.createTimer(ros::Duration(.5),[this](const ros::TimerEvent&){status(true);});
}

void Bridge::run() {
  ros::AsyncSpinner worker(1,&services_);
  worker.start();
  ros::spin();  // 所有实时输入及状态变更在同一队列串行执行
}

void Bridge::configure(const Config::ConstPtr& m) {
  if (conflict_ || m->session_id!=session_) return;
  if (!config_) out_.site_id=m->site_id;
  try {
    if (config_) {
      // 重发时 ROS 会重写 Header 序号，只比较快照内容。
      Config repeat=*m;
      repeat.header.seq=config_->header.seq;
      if (*config_==repeat) return;
      throw std::invalid_argument("场地配置冲突");
    }
    if (m->site_signature!=signature_ || m->thresholds_sha256!=digest_)
      throw std::invalid_argument("场地签名或门限冲突");
    if (m->site_id.empty() || m->uav_map_id.empty() || m->uav_map_sha256.empty() ||
        m->header.frame_id!="map" ||
        (m->has_ugv_map && (m->ugv_map_id.empty() || m->ugv_floor_id.empty() ||
                            !std::isfinite(m->ugv_base_height))))
      throw std::invalid_argument("无效场地身份或车体高度");
    // 两端外参均通过校验后才能注册服务、订阅数据或发布静态边。
    uav_=fromTransform(m->map_from_uav_map);
    if (m->has_ugv_map) ugv_=fromTransform(m->map_from_ugv_map);
  } catch (const std::invalid_argument& e) {
    conflict_=true;
    out_.why=std::string("场地配置失效，需停止底座后重启：")+e.what();
    status(true);
    ROS_ERROR_STREAM(out_.why);
    return;
  }
  config_=m;
  std::vector<geometry_msgs::TransformStamped> edges{
    edge("map","uav_map",m->header.stamp,m->map_from_uav_map)};
  const auto tcp = ros::TransportHints().tcpNoDelay();
  if (m->has_ugv_map) {
    edges.push_back(edge("map","ugv_map",m->header.stamp,m->map_from_ugv_map));
    ugv_pub_=nh_.advertise<Pose>("/ugv/pose_map",2);
    twist_pub_=nh_.advertise<geometry_msgs::TwistStamped>("/ugv/twist_map",2);
    health_sub_=nh_.subscribe("/ugv/status",10,&Bridge::health,this,tcp);
    ugv_sub_=nh_.subscribe("/ugv/pose",2,&Bridge::vehicle,this,tcp);
    odom_sub_=nh_.subscribe("/ugv/odom",2,&Bridge::velocity,this,tcp);
  }
  fixed_.sendTransform(edges);
  uav_pub_=nh_.advertise<Pose>("/uav/pose_map",2);
  reloc_sub_=nh_.subscribe("/uav_reloc/status",10,&Bridge::reloc,this,tcp);
  uav_sub_=nh_.subscribe("/uav_reloc/pose",2,&Bridge::aircraft,this,tcp);
  // 注册服务后，两个矩阵及配置均为只读。服务线程不访问实时缓存。
  to_ugv_=slow_.advertiseService("/map/to_ugv",&Bridge::toUGV,this);
  to_uav_=slow_.advertiseService("/map/to_uav",&Bridge::toUAV,this);
  status(true);
}

void Bridge::status(bool force) {
  if (!config_ && !conflict_) return;
  out_.configured=!conflict_;
  if (!limits_.fresh(health_.header.stamp,limits_.status) || conflict_) ugv_ok_=false;
  if (!limits_.fresh(reloc_stamp_,limits_.reloc) || conflict_) uav_ok_=false;
  out_.ugv_pose_valid=ugv_ok_ && limits_.fresh(out_.ugv_pose_stamp,limits_.pose);
  out_.ugv_twist_valid=out_.ugv_pose_valid && health_.odom_fresh &&
                       limits_.fresh(out_.ugv_twist_stamp,limits_.pose);
  out_.uav_pose_valid=uav_ok_ && limits_.fresh(out_.uav_pose_stamp,limits_.pose);
  if (!out_.ugv_pose_valid) out_.ugv_pose_stamp=ros::Time();
  if (!out_.ugv_twist_valid) out_.ugv_twist_stamp=ros::Time();
  if (!out_.uav_pose_valid) out_.uav_pose_stamp=ros::Time();
  if (!out_.ugv_pose_valid || !health_.odom_fresh) twist_error_.clear();
  if (!conflict_) {
    out_.why=config_->has_ugv_map && !out_.ugv_pose_valid ? "等待有效车图、定位和车姿" :
             !twist_error_.empty() ? twist_error_ :
             config_->has_ugv_map && !out_.ugv_twist_valid ? "等待有效轮速" :
             !out_.uav_pose_valid ? "等待有效机图、定位和机姿" : "";
  }
  const std::string key=std::to_string(out_.connection_gen)+
    (out_.ugv_pose_valid?"P":"-")+(out_.ugv_twist_valid?"V":"-")+
    (out_.uav_pose_valid?"A":"-")+out_.why;
  if (force || previous_!=key) {
    previous_=key;
    out_.header.stamp=ros::Time::now();
    out_.header.frame_id="map";
    status_pub_.publish(out_);
  }
}

void Bridge::health(const Health::ConstPtr& h) {
  status();
  if (!health_.header.stamp.isZero() && h->header.stamp<health_.header.stamp) return;
  const bool ok=!conflict_ && limits_.fresh(h->header.stamp,limits_.status) &&
    h->ws_connected && h->location_ok && h->pose_fresh &&
    h->map_id==config_->ugv_map_id && h->floor_id==config_->ugv_floor_id;
  if (!ok || !ugv_ok_ || health_.connection_gen!=h->connection_gen) {
    ugv_after_=ros::Time::now();
    out_.ugv_pose_stamp=out_.ugv_twist_stamp=ros::Time();
  }
  health_=*h;
  out_.connection_gen=h->connection_gen;
  ugv_ok_=ok;
  status();
}

void Bridge::reloc(const std_msgs::String::ConstPtr& msg) {
  status();
  Json::Value s;
  std::istringstream input(msg->data);
  std::string error;
  ros::Time stamp;
  if (Json::parseFromStream(Json::CharReaderBuilder(),input,&s,&error) && s.isObject() &&
      s["valid"]==true && s["state"]=="LOCALIZED" && s["map"]==config_->uav_map_id &&
      s["stamp"].isNumeric() && s["stamp"].asDouble()>0 && s["stamp"].asDouble()<4294967295.)
    stamp.fromSec(s["stamp"].asDouble());
  const bool ok=!conflict_ && limits_.fresh(stamp,limits_.reloc);
  if (!ok || !uav_ok_) {
    uav_after_=ros::Time::now();
    out_.uav_pose_stamp=ros::Time();
  }
  reloc_stamp_=stamp;
  uav_ok_=ok;
  status();
}

void Bridge::vehicle(const Pose::ConstPtr& m) {
  status();
  const auto stamp=m->header.stamp;
  if (!ugv_ok_ || stamp<=ugv_after_ || stamp<=out_.ugv_pose_stamp) return;
  try {
    if (m->header.frame_id!="ugv_map" || !limits_.fresh(stamp,limits_.pose))
      throw std::invalid_argument("车姿坐标或时间无效");
    const auto local=planar(m->pose,config_->ugv_base_height);
    Pose msg;
    msg.header=m->header; msg.header.frame_id="map";
    msg.pose=apply(ugv_,local);
    heading_=msg.pose.orientation;
    geometry_msgs::Transform tf;
    tf.translation.x=local.position.x; tf.translation.y=local.position.y;
    tf.translation.z=local.position.z; tf.rotation=local.orientation;
    moving_.sendTransform(edge("ugv_map","ugv_base",stamp,tf));
    ugv_pub_.publish(msg);
    out_.ugv_pose_stamp=stamp;
  } catch (const std::invalid_argument&) { out_.ugv_pose_stamp=ros::Time(); }
  status();
}

void Bridge::velocity(const nav_msgs::Odometry::ConstPtr& m) {
  status();
  const auto stamp=m->header.stamp;
  if (!out_.ugv_pose_valid || !health_.odom_fresh || stamp<=ugv_after_ || stamp<=out_.ugv_twist_stamp) return;
  try {
    if (m->child_frame_id!="base_footprint")
      throw std::invalid_argument("轮速必须在 base_footprint 车体系");
    if (!limits_.fresh(stamp,limits_.pose) ||
        std::abs((stamp-out_.ugv_pose_stamp).toSec())>limits_.pose)
      throw std::invalid_argument("轮速与车姿不同步");
    geometry_msgs::TwistStamped msg;
    msg.header=m->header; msg.header.frame_id="map";
    msg.twist=rotate(heading_,m->twist.twist);
    twist_pub_.publish(msg);
    out_.ugv_twist_stamp=stamp;
    twist_error_.clear();
  } catch (const std::invalid_argument& e) {
    out_.ugv_twist_stamp=ros::Time();
    twist_error_=e.what();
  }
  status();
}

void Bridge::aircraft(const Pose::ConstPtr& m) {
  status();
  const auto stamp=m->header.stamp;
  if (!uav_ok_ || stamp<=uav_after_ || stamp<=out_.uav_pose_stamp) return;
  try {
    if (m->header.frame_id!="uav_map" || !limits_.fresh(stamp,limits_.pose))
      throw std::invalid_argument("机姿坐标或时间无效");
    Pose msg;
    msg.header=m->header; msg.header.frame_id="map";
    msg.pose=apply(uav_,m->pose);
    uav_pub_.publish(msg);
    out_.uav_pose_stamp=stamp;
  } catch (const std::invalid_argument&) { out_.uav_pose_stamp=ros::Time(); }
  status();
}

bool Bridge::convert(const std::vector<Pose>& in, const Rigid& t, const std::string& frame,
                     std::vector<Pose>& out, std::string& why) {
  try {
    if (conflict_ || in.empty()) throw std::invalid_argument("配置冲突或空请求");
    const Rigid inverse=t.inverse();
    out.reserve(in.size());
    for (const auto& p : in) {
      if (p.header.frame_id!="map") throw std::invalid_argument("输入必须为 map");
      auto q=p;
      q.header.frame_id=frame;
      q.pose=apply(inverse,p.pose);
      out.push_back(q);
    }
    if (conflict_) throw std::invalid_argument("配置已失效");
    return true;
  } catch (const std::invalid_argument& e) {
    out.clear(); why=e.what(); return false;
  }
}

bool Bridge::toUGV(ToUGV::Request& req, ToUGV::Response& rep) {
  if (!config_->has_ugv_map) {
    rep.ok=false; rep.reason="未配置车图";
  } else rep.ok=convert(req.poses,ugv_,"ugv_map",rep.poses,rep.reason);
  return true;
}

bool Bridge::toUAV(ToUAV::Request& req, ToUAV::Response& rep) {
  rep.ok=convert(req.poses,uav_,"uav_map",rep.poses,rep.reason);
  return true;
}
}
