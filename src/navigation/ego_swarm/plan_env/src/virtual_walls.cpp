#include <plan_env/virtual_walls.h>
#include <boost/property_tree/json_parser.hpp>
#include <openssl/sha.h>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <set>
#include <climits>

namespace plan_env {
namespace {
using Tree = boost::property_tree::ptree;
void require(bool ok) {
  if (!ok) throw std::runtime_error("虚拟墙格式、坐标、地图或指纹不符");
}
Eigen::Vector3d vectorOf(const Tree& values, int size = 3) {
  require(values.size() == size_t(size));
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  int i = 0;
  for (const auto& item : values) {
    require(item.first.empty());
    p[i++] = item.second.get_value<double>();
  }
  require(p.allFinite());
  return p;
}
}

VirtualWalls::VirtualWalls(const std::string& path, const std::string& sha,
                           const std::string& map_id, const std::string& map_sha) {
  std::ifstream file(path, std::ios::binary);
  require(file.good());
  std::stringstream stream;
  stream << file.rdbuf();
  const auto bytes = stream.str();
  unsigned char hash[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(bytes.data()), bytes.size(), hash);
  std::ostringstream hex;
  for (auto b : hash) hex << std::hex << std::setw(2) << std::setfill('0') << int(b);
  digest_ = hex.str();
  require(digest_ == sha);
  Tree data;
  boost::property_tree::read_json(stream, data);
  require(data.get<int>("schema") == 1 && data.get<std::string>("frame") == "map" &&
          data.get<std::string>("map_id") == map_id && map_sha.size() == 64 &&
          data.get<std::string>("map_sha256") == map_sha && data.get<bool>("audited"));
  const auto angle = data.get<double>("axis.uav_rotation_deg") * M_PI / 180.;
  axes_.linear() = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  axes_.translation() = vectorOf(data.get_child("axis.offset_m"), 2);
  axes_.translation().z() = data.get<double>("map_from_uav_map.z");
  require(axes_.matrix().allFinite());
  std::set<std::string> ids;
  auto load = [&](const char* key, std::vector<Box>& boxes) {
    for (const auto& item : data.get_child(key)) {
      const auto id = item.second.get<std::string>("id");
      require(item.first.empty() && !id.empty() && ids.insert(id).second);
      Box b(vectorOf(item.second.get_child("lo")), vectorOf(item.second.get_child("hi")));
      require((b.sizes().array() > 0).all());
      boxes.push_back(b);
      if(&boxes==&walls_) ids_.push_back(id);
    }
    require(!boxes.empty());
  };
  load("boxes", walls_);
  load("rooms", rooms_);
}

static int tile(double x) {
  require(std::isfinite(x) && std::abs(x/4)<INT_MAX-1);
  return int(std::floor(x/4));
}

const VirtualWalls::Bin* VirtualWalls::bucket(const Eigen::Vector3d& p) const {
  auto it=bins_.find({tile(p.x()),tile(p.y())});
  return it==bins_.end()?nullptr:&it->second;
}

void VirtualWalls::align(const Eigen::Isometry3d& transform, double resolution) {
  from_odom_ = axes_ * transform;
  // Enclose the complete rotated voxel, including roll and pitch.
  pad_ = from_odom_.linear().cwiseAbs().rowwise().sum() * (resolution / 2);
  bins_.clear();
  for(const auto* boxes : {&walls_,&rooms_}) for(size_t i=0;i<boxes->size();++i) {
    const auto& box=boxes->at(i);
    const Eigen::Vector3d lo=box.min()-pad_,hi=box.max()+pad_;
    for(int x=tile(lo.x());x<=tile(hi.x());++x)
      for(int y=tile(lo.y());y<=tile(hi.y());++y) {
        auto& b=bins_[{x,y}];
        (boxes==&walls_ ? b.walls:b.rooms).push_back(i);
      }
  }
}

PriorCell VirtualWalls::classify(const Eigen::Vector3d& center) const {
  const Eigen::Vector3d c=from_odom_*center;
  const auto* b=bucket(c);
  if(!b) return PriorCell::Unknown;
  const Box voxel(c-pad_,c+pad_);
  for(auto i:b->walls) if(walls_[i].intersects(voxel)) return PriorCell::Occupied;
  for(auto i:b->rooms) if(rooms_[i].contains(voxel)) return PriorCell::Free;
  return PriorCell::Unknown;
}

std::string VirtualWalls::wallId(const Eigen::Vector3d& center) const {
  const Eigen::Vector3d c=from_odom_*center;
  const auto* b=bucket(c);
  if(b) for(auto i:b->walls) if(walls_[i].intersects(Box(c-pad_,c+pad_))) return ids_[i];
  return {};
}

bool VirtualWalls::clearBox(const Eigen::Vector3d& center,const Eigen::Vector3d& pad) const {
  const Eigen::Vector3d c=from_odom_*center, half=pad_+from_odom_.linear().cwiseAbs()*pad;
  const Box body(c-half,c+half);
  const auto* b=bucket(c);
  if(!b) return false;
  for(int x=tile(body.min().x());x<=tile(body.max().x());++x)
    for(int y=tile(body.min().y());y<=tile(body.max().y());++y) {
      auto it=bins_.find({x,y});
      if(it!=bins_.end()) for(auto i:it->second.walls) if(walls_[i].intersects(body)) return false;
    }
  for(auto i:b->rooms) if(rooms_[i].contains(body)) return true;
  return false;
}
}
