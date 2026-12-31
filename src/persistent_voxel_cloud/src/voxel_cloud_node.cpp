#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <std_srvs/Empty.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <unordered_set>

struct Voxel {
  int64_t x, y, z;
  bool operator==(const Voxel& other) const { return x == other.x && y == other.y && z == other.z; }
};
struct VoxelHash {
  size_t operator()(const Voxel& v) const {
    size_t h = std::hash<int64_t>{}(v.x);
    h ^= std::hash<int64_t>{}(v.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    h ^= std::hash<int64_t>{}(v.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};

class VoxelMap {
 public:
  explicit VoxelMap(double voxel_size) : voxel_size_(voxel_size) {}
  static bool coordinates(const sensor_msgs::PointCloud2& msg, sensor_msgs::PointField out[3]) {
    const char* names[] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      auto it = std::find_if(msg.fields.begin(), msg.fields.end(), [&](const sensor_msgs::PointField& f) { return f.name == names[i]; });
      if (it == msg.fields.end() || it->count != 1 ||
          (it->datatype != sensor_msgs::PointField::FLOAT32 && it->datatype != sensor_msgs::PointField::FLOAT64)) return false;
      const uint32_t size = it->datatype == sensor_msgs::PointField::FLOAT32 ? 4 : 8;
      if (it->offset > msg.point_step || size > msg.point_step - it->offset) return false;
      out[i] = *it;
    }
    return true;
  }
  static double readCoordinate(const uint8_t* point, const sensor_msgs::PointField& field, bool big_endian) {
    uint8_t bytes[8];
    const size_t n = field.datatype == sensor_msgs::PointField::FLOAT32 ? 4 : 8;
    std::memcpy(bytes, point + field.offset, n);
    const uint16_t one = 1;
    const bool host_big = *reinterpret_cast<const uint8_t*>(&one) == 0;
    if (big_endian != host_big) std::reverse(bytes, bytes + n);
    if (n == 4) { float value; std::memcpy(&value, bytes, n); return value; }
    double value; std::memcpy(&value, bytes, n); return value;
  }
  bool index(double value, int64_t& result) const {
    const double v = std::floor(value / voxel_size_);
    // Strict bounds avoid converting the rounded double representation of INT64_MAX.
    if (!std::isfinite(v) || v <= static_cast<double>(std::numeric_limits<int64_t>::min()) ||
        v >= static_cast<double>(std::numeric_limits<int64_t>::max())) return false;
    result = static_cast<int64_t>(v);
    return true;
  }
  bool sameLayout(const sensor_msgs::PointCloud2& msg) const {
    if (msg.header.frame_id != cloud_.header.frame_id || msg.point_step != cloud_.point_step ||
        msg.is_bigendian != cloud_.is_bigendian || msg.fields.size() != cloud_.fields.size()) return false;
    for (size_t i = 0; i < msg.fields.size(); ++i) {
      const auto& a = msg.fields[i]; const auto& b = cloud_.fields[i];
      if (a.name != b.name || a.offset != b.offset || a.datatype != b.datatype || a.count != b.count) return false;
    }
    return true;
  }
  void receive(const sensor_msgs::PointCloud2ConstPtr& msg) {
    sensor_msgs::PointField xyz[3];
    const uint64_t row_size = static_cast<uint64_t>(msg->width) * msg->point_step;
    const uint64_t total_size = static_cast<uint64_t>(msg->row_step) * msg->height;
    if (msg->header.frame_id.empty() || !msg->point_step || row_size > msg->row_step ||
        total_size > msg->data.size() || !coordinates(*msg, xyz)) {
      ROS_WARN_THROTTLE(5, "Ignoring invalid cloud: frame, data layout or x/y/z fields are invalid"); return;
    }
    if (!initialized_) {
      cloud_.header = msg->header; cloud_.height = 1; cloud_.width = 0;
      cloud_.fields = msg->fields; cloud_.is_bigendian = msg->is_bigendian;
      cloud_.point_step = msg->point_step; cloud_.is_dense = true; initialized_ = true;
    } else if (!sameLayout(*msg)) {
      ROS_WARN_THROTTLE(5, "Ignoring cloud with different frame or point layout; reset to start a new map"); return;
    }
    size_t added = 0;
    for (uint32_t row = 0; row < msg->height; ++row) {
      for (uint32_t col = 0; col < msg->width; ++col) {
        const uint8_t* p = msg->data.data() + static_cast<size_t>(row) * msg->row_step + static_cast<size_t>(col) * msg->point_step;
        Voxel voxel;
        if (!index(readCoordinate(p, xyz[0], msg->is_bigendian), voxel.x) ||
            !index(readCoordinate(p, xyz[1], msg->is_bigendian), voxel.y) ||
            !index(readCoordinate(p, xyz[2], msg->is_bigendian), voxel.z)) continue;
        if (occupied_.find(voxel) != occupied_.end()) continue;
        if (cloud_.data.size() > std::numeric_limits<uint32_t>::max() - msg->point_step) {
          cloud_.row_step = cloud_.data.size(); cloud_.header.stamp = msg->header.stamp;
          dirty_ = true;
          ROS_ERROR_THROTTLE(5, "PointCloud2 size limit reached; reset or increase voxel size"); return;
        }
        occupied_.insert(voxel);
        cloud_.data.insert(cloud_.data.end(), p, p + msg->point_step);
        ++cloud_.width; ++added;
      }
    }
    if (added) {
      cloud_.row_step = cloud_.data.size(); cloud_.header.stamp = msg->header.stamp;
      dirty_ = true;
    }
  }
  void clear() {
    occupied_.clear(); cloud_ = sensor_msgs::PointCloud2(); initialized_ = false; dirty_ = false;
  }
  sensor_msgs::PointCloud2 cloud_;
  std::unordered_set<Voxel, VoxelHash> occupied_;
  double voxel_size_; bool initialized_ = false, dirty_ = false;
};

class VoxelCloud {
 public:
  VoxelCloud() : private_nh_("~"), map_(getVoxelSize()) {
    double publish_rate;
    private_nh_.param("publish_rate", publish_rate, 1.0);
    if (!std::isfinite(publish_rate) || publish_rate <= 0) throw std::runtime_error("publish_rate must be finite and positive");
    publisher_ = nh_.advertise<sensor_msgs::PointCloud2>("output", 1, true);
    subscriber_ = nh_.subscribe("input", 10, &VoxelCloud::receive, this);
    reset_ = private_nh_.advertiseService("reset", &VoxelCloud::reset, this);
    timer_ = nh_.createWallTimer(ros::WallDuration(1.0 / publish_rate), &VoxelCloud::publish, this);
    ROS_INFO("Persistent voxel cloud: voxel size %.3f m, publish rate %.2f Hz", map_.voxel_size_, publish_rate);
  }
 private:
  double getVoxelSize() {
    double size; private_nh_.param("voxel_size", size, 0.2);
    if (!std::isfinite(size) || size <= 0) throw std::runtime_error("voxel_size must be finite and positive");
    return size;
  }
  void receive(const sensor_msgs::PointCloud2ConstPtr& msg) { map_.receive(msg); }
  void publish(const ros::WallTimerEvent&) {
    if (map_.dirty_) { publisher_.publish(map_.cloud_); map_.dirty_ = false; }
  }
  bool reset(std_srvs::Empty::Request&, std_srvs::Empty::Response&) {
    if (map_.initialized_) {
      map_.cloud_.data.clear(); map_.cloud_.width = 0; map_.cloud_.row_step = 0;
      publisher_.publish(map_.cloud_);
    }
    map_.clear(); ROS_INFO("Voxel map cleared"); return true;
  }
  ros::NodeHandle nh_, private_nh_;
  VoxelMap map_;
  ros::Subscriber subscriber_; ros::Publisher publisher_; ros::ServiceServer reset_; ros::WallTimer timer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "persistent_voxel_cloud");
  try { VoxelCloud node; ros::spin(); }
  catch (const std::exception& e) { ROS_FATAL("%s", e.what()); return 1; }
  return 0;
}
