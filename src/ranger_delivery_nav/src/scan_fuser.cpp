// Mid-360 점군과 D456 깊이 점군을 합쳐 주행용 장애물 스캔(/scan_fused)을 만든다.
// 1) 로봇 좌표계로 변환  2) 자기 몸체 점 제거  3) 바닥 제거  4) 최근 몇 프레임을 주행거리로 보정해 겹침  5) 각도별 최단거리
#include <array>
#include <deque>
#include <unordered_map>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
using sensor_msgs::msg::LaserScan; using sensor_msgs::msg::PointCloud2;
class ScanFuser : public rclcpp::Node {
  struct Frame { rclcpp::Time t; std::vector<tf2::Vector3> p; bool placed = false; };   // placed: odom 좌표로 옮겼는가
 public:
  ScanFuser() : Node("scan_fuser"), buf_(get_clock()), lis_(buf_) {
    auto d = [this](const char * n, double v) { return declare_parameter(n, v); };
    zmin_ = d("z_min", .15); zmax_ = d("z_max", 1.6); rmax_ = d("range_max", 15.); keep_ = d("window", .4); dmax_ = d("depth_range", 5.); zdep_ = d("depth_z_min", .12);
    lf_ = d("robot_front", .43); lr_ = d("robot_rear", .50); lw_ = d("robot_half_width", .36); n_ = declare_parameter("bins", 720); stride_ = declare_parameter("depth_stride", 4);
    pub_ = create_publisher<LaserScan>("/scan_fused", rclcpp::SensorDataQoS().reliable()); pc_ = create_publisher<PointCloud2>("/obstacle_points", 5);
    sl_ = create_subscription<livox_ros_driver2::msg::CustomMsg>("/livox/lidar", rclcpp::SensorDataQoS(), [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr m) {
      std::vector<tf2::Vector3> v; v.reserve(m->points.size()); for (auto & q : m->points) v.emplace_back(q.x, q.y, q.z); add(v, m->header, zmin_, rmax_, true); });
    tm_ = create_wall_timer(std::chrono::milliseconds(15), [this] { publish(); });   // 주행거리가 도착하는 즉시 낸다
    sd_ = create_subscription<PointCloud2>("/d456/points", rclcpp::SensorDataQoS(), [this](PointCloud2::ConstSharedPtr m) {
      std::vector<tf2::Vector3> v; sensor_msgs::PointCloud2ConstIterator<float> x(*m, "x"), y(*m, "y"), z(*m, "z"); size_t i = 0;
      for (; x != x.end(); ++x, ++y, ++z, ++i) { if (i % m->width % stride_ || i / m->width % stride_ || !std::isfinite(*x)) continue; v.emplace_back(*x, *y, *z); }
      add(v, m->header, zdep_, dmax_, false); });
  }
 private:
  // 바닥 추정: 방향 36칸, 거리 0.6 m 칸마다 가장 낮은 점을 안쪽부터 이어 간다. 기울기가 급히 변하면 바닥이 아니라 물체로 본다
  static constexpr int NS = 36, NR = 26; static constexpr double DR = .6;
  static int sector(double x, double y) { return std::min(NS - 1, int((std::atan2(y, x) + M_PI) / (2 * M_PI) * NS)); }
  void ground(const std::vector<tf2::Vector3> & w) {
    std::array<std::array<float, NR>, NS> lo; for (auto & a : lo) a.fill(1e9);
    for (auto & p : w) { double d = std::hypot(p.x(), p.y()); int k = int(d / DR); if (k >= NR || d < .9) continue; auto & c = lo[sector(p.x(), p.y())][k]; c = std::min(c, float(p.z())); }
    for (int i = 0; i < NS; ++i) { double g = 0, s = 0; int last = 0;
      for (int k = 0; k < NR; ++k) { double dr = (k - last) * DR, pr = g + s * dr; g_[i][k] = pr;
        if (lo[i][k] > 1e8) continue;
        double e = lo[i][k] - pr; if (e > .06 + .10 * dr || e < -(.12 + .25 * dr)) continue;
        double n = (lo[i][k] - g) / std::max(dr, DR); s = std::clamp(.6 * s + .4 * n, -.2, .2); g = lo[i][k]; last = k; g_[i][k] = g; } }
  }
  double height(double x, double y, double d) const { double k = d / DR - .5; int a = std::clamp(int(std::floor(k)), 0, NR - 1), b = std::min(a + 1, NR - 1); double f = std::clamp(k - a, 0., 1.); auto & g = g_[sector(x, y)]; return g[a] * (1 - f) + g[b] * f; }
  std::array<std::array<float, NR>, NS> g_{};
  void add(const std::vector<tf2::Vector3> & v, const std_msgs::msg::Header & h, double z0, double r, bool lidar) {
    tf2::Transform T; try { tf2::fromMsg(buf_.lookupTransform("base_footprint", h.frame_id, tf2::TimePointZero).transform, T); } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", e.what()); return; }
    std::vector<tf2::Vector3> w; w.reserve(v.size()); for (auto & a : v) w.push_back(T * a);
    if (lidar) ground(w);
    Frame f; f.t = h.stamp;
    for (auto & p : w) { double d = std::hypot(p.x(), p.y()); if (d > r || (p.x() < lf_ && p.x() > -lr_ && std::abs(p.y()) < lw_)) continue;
      double z = p.z() - height(p.x(), p.y(), d); if (z < z0 + .008 * d || z > zmax_) continue; f.p.push_back(p); }
    q_.push_back(std::move(f)); while (q_.size() > 40) q_.pop_front();
  }
  void publish() {
    rclcpp::Time last(0, 0, RCL_ROS_TIME);
    for (auto & f : q_) { if (!f.placed) { try { tf2::Transform T; tf2::fromMsg(buf_.lookupTransform("odom", "base_footprint", f.t).transform, T); for (auto & p : f.p) p = T * p; f.placed = true; } catch (const std::exception &) { continue; } }
      if (f.t > last) last = f.t; }
    if (last.nanoseconds() == 0 || last <= sent_) return;
    sent_ = last; tf2::Transform B; tf2::fromMsg(buf_.lookupTransform("odom", "base_footprint", last).transform, B); B = B.inverse();
    LaserScan s; s.header.stamp = last; s.header.frame_id = "base_footprint"; s.angle_min = -M_PI; s.angle_increment = 2 * M_PI / n_; s.angle_max = M_PI - s.angle_increment; s.range_min = .05; s.range_max = rmax_; s.scan_time = .1;
    s.ranges.assign(n_, std::numeric_limits<float>::infinity()); std::vector<tf2::Vector3> out;
    std::unordered_map<int64_t, int> cell; auto key = [](double x, double y) { return (int64_t(std::floor(x / .25)) << 32) ^ uint32_t(int32_t(std::floor(y / .25))); };
    auto use = [&](const Frame & f) { return f.placed && (last - f.t).seconds() <= keep_ && f.t <= last; };
    for (auto & f : q_) if (use(f)) for (auto & w : f.p) ++cell[key(w.x(), w.y())];
    for (auto & f : q_) { if (!use(f)) continue;
      for (auto & w : f.p) { int c = 0; for (int i = -1; i < 2; ++i) for (int j = -1; j < 2; ++j) { auto it = cell.find(key(w.x() + .25 * i, w.y() + .25 * j)); if (it != cell.end()) c += it->second; }
        if (c < 3) continue;   // 주변에 점이 없는 허위 점 제거
        auto p = B * w; float d = std::hypot(p.x(), p.y()); int i = int((std::atan2(p.y(), p.x()) + M_PI) / s.angle_increment); i = std::min(std::max(i, 0), n_ - 1); if (d < s.ranges[i]) s.ranges[i] = d; out.push_back(p); } }
    while (!q_.empty() && (last - q_.front().t).seconds() > keep_ + .6) q_.pop_front();
    pub_->publish(s);
    if (pc_->get_subscription_count()) { PointCloud2 c; c.header = s.header; sensor_msgs::PointCloud2Modifier m(c); m.setPointCloud2FieldsByString(1, "xyz"); m.resize(out.size()); sensor_msgs::PointCloud2Iterator<float> it(c, "x"); for (auto & p : out) { it[0] = p.x(); it[1] = p.y(); it[2] = p.z(); ++it; } pc_->publish(c); }
  }
  double zmin_, zmax_, rmax_, keep_, dmax_, zdep_, lf_, lr_, lw_; int n_, stride_; tf2_ros::Buffer buf_; tf2_ros::TransformListener lis_; std::deque<Frame> q_; rclcpp::Time sent_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr tm_; rclcpp::Publisher<LaserScan>::SharedPtr pub_; rclcpp::Publisher<PointCloud2>::SharedPtr pc_; rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sl_; rclcpp::Subscription<PointCloud2>::SharedPtr sd_;
};
int main(int c, char ** v) { rclcpp::init(c, v); rclcpp::spin(std::make_shared<ScanFuser>()); rclcpp::shutdown(); }
