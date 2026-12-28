// 저장한 3D 지도(PCD)에 최근 라이다 점군을 NDT로 맞춰 TF(map -> odom)를 낸다. 시작 위치는 GNSS 또는 /initialpose.
#include <deque>
#include <unordered_map>
#include <mutex>
#include <thread>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/ndt.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2/utils.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
using P = pcl::PointXYZ; using Cloud = pcl::PointCloud<P>; using sensor_msgs::msg::PointCloud2; using PoseCov = geometry_msgs::msg::PoseWithCovarianceStamped;
class MapLocalizer : public rclcpp::Node {
 public:
  MapLocalizer() : Node("map_localizer"), buf_(get_clock()), lis_(buf_), br_(*this), map_(new Cloud) {
    auto d = [this](const char * n, double v) { return declare_parameter(n, v); };
    leaf_ = d("leaf", .4); res_ = d("ndt_resolution", 1.5); win_ = d("window", 1.); radius_ = d("radius", 45.); maxd_ = d("max_step", 1.5); alpha_ = d("alpha", .5); period_ = d("period", .5);
    ix_ = d("init_x", 0.); iy_ = d("init_y", 0.); ia_ = d("init_yaw", 0.); have_ = declare_parameter("have_init", true);
    auto file = declare_parameter("map", std::string()); if (pcl::io::loadPCDFile(file, *map_) < 0) throw std::runtime_error("지도 파일 없음: " + file);
    pcl::VoxelGrid<P> g; g.setLeafSize(.25, .25, .25); g.setInputCloud(map_); Cloud t; g.filter(t); *map_ = t;
    pm_ = create_publisher<PointCloud2>("/map_points", rclcpp::QoS(1).transient_local()); Cloud show; std::unordered_map<int64_t, int> n; auto key = [](const P & p) { return (int64_t(std::floor(p.x)) << 40) ^ (int64_t(uint16_t(std::floor(p.y))) << 20) ^ int64_t(uint16_t(std::floor(p.z))); };   // 화면용: 바닥과 외딴 점을 뺀다
    std::unordered_map<int64_t, float> lo; for (auto & p : *map_) { ++n[key(p)]; int64_t c = (int64_t(std::floor(p.x / 2)) << 32) ^ uint32_t(int32_t(std::floor(p.y / 2))); auto it = lo.emplace(c, p.z).first; it->second = std::min(it->second, p.z); }
    for (auto & p : *map_) { int64_t c = (int64_t(std::floor(p.x / 2)) << 32) ^ uint32_t(int32_t(std::floor(p.y / 2))); auto g = lo.find(c); float z = p.z - (g == lo.end() ? 0.f : g->second); if (z > .4 && z < 14 && n[key(p)] > 5) show.push_back(p); }
    PointCloud2 m; pcl::toROSMsg(show, m); m.header.frame_id = "map"; pm_->publish(m);
    po_ = create_publisher<nav_msgs::msg::Odometry>("/localization", 10); ps_ = create_publisher<std_msgs::msg::Float32MultiArray>("/localization/status", 5);
    sc_ = create_subscription<PointCloud2>("/cloud_registered", 10, [this](PointCloud2::ConstSharedPtr c) { std::lock_guard<std::mutex> l(m_); q_.push_back(c); while ((rclcpp::Time(q_.back()->header.stamp) - q_.front()->header.stamp).seconds() > win_) q_.pop_front(); });
    si_ = create_subscription<PoseCov>("/initialpose", 1, [this](PoseCov::ConstSharedPtr p) {   // map 좌표의 로봇 자세
      std::lock_guard<std::mutex> l(m_); if (!got_) return; place(p->pose.pose.position.x, p->pose.pose.position.y, tf2::getYaw(p->pose.pose.orientation)); have_ = true; });
    so_ = create_subscription<nav_msgs::msg::Odometry>("/odom3d", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr o) {
      std::lock_guard<std::mutex> l(m_); Eigen::Affine3d p; tf2::fromMsg(o->pose.pose, p); O_ = p.cast<float>(); got_ = true; if (!have_) return; if (!placed_) place(ix_, iy_, ia_);
      Eigen::Affine3f m = T_ * O_; tf2::Transform M2 = flat(m), T = M2 * flat(O_).inverse();
      geometry_msgs::msg::TransformStamped s; s.header.stamp = rclcpp::Time(o->header.stamp) + rclcpp::Duration::from_seconds(.2); s.header.frame_id = "map"; s.child_frame_id = "odom"; s.transform = tf2::toMsg(T); br_.sendTransform(s);
      auto e = *o; e.header.frame_id = "map"; tf2::toMsg(M2, e.pose.pose); e.pose.pose.position.z = m.translation().z(); po_->publish(e); });
    th_ = std::thread([this] { while (rclcpp::ok()) { auto t = std::chrono::steady_clock::now(); try { match(); } catch (const std::exception & e) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", e.what()); } std::this_thread::sleep_until(t + std::chrono::duration<double>(period_)); } });
  }
  ~MapLocalizer() { if (th_.joinable()) th_.join(); }
 private:
  static tf2::Transform flat(const Eigen::Affine3f & m) { tf2::Quaternion q; q.setRPY(0, 0, std::atan2(m(1, 0), m(0, 0))); return tf2::Transform(q, {m(0, 3), m(1, 3), 0}); }
  void place(double x, double y, double a) {   // 로봇을 지도 위 (x, y, a)에 놓는다. 높이는 주변 지도에서 가장 낮은 점들로 정한다
    std::vector<float> z; for (auto & p : *map_) if (std::hypot(p.x - x, p.y - y) < 2.5) z.push_back(p.z);
    float g = 0; if (z.size() > 20) { std::nth_element(z.begin(), z.begin() + z.size() / 10, z.end()); g = z[z.size() / 10]; }
    float yo = std::atan2(O_(1, 0), O_(0, 0)); Eigen::Affine3f R(Eigen::AngleAxisf(a - yo, Eigen::Vector3f::UnitZ())); Eigen::Vector3f t = Eigen::Vector3f(x, y, g) - R * O_.translation(); T_ = Eigen::Translation3f(t) * R; placed_ = true; lost_ = 0; wide_ = 6;
  }
  void match() {
    std::deque<PointCloud2::ConstSharedPtr> q; Eigen::Affine3f G; Eigen::Vector3f b; int wide; { std::lock_guard<std::mutex> l(m_); if (!placed_ || q_.size() < 4 || q_.back() == used_) return; q = q_; G = T_; b = O_.translation(); wide = wide_; used_ = q_.back(); }
    Eigen::Matrix4f C = tf2::transformToEigen(buf_.lookupTransform("odom", "camera_init", tf2::TimePointZero)).matrix().cast<float>();
    Cloud::Ptr s(new Cloud), f(new Cloud), t(new Cloud); for (auto & c : q) { Cloud k; pcl::fromROSMsg(*c, k); *s += k; } pcl::transformPointCloud(*s, *s, C);
    pcl::VoxelGrid<P> g; g.setLeafSize(leaf_, leaf_, leaf_); g.setInputCloud(s); g.filter(*f); if (f->size() < 200) return;
    Eigen::Vector3f w = G * b; float r = radius_;
    pcl::CropBox<P> cb; cb.setMin({w.x() - r, w.y() - r, w.z() - 15, 1}); cb.setMax({w.x() + r, w.y() + r, w.z() + 30, 1}); cb.setInputCloud(map_); cb.filter(*t); if (t->size() < 500) return;
    // 위치 초기화 직후에는 넓은 격자로 먼저 맞춘 뒤 좁힌다
    Eigen::Matrix4f T = G.matrix(); double score = 0; std::vector<double> rs = wide > 0 ? std::vector<double>{4., 2.5, res_} : std::vector<double>{res_};
    for (double re : rs) { pcl::NormalDistributionsTransform<P, P> n; n.setResolution(re); n.setStepSize(.2); n.setTransformationEpsilon(.005); n.setMaximumIterations(25); n.setInputTarget(t); n.setInputSource(f); Cloud o; n.align(o, T); if (!n.hasConverged()) { fail("발산"); return; } T = n.getFinalTransformation(); score = n.getFitnessScore(1.); }
    Eigen::Affine3f N(T); Eigen::Vector3f nw = N * b; double step = (nw - w).norm();
    std_msgs::msg::Float32MultiArray st; st.data = {float(score), float(step), float(f->size())}; ps_->publish(st);
    if (score > .5 || (wide <= 0 && step > maxd_)) { fail("맞춤 품질 낮음"); return; }
    std::lock_guard<std::mutex> l(m_); float k = wide > 0 ? 1.f : float(alpha_); Eigen::Quaternionf qa(G.linear()), qb(N.linear()); Eigen::Quaternionf qn = qa.slerp(k, qb).normalized(); Eigen::Vector3f p = w + (nw - w) * k;   // 로봇 위치에서 섞어 지렛대 오차를 막는다
    T_ = Eigen::Translation3f(p - qn * b) * qn; lost_ = 0; if (wide_ > 0) --wide_;
  }
  void fail(const char * w) { if (++lost_ % 10 == 5) RCLCPP_WARN(get_logger(), "%s: 연속 %d회, 오도메트리로 유지", w, lost_); }
  double leaf_, res_, win_, radius_, maxd_, alpha_, period_, ix_, iy_, ia_; bool have_, got_ = false, placed_ = false; Eigen::Affine3f T_ = Eigen::Affine3f::Identity(), O_ = Eigen::Affine3f::Identity(); int lost_ = 0, wide_ = 6; std::mutex m_; std::thread th_;
  tf2_ros::Buffer buf_; tf2_ros::TransformListener lis_; tf2_ros::TransformBroadcaster br_; Cloud::Ptr map_; std::deque<PointCloud2::ConstSharedPtr> q_; PointCloud2::ConstSharedPtr used_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pm_; rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr po_; rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr ps_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sc_; rclcpp::Subscription<PoseCov>::SharedPtr si_; rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr so_;
};
int main(int c, char ** v) { rclcpp::init(c, v); rclcpp::spin(std::make_shared<MapLocalizer>()); rclcpp::shutdown(); }
