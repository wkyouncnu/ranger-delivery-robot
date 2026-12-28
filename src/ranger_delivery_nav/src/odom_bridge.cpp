// FAST-LIO2 출력(IMU 좌표계)을 로봇 좌표계로 바꿔 /odom 과 TF(odom -> base_footprint)를 낸다.
// 라이다가 15도 기울어 있으므로 FAST-LIO2의 camera_init 도 기울어 있다. 장착 자세로 되돌린다.
#include <deque>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
using nav_msgs::msg::Odometry;
class OdomBridge : public rclcpp::Node {
 public:
  OdomBridge() : Node("odom_bridge"), buf_(get_clock()), lis_(buf_), br_(*this), sbr_(*this) {
    imu_ = declare_parameter("imu_frame", "livox_imu"); base_ = declare_parameter("base_frame", "base_footprint");
    pub_ = create_publisher<Odometry>("/odom", 10); p3_ = create_publisher<Odometry>("/odom3d", 10);
    sub_ = create_subscription<Odometry>("/Odometry", 20, [this](Odometry::ConstSharedPtr m) { on(*m); });
  }
 private:
  void on(const Odometry & m) {
    if (!ready_) {
      try { tf2::fromMsg(buf_.lookupTransform(base_, imu_, tf2::TimePointZero).transform, bi_); } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", e.what()); return; }
      ready_ = true; geometry_msgs::msg::TransformStamped s; s.header.stamp = m.header.stamp; s.header.frame_id = "odom"; s.child_frame_id = "camera_init"; s.transform = tf2::toMsg(bi_); sbr_.sendTransform(s);
    }
    tf2::Transform p; tf2::fromMsg(m.pose.pose, p); p = bi_ * p * bi_.inverse();
    double t = rclcpp::Time(m.header.stamp).seconds(), yaw = tf2::getYaw(p.getRotation()), x = p.getOrigin().x(), y = p.getOrigin().y();
    h_.push_back({t, x, y, yaw}); while (h_.size() > 4) h_.pop_front();
    Odometry o; o.header.stamp = m.header.stamp; o.header.frame_id = "odom"; o.child_frame_id = base_;
    if (h_.size() > 1 && t > h_.front()[0]) {   // 최근 0.3초 평균 속도
      double dt = t - h_.front()[0], dx = (x - h_.front()[1]) / dt, dy = (y - h_.front()[2]) / dt, c = std::cos(yaw), s = std::sin(yaw);
      o.twist.twist.linear.x = c * dx + s * dy; o.twist.twist.linear.y = -s * dx + c * dy; o.twist.twist.angular.z = std::remainder(yaw - h_.front()[3], 2 * M_PI) / dt;
    }
    auto o3 = o; tf2::toMsg(p, o3.pose.pose); p3_->publish(o3);   // 언덕에서 쓰는 3차원 자세
    tf2::Quaternion q; q.setRPY(0, 0, yaw); tf2::Transform f(q, {x, y, 0});   // 주행은 위에서 내려다본 평면에서 한다
    tf2::toMsg(f, o.pose.pose); pub_->publish(o);
    geometry_msgs::msg::TransformStamped s; s.header = o.header; s.child_frame_id = base_; s.transform = tf2::toMsg(f); br_.sendTransform(s);
  }
  std::string imu_, base_; tf2_ros::Buffer buf_; tf2_ros::TransformListener lis_; tf2_ros::TransformBroadcaster br_; tf2_ros::StaticTransformBroadcaster sbr_;
  rclcpp::Publisher<Odometry>::SharedPtr pub_, p3_; rclcpp::Subscription<Odometry>::SharedPtr sub_; tf2::Transform bi_; bool ready_ = false; std::deque<std::array<double, 4>> h_;
};
int main(int c, char ** v) { rclcpp::init(c, v); rclcpp::spin(std::make_shared<OdomBridge>()); rclcpp::shutdown(); }
