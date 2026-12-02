#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "d455f_aruco_tracker/msg/marker_array.hpp"

namespace
{
using MarkerArray = d455f_aruco_tracker::msg::MarkerArray;
using Position = std::array<double, 3>;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr Position hidden_position{0., 0., -2.};
constexpr char pose_service[] = "/world/d455f_mirror/set_pose";

class MarkerMirror : public rclcpp::Node
{
public:
  MarkerMirror() : Node("d455f_marker_mirror")
  {
    expected_frame_ = declare_parameter("floor_frame", "startup_floor_fixed_mount");
    marker_id_ = declare_parameter("marker_id", -1);
    if (marker_id_ < -1 || marker_id_ > 3)
      throw std::invalid_argument("Use marker_id -1 for automatic selection, or an ID from 0 to 3");
    const double timeout = declare_parameter("stale_seconds", .25);
    const double rate = declare_parameter("update_hz", 30.);
    const double yaw = declare_parameter("yaw_deg", 0.);
    offset_ = {declare_parameter("offset_x_m", 0.),
               declare_parameter("offset_y_m", 0.),
               declare_parameter("offset_z_m", 0.)};
    if (!std::isfinite(timeout) || timeout <= 0. ||
        !std::isfinite(rate) || rate <= 0. || rate > 60. ||
        !std::isfinite(yaw) || !finite(offset_))
    {
      throw std::invalid_argument("Use finite offsets and yaw, positive stale_seconds, and update_hz in (0, 60]");
    }
    stale_ = std::chrono::duration<double>(timeout);
    const double angle = yaw * std::acos(-1.) / 180.;
    cos_yaw_ = std::cos(angle);
    sin_yaw_ = std::sin(angle);
    quat_z_ = std::sin(angle / 2.);
    quat_w_ = std::cos(angle / 2.);
    subscription_ = create_subscription<MarkerArray>(
        "/d455f/markers", rclcpp::SensorDataQoS().keep_last(1),
        [this](const MarkerArray & message) { receive(message); });
    status_ = create_publisher<std_msgs::msg::String>("/d455f/mirror_status", 1);
    timer_ = create_wall_timer(std::chrono::duration<double>(1. / rate),
                               [this]() { update_model(); });
  }

private:
  static bool finite(const Position & values)
  {
    return std::all_of(values.begin(), values.end(),
                       [](double value) { return std::isfinite(value); });
  }

  static std::string label(int id)
  {
    return "ID " + std::to_string(id);
  }

  void receive(const MarkerArray & message)
  {
    last_frame_ = Clock::now();
    position_.reset();
    if (!message.world_valid)
    {
      loss_reason_ = "floor frame unavailable (" + message.calibration + ")";
      return;
    }
    if (message.header.frame_id != expected_frame_)
    {
      loss_reason_ = "expected " + expected_frame_ + ", received " + message.header.frame_id;
      return;
    }
    const auto end = message.markers.end();
    const auto find_id = [&](int id) {
      return std::find_if(message.markers.begin(), end,
                          [id](const auto & item) { return item.id == id; });
    };
    const auto usable = [](const auto & item) {
      return item.id >= 0 && item.id <= 3 && item.verified &&
          finite({item.position.x, item.position.y, item.position.z});
    };
    auto marker = find_id(marker_id_ >= 0 ? marker_id_ : selected_id_.value_or(-1));
    if (marker_id_ < 0 && (marker == end || !usable(*marker)))
      marker = std::find_if(message.markers.begin(), end, usable);
    if (marker == end || !usable(*marker))
    {
      if (marker_id_ < 0)
        marker = std::find_if(message.markers.begin(), end, [](const auto & item) {
          return item.id >= 0 && item.id <= 3 && item.decoded;
        });
      if (marker != end)
        loss_reason_ = label(marker->id) + ": " +
            (marker->reason.empty() ? "no verified XYZ" : marker->reason);
      else
        loss_reason_ = marker_id_ < 0 ? "no supported marker decoded (IDs 0–3)" :
            label(marker_id_) + " absent";
      return;
    }
    const auto & p = marker->position;
    const Position transformed{cos_yaw_*p.x-sin_yaw_*p.y+offset_[0],
                               sin_yaw_*p.x+cos_yaw_*p.y+offset_[1], p.z+offset_[2]};
    if (!finite(transformed))
    {
      loss_reason_ = label(marker->id) + " position is unavailable";
      return;
    }
    selected_id_ = marker->id;
    position_ = transformed;
  }

  void report(const std::string & state, Clock::time_point now)
  {
    if (state != last_logged_status_ && now-last_log_time_ >= 1s)
    {
      RCLCPP_INFO(get_logger(), "%s", state.c_str());
      last_logged_status_ = state;
      last_log_time_ = now;
    }
    if (state != last_status_ || now-last_status_time_ >= 1s)
    {
      std_msgs::msg::String message;
      message.data = state;
      status_->publish(message);
      last_status_ = state;
      last_status_time_ = now;
    }
  }

  bool move_model(int id, const Position & position, Clock::time_point now)
  {
    gz::msgs::Pose request;
    request.set_name("marker_id_" + std::to_string(id));
    request.mutable_position()->set_x(position[0]);
    request.mutable_position()->set_y(position[1]);
    request.mutable_position()->set_z(position[2]);
    request.mutable_orientation()->set_z(quat_z_);
    request.mutable_orientation()->set_w(quat_w_);
    gz::msgs::Boolean reply;
    bool result = false;
    const bool received = gazebo_.Request(pose_service, request, 20u, reply, result);
    if (received && result && reply.data())
      return true;
    last_applied_.reset();
    retry_after_ = now + 250ms;
    report(received ? "GAZEBO_POSE_ERROR" : "WAITING_FOR_GAZEBO", now);
    return false;
  }

  void update_model()
  {
    const auto now = Clock::now();
    if (now < retry_after_)
      return;
    const bool stale = last_frame_ && now-*last_frame_ > stale_;
    const auto desired_id = position_ && !stale ? selected_id_ : std::nullopt;
    if (shown_id_ && shown_id_ != desired_id)
    {
      if (!move_model(*shown_id_, hidden_position, now))
        return;
      shown_id_.reset();
      last_applied_.reset();
    }
    if (desired_id && (!last_applied_ || position_ != last_applied_ || now-last_pose_time_ >= 1s))
    {
      // A timed-out request may still reach Gazebo. Remember the model so
      // the next update can hide it if that reading is no longer valid.
      shown_id_ = desired_id;
      if (!move_model(*desired_id, *position_, now))
        return;
      last_applied_ = position_;
      last_pose_time_ = now;
    }
    report(desired_id ? "TRACKED: " + label(*desired_id) :
           (stale ? "LOST: marker stream stale" : "LOST: " + loss_reason_), now);
  }

  gz::transport::Node gazebo_;
  rclcpp::Subscription<MarkerArray>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
  int marker_id_;
  std::string expected_frame_, last_status_, last_logged_status_;
  std::string loss_reason_ = "waiting for marker messages";
  std::chrono::duration<double> stale_;
  double cos_yaw_, sin_yaw_, quat_z_, quat_w_;
  Position offset_;
  std::optional<Position> position_, last_applied_;
  std::optional<int> selected_id_, shown_id_;
  std::optional<Clock::time_point> last_frame_;
  Clock::time_point last_status_time_{}, last_log_time_{}, last_pose_time_{}, retry_after_{};
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<MarkerMirror>());
  }
  catch (const std::exception & error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("d455f_marker_mirror"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
