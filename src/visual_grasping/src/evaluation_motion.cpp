// Evaluation-only kinematics. No reference pose is sent to the controller.
#include <algorithm>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

namespace visual_grasping
{
using Plugin = mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase;
using Motion = trajectory_msgs::msg::MultiDOFJointTrajectory;
using Pose = geometry_msgs::msg::PoseStamped;

class EvaluationMotion final : public Plugin
{
  struct Axis
  {
    int q, v;
  };
  struct Command
  {
    bool base;
    Axis first, second;
    double start, duration, a, b;
    double origin_a = 0, origin_b = 0;
    bool repeat = false;
    double stop = 0;
  };

public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData*) override
  {
    const auto axis = [model](int id) {
      return Axis{ model->jnt_qposadr[id], model->jnt_dofadr[id] };
    };
    const int y = mj_name2id(model, mjOBJ_JOINT, "evaluation_y");
    const int yaw = mj_name2id(model, mjOBJ_JOINT, "evaluation_yaw");
    if (y < 0 || yaw < 0)
      return false;
    y_ = axis(y);
    yaw_ = axis(yaw);
    for (int i = 0; i < model->njnt; ++i)
    {
      if (model->jnt_type[i] != mjJNT_FREE)
        continue;
      if (const char* name = mj_id2name(model, mjOBJ_BODY, model->jnt_bodyid[i]))
        bodies_.emplace(name, axis(i));
    }
    poses_ = node->create_publisher<Pose>("/visual_grasping/evaluation/base_pose", 10);
    commands_ = node->create_subscription<Motion>(
        "/visual_grasping/evaluation/motion", 1,
        [this](const Motion& msg) { request(msg, false); });
    sway_ = node->create_subscription<Motion>(
        "/visual_grasping/evaluation/base_sway", 2,
        [this](const Motion& msg) { request(msg, true); });
    return true;
  }

  void request(const Motion& msg, bool repeat)
  {
    // An empty trajectory ends the periodic command, including after a failed attempt.
    if (repeat && msg.points.empty())
    {
      std::lock_guard<std::mutex> guard(lock_);
      pending_stop_ = rclcpp::Time(msg.header.stamp).seconds();
      return;
    }
    if (msg.joint_names.size() != 1 || msg.points.size() != 1 || msg.points[0].transforms.size() != 1)
      return;
    const auto& name = msg.joint_names.front();
    const auto& point = msg.points.front();
    const auto& delta = point.transforms.front();
    const double duration = rclcpp::Duration(point.time_from_start).seconds();
    const double start = rclcpp::Time(msg.header.stamp).seconds();
    const double angle = 2 * std::atan2(delta.rotation.z, delta.rotation.w);
    if (duration < 0.1 || !std::isfinite(delta.translation.x) || !std::isfinite(delta.translation.y) ||
        !std::isfinite(angle))
      return;
    std::lock_guard<std::mutex> guard(lock_);
    if (name == "dummy_link")
    {
      pending_stop_.reset();
      pending_ = Command{ true, y_, yaw_, start, duration, delta.translation.y, angle };
      pending_->repeat = repeat;
      pending_->stop = start + 180.;  // Bound motion even if the evaluator exits unexpectedly.
    }
    else if (repeat)
      return;
    else if (const auto found = bodies_.find(name); found != bodies_.end())
    {
      const auto x = found->second;
      pending_ = Command{ false, x, { x.q + 1, x.v + 1 }, start, duration,
                          delta.translation.x, delta.translation.y };
    }
  }

  void pre_step(mjData* data) override
  {
    // Only the physics thread writes the active trajectory. Never wait for DDS here.
    if (std::unique_lock<std::mutex> guard(lock_, std::try_to_lock); guard)
    {
      if (pending_)
      {
        active_ = pending_;
        pending_.reset();
        auto& c = *active_;
        c.start = std::max(c.start, data->time);
        c.origin_a = data->qpos[c.first.q];
        c.origin_b = data->qpos[c.second.q];
      }
      if (pending_stop_)
      {
        if (active_ && active_->repeat)
          active_->stop = std::max(*pending_stop_, data->time);
        pending_stop_.reset();
      }
    }
    data->qpos[y_.q] = data->qpos[yaw_.q] = data->qvel[y_.v] = data->qvel[yaw_.v] = 0;
    if (!active_ || data->time < active_->start)
      return;
    const auto& c = *active_;
    const double elapsed = (data->time - c.start) / c.duration;
    const double u = c.repeat ? elapsed : std::min(1., elapsed);
    double scale, rate;
    if (c.base)
    {
      // The single-cycle comparison and sustained benchmark share the same waveform.
      const double phase = 2 * mjPI * u, s = std::sin(phase);
      scale = s * s * s;
      rate = 6 * mjPI * s * s * std::cos(phase) / c.duration;
      if (c.repeat && data->time >= c.stop)
      {
        // Taper over one second at any phase, preserving position and velocity.
        const double v = std::min(1., data->time - c.stop);
        const double fade = 1 - v * v * v * (10 + v * (-15 + 6 * v));
        rate = rate * fade - scale * 30 * v * v * (1 - v) * (1 - v);
        scale *= fade;
      }
    }
    else
    {
      // Prescribe only horizontal motion. Contact still determines height and rotation.
      scale = u * u * u * (10 + u * (-15 + 6 * u));
      rate = 30 * u * u * (1 - u) * (1 - u) / c.duration;
    }
    data->qpos[c.first.q] = c.origin_a + scale * c.a;
    data->qpos[c.second.q] = c.origin_b + scale * c.b;
    data->qvel[c.first.v] = rate * c.a;
    data->qvel[c.second.v] = rate * c.b;
    if (c.repeat ? data->time >= c.stop + 1. : u >= 1)
      active_.reset();
  }

  void update_write(const mjModel*, mjData* data) override
  {
    if (data->time >= last_ && data->time - last_ < 0.01)
      return;
    last_ = data->time;
    Pose msg;
    msg.header.frame_id = "world";
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(data->time * 1e9)));
    msg.pose.position.y = data->qpos[y_.q];
    msg.pose.orientation.w = std::cos(0.5 * data->qpos[yaw_.q]);
    msg.pose.orientation.z = std::sin(0.5 * data->qpos[yaw_.q]);
    poses_->publish(msg);
  }

  void on_reset(mjData*) override
  {
    std::lock_guard<std::mutex> guard(lock_);
    pending_.reset();
    pending_stop_.reset();
    active_.reset();
  }

  void cleanup() override
  {
    commands_.reset();
    sway_.reset();
    poses_.reset();
  }

private:
  Axis y_{}, yaw_{};
  double last_ = -1;
  std::unordered_map<std::string, Axis> bodies_;
  std::mutex lock_;
  std::optional<Command> pending_, active_;
  std::optional<double> pending_stop_;
  rclcpp::Subscription<Motion>::SharedPtr commands_, sway_;
  rclcpp::Publisher<Pose>::SharedPtr poses_;
};
}  // namespace visual_grasping

PLUGINLIB_EXPORT_CLASS(visual_grasping::EvaluationMotion, visual_grasping::Plugin)
