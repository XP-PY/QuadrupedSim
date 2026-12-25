// Sample the live solver contacts before the next physics step. The controller
// snapshot does not contain contact constraints, and actuator torque includes
// inertia and linkage reaction forces unrelated to an object's grip.
#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>

#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace visual_grasping
{
using Device = mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase;

class PadForces final : public Device
{
  using Reading = sensor_msgs::msg::JointState;

public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) override
  {
    model_ = model;
    left_ = mj_name2id(model, mjOBJ_GEOM, "left_pad");
    right_ = mj_name2id(model, mjOBJ_GEOM, "right_pad");
    drive_ = mj_name2id(model, mjOBJ_ACTUATOR, "gripper_close");
    if (left_ < 0 || right_ < 0 || drive_ < 0)
      return false;
    const int joint = model->actuator_trnid[2 * drive_];
    if (joint < 0 || model->jnt_type[joint] != mjJNT_HINGE)
      return false;
    // One position request drives the whole stroke. Limit the reference slew
    // inside the drive so that the full-stroke command cannot slam the pads.
    increment_ = 5.0 * model->opt.timestep;
    publisher_ = node->create_publisher<Reading>("/nova5_gripper/pad_forces", 5);
    on_reset(data);
    return true;
  }

  void pre_step(mjData* data) override
  {
    double& input = data->ctrl[drive_];
    if (input != applied_)
      target_ = input;
    applied_ = input = std::min(target_, applied_ + increment_);
    if (data->time >= sampled_ && data->time - sampled_ < .0049)
      return;
    sampled_ = data->time;
    mjtNum axis[3];
    mju_sub3(axis, data->geom_xpos + 3 * right_, data->geom_xpos + 3 * left_);
    if (mju_normalize3(axis) < 1e-9)
      return;
    std::array<double, 2> loads{};
    for (int i = 0; i < data->ncon; ++i)
    {
      const auto& contact = data->contact[i];
      const int a = contact.geom[0], b = contact.geom[1];
      const bool first = a == left_ || a == right_;
      const bool second = b == left_ || b == right_;
      if (first == second || contact.efc_address < 0)
        continue;
      const bool left = (first ? a : b) == left_;
      // Contact normals point from geom 0 to geom 1. Reject the back and
      // edges of the pads and exclude tangential friction from the signal.
      const double projection = mju_dot3(axis, contact.frame) * (first == left ? 1.0 : -1.0);
      if (projection < .5)
        continue;
      mjtNum wrench[6]{};
      mj_contactForce(model_, data, i, wrench);
      loads[left ? 0 : 1] += std::max(0.0, projection * wrench[0]);
    }
    if (std::unique_lock<std::mutex> guard(mutex_, std::try_to_lock); guard)
    {
      stamp_ = data->time;
      loads_ = loads;
    }
  }

  void update_write(const mjModel*, mjData*) override
  {
    Reading msg;
    {
      std::unique_lock<std::mutex> guard(mutex_, std::try_to_lock);
      if (!guard || stamp_ < 0. || published_ == stamp_)
        return;
      published_ = stamp_;
      msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(stamp_ * 1e9)));
      msg.effort = {loads_[0], loads_[1]};
    }
    // The two virtual prismatic sensor axes report compressive forces in N.
    msg.name = {"left_pad", "right_pad"};
    publisher_->publish(msg);
  }

  void on_reset(mjData* data) override
  {
    applied_ = target_ = data->ctrl[drive_];
    sampled_ = -1.;
    std::lock_guard<std::mutex> guard(mutex_);
    stamp_ = published_ = -1.;
  }

  void cleanup() override { publisher_.reset(); }

private:
  const mjModel* model_ = nullptr;
  int left_ = -1, right_ = -1, drive_ = -1;
  double applied_ = 0., target_ = 0., increment_ = 0., sampled_ = -1.;
  double stamp_ = -1., published_ = -1.;
  std::array<double, 2> loads_{};
  std::mutex mutex_;
  rclcpp::Publisher<Reading>::SharedPtr publisher_;
};
}  // namespace visual_grasping

PLUGINLIB_EXPORT_CLASS(visual_grasping::PadForces, visual_grasping::Device)
