// Batch kinematics for following a MoveIt joint path without a service call per sample.
#include <cstring>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <rclcpp/serialization.hpp>
#include <unordered_map>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <urdf_parser/urdf_parser.h>

namespace py = pybind11;

class PathModel
{
public:
  PathModel(const std::string& description, const std::string& semantic, const std::string& frame)
  {
    auto urdf = urdf::parseURDF(description);
    auto srdf = std::make_shared<srdf::Model>();
    if (!urdf || !srdf->initString(*urdf, semantic))
      throw std::invalid_argument("Invalid MoveIt robot descriptions.");
    model_ = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    if (model_->getModelFrame() != frame || !model_->hasLinkModel("Link6") ||
        !model_->hasJointModelGroup("nova5_group"))
      throw std::invalid_argument("Unexpected Nova 5 planning frame or group.");
  }

  std::vector<Eigen::Matrix4d> forward(const Eigen::MatrixXd& joints) const
  {
    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    const auto* group = model_->getJointModelGroup("nova5_group");
    if (joints.cols() != group->getVariableCount() || !joints.allFinite())
      throw std::invalid_argument("Invalid arm joint samples.");
    std::vector<Eigen::Matrix4d> poses;
    for (int i = 0; i < joints.rows(); ++i)
    {
      state.setJointGroupPositions(group, Eigen::VectorXd(joints.row(i).transpose()));
      poses.push_back(state.getGlobalLinkTransform("Link6").matrix());
    }
    return poses;
  }

  // Reuse the actual world objects, tool, padding and allowed collision matrix.
  // This local snapshot is never published back to the controller.
  void snapshot(const py::bytes& serialized)
  {
    std::string data = serialized;
    rclcpp::SerializedMessage buffer(data.size());
    auto& message = buffer.get_rcl_serialized_message();
    std::memcpy(message.buffer, data.data(), data.size());
    message.buffer_length = data.size();
    moveit_msgs::msg::PlanningScene scene;
    rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().deserialize_message(&buffer, &scene);
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
    if (scene.is_diff || !scene_->setPlanningSceneMsg(scene))
      throw std::runtime_error("Expected a complete planning scene for ranking.");
    const auto target = scene_->getWorld()->getObject("visual_grasp_target");
    if (target)
      target_pose_ = target->pose_;
  }

  // Limits use exactly the same joint order as forward().
  Eigen::MatrixXd positionLimits() const
  {
    const auto joints = names();
    Eigen::MatrixXd bounds(joints.size(), 2);
    for (size_t i = 0; i < joints.size(); ++i)
    {
      const auto& limit = model_->getVariableBounds(joints[i]);
      if (!limit.position_bounded_)
        throw std::runtime_error("MPC requires bounded arm joints.");
      bounds.row(i) << limit.min_position_, limit.max_position_;
    }
    return bounds;
  }

  // Re-time a replacement path from a measured stop. The caller checks the
  // resampled path against the current scene before sending any commands.
  Eigen::MatrixXd retime(const Eigen::MatrixXd& joints, const Eigen::VectorXd& velocity,
                         const Eigen::VectorXd& acceleration) const
  {
    const auto* group = model_->getJointModelGroup("nova5_group");
    const auto count = joints.cols();
    if (count != group->getVariableCount() || joints.rows() < 2 || !joints.allFinite() ||
        velocity.size() != count || acceleration.size() != count || !velocity.allFinite() ||
        !acceleration.allFinite() || velocity.minCoeff() <= 0 || acceleration.minCoeff() <= 0)
      throw std::invalid_argument("Expected a finite arm path and positive limits.");

    robot_trajectory::RobotTrajectory trajectory(model_, group);
    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    std::unordered_map<std::string, double> speeds, accelerations;
    for (int j = 0; j < count; ++j)
    {
      const auto& name = group->getVariableNames()[j];
      speeds[name] = velocity[j];
      accelerations[name] = acceleration[j];
    }
    for (int i = 0; i < joints.rows(); ++i)
    {
      state.setJointGroupPositions(group, Eigen::VectorXd(joints.row(i).transpose()));
      if (!state.satisfiesBounds(group))
        throw std::invalid_argument("Corrected trajectory exceeds arm joint limits.");
      trajectory.addSuffixWayPoint(state, 0.);
    }
    trajectory_processing::TimeOptimalTrajectoryGeneration timing(.002, .02, .00001);
    if (!timing.computeTimeStamps(trajectory, speeds, accelerations) || trajectory.getWayPointCount() < 2)
      throw std::runtime_error("MoveIt failed to time-parameterize the corrected path.");

    Eigen::MatrixXd result(trajectory.getWayPointCount(), count + 1);
    for (int i = 0; i < result.rows(); ++i)
    {
      result(i, 0) = trajectory.getWayPointDurationFromStart(i);
      for (int j = 0; j < count; ++j)
        result(i, j + 1) = trajectory.getWayPoint(i).getVariablePosition(group->getVariableNames()[j]);
    }
    return result;
  }

  // Move only the target in a private scene. Never compound successive corrections.
  bool validHorizon(const Eigen::MatrixXd& joints, double opening, const Eigen::Matrix4d& delta)
  {
    return validSamples(joints, Eigen::VectorXd::Constant(1, opening), delta);
  }

  // With one arm state and multiple openings this checks the complete jaw
  // stroke against the same corrected scene used for the MPC horizon.
  bool validSamples(const Eigen::MatrixXd& joints, const Eigen::VectorXd& openings,
                    const Eigen::Matrix4d& delta)
  {
    const auto* group = model_->getJointModelGroup("nova5_group");
    if (!scene_ || !joints.rows() || joints.cols() != group->getVariableCount() ||
        !joints.allFinite() || !delta.allFinite() || !openings.size() || !openings.allFinite() ||
        (openings.size() > 1 && joints.rows() != 1))
      throw std::invalid_argument("Invalid MPC arm or gripper samples.");
    const auto& world = scene_->getWorldNonConst();
    if (!world->hasObject("visual_grasp_target") ||
        !world->setObjectPose("visual_grasp_target", Eigen::Isometry3d(delta) * target_pose_))
      throw std::runtime_error("MPC requires the tracked target in the planning scene.");
    return checkSamples(joints, openings);
  }

  // The reverse stroke has a closed hand and an attached payload. Reject a
  // stale snapshot rather than validating it against the approach scene.
  bool validPayload(const Eigen::MatrixXd& joints, double opening) const
  {
    const auto* group = model_->getJointModelGroup("nova5_group");
    if (!scene_ || !joints.rows() || joints.cols() != group->getVariableCount() ||
        !joints.allFinite() || !std::isfinite(opening))
      throw std::invalid_argument("Invalid payload path samples.");
    if (!scene_->getCurrentState().hasAttachedBody("visual_grasp_target") ||
        scene_->getWorld()->hasObject("visual_grasp_target"))
      throw std::runtime_error("Retreat requires an attached payload in the planning scene.");
    return checkSamples(joints, Eigen::VectorXd::Constant(1, opening));
  }

  bool checkSamples(const Eigen::MatrixXd& joints, const Eigen::VectorXd& openings) const
  {
    const auto* group = model_->getJointModelGroup("nova5_group");
    auto state = scene_->getCurrentState();
    for (int i = 0; i < std::max(joints.rows(), openings.size()); ++i)
    {
      const double opening = openings[openings.size() == 1 ? 0 : i];
      state.setJointPositions("left_finger_joint", &opening);
      state.setJointGroupPositions(group, Eigen::VectorXd(joints.row(joints.rows() == 1 ? 0 : i).transpose()));
      state.update();
      if (!state.satisfiesBounds(group) || scene_->isStateColliding(state))
        return false;
    }
    return true;
  }

  py::tuple evaluate(const Eigen::MatrixXd& joints, double opening, int travel_count,
                     const Eigen::MatrixXd& targets, const Eigen::Matrix3d& intrinsics,
                     int width, int height) const
  {
    const auto* group = model_->getJointModelGroup("nova5_group");
    if (!scene_ || joints.cols() != group->getVariableCount() || !joints.allFinite() ||
        !std::isfinite(opening) || targets.cols() != 3 || !targets.rows() ||
        !model_->hasLinkModel("wrist_camera_optical_frame") || !model_->hasJointModel("left_finger_joint"))
      throw std::invalid_argument("Invalid path or tool for ranking.");

    auto state = scene_->getCurrentState();
    state.setJointPositions("left_finger_joint", &opening);
    auto acm = scene_->getAllowedCollisionMatrix();
    Eigen::MatrixXd metrics(joints.rows(), 3);
    std::vector<Eigen::MatrixXd> jacobians;
    for (int i = 0; i < joints.rows(); ++i)
    {
      if (i == travel_count)
      {
        acm.setEntry("left_finger", "visual_grasp_target", true);
        acm.setEntry("right_finger", "visual_grasp_target", true);
      }
      state.setJointGroupPositions(group, Eigen::VectorXd(joints.row(i).transpose()));
      state.update();
      metrics(i, 0) = scene_->getCollisionEnvUnpadded()->distanceSelf(state, acm);
      metrics(i, 1) = scene_->getCollisionEnv()->distanceRobot(state, acm);
      metrics(i, 2) = visibility(state, targets, intrinsics, width, height);
      jacobians.push_back(state.getJacobian(group));
    }
    return py::make_tuple(metrics, jacobians);
  }

  std::vector<std::string> names() const
  {
    return model_->getJointModelGroup("nova5_group")->getVariableNames();
  }

private:
  // Estimate field of view and jaw occlusion using rays to sampled CAD vertices.
  // Evaluate only the gripper boxes, excluding the camera housing itself.
  static double visibility(moveit::core::RobotState& state, const Eigen::MatrixXd& points,
                           const Eigen::Matrix3d& k, int width, int height)
  {
    const auto& camera = state.getGlobalLinkTransform("wrist_camera_optical_frame");
    const auto inverse = camera.inverse();
    std::vector<Eigen::Vector3d> visible;
    for (int i = 0; i < points.rows(); ++i)
    {
      const Eigen::Vector3d point = points.row(i).transpose();
      const Eigen::Vector3d pixel = k * (inverse * point);
      if (pixel.z() > 0 && pixel.x() >= 0 && pixel.x() < width * pixel.z() &&
          pixel.y() >= 0 && pixel.y() < height * pixel.z())
        visible.push_back(point);
    }
    for (auto* link : state.getRobotModel()->getLinkModelsWithCollisionGeometry())
    {
      for (size_t j = 0; j < link->getShapes().size(); ++j)
      {
        const auto& shape = link->getShapes()[j];
        if (shape->type != shapes::BOX || link->getName() == "wrist_camera_mount")
          continue;
        auto* box = static_cast<const shapes::Box*>(shape.get());
        const Eigen::Vector3d half = Eigen::Map<const Eigen::Vector3d>(box->size) / 2;
        const auto local = state.getCollisionBodyTransform(link, j).inverse();
        const Eigen::Vector3d origin = local * camera.translation();
        visible.erase(std::remove_if(visible.begin(), visible.end(), [&](const Eigen::Vector3d& point) {
          // Intersect the segment with each slab, including parallel rays.
          const Eigen::Vector3d direction = local * point - origin;
          double near = 0., far = 1.;
          for (int axis = 0; axis < 3; ++axis)
          {
            if (std::abs(direction[axis]) < 1e-12)
            {
              if (std::abs(origin[axis]) > half[axis])
                return false;
              continue;
            }
            double a = (-half[axis] - origin[axis]) / direction[axis];
            double b = (half[axis] - origin[axis]) / direction[axis];
            near = std::max(near, std::min(a, b));
            far = std::min(far, std::max(a, b));
            if (far < near)
              return false;
          }
          return true;
        }), visible.end());
      }
    }
    return static_cast<double>(visible.size()) / points.rows();
  }

  moveit::core::RobotModelPtr model_;
  planning_scene::PlanningScenePtr scene_;
  Eigen::Isometry3d target_pose_ = Eigen::Isometry3d::Identity();
};

PYBIND11_MODULE(_visual_grasping_path, module)
{
  py::class_<PathModel>(module, "PathModel")
      .def(py::init<const std::string&, const std::string&, const std::string&>())
      .def("names", &PathModel::names)
      .def("snapshot", &PathModel::snapshot)
      .def("position_limits", &PathModel::positionLimits)
      .def("retime", &PathModel::retime)
      .def("valid_horizon", &PathModel::validHorizon)
      .def("valid_closure", &PathModel::validSamples)
      .def("valid_payload", &PathModel::validPayload)
      .def("evaluate", &PathModel::evaluate)
      .def("forward", &PathModel::forward);
}
