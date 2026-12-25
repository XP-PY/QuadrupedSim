// Feed the official M3T tracker an aligned, moving wrist camera. The world
// frame is the arm planning frame. Both images use the RGB intrinsics.
#include <m3t/depth_modality.h>
#include <m3t/region_modality.h>
#include <m3t/tracker.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <optional>
#include <opencv2/imgproc.hpp>

namespace py = pybind11;
using Transform = m3t::Transform3fA;
using Matrix = Eigen::Matrix4f;
template <typename T>
using Image = py::array_t<T, py::array::c_style>;

template <typename Base>
class WristCamera final : public Base {
 public:
  WristCamera(const std::string& name, m3t::Intrinsics k) : Base(name) {
    this->intrinsics_ = k;
  }
  bool SetUp() override { return this->set_up_ = true; }
  bool UpdateImage(bool) override { return !this->image_.empty(); }
  void Feed(const cv::Mat& image, const Matrix& camera_pose) {
    this->set_camera2world_pose(Transform(camera_pose));
    image.copyTo(this->image_);
  }
};

class WristTracker {
  using Color = WristCamera<m3t::ColorCamera>;
  using Depth = WristCamera<m3t::DepthCamera>;
  std::shared_ptr<Color> color_;
  std::shared_ptr<Depth> depth_;
  std::shared_ptr<m3t::Body> body_;
  m3t::Tracker tracker_{"wrist"};
  int frame_ = 0;

 public:
  WristTracker(const std::string& folder, const Eigen::Matrix3f& k, int w, int h, int divides) {
    m3t::Intrinsics intrinsics{k(0,0), k(1,1), k(0,2), k(1,2), w, h};
    color_ = std::make_shared<Color>("rgb", intrinsics);
    depth_ = std::make_shared<Depth>("depth", intrinsics);
    body_ = std::make_shared<m3t::Body>("object", folder + "/mesh.obj", 1.f,
                                        true, false, Transform::Identity());
    auto region_model = std::make_shared<m3t::RegionModel>(
        "region", body_, folder + "/region.bin", 0.8f, divides);
    auto depth_model = std::make_shared<m3t::DepthModel>(
        "depth", body_, folder + "/depth.bin", 0.8f, divides);
    auto region = std::make_shared<m3t::RegionModality>("region", body_, color_, region_model);
    auto depth = std::make_shared<m3t::DepthModality>("depth", body_, depth_, depth_model);
    region->MeasureOcclusions(depth_);
    depth->MeasureOcclusions();
    auto link = std::make_shared<m3t::Link>("object", body_);
    link->AddModality(region);
    link->AddModality(depth);
    tracker_.AddOptimizer(std::make_shared<m3t::Optimizer>("object", link));
    if (!tracker_.SetUp()) throw std::runtime_error("M3T setup failed.");
  }

  Matrix step(Image<uint8_t> rgb, Image<uint16_t> depth, const Matrix& camera_pose,
              const std::optional<Matrix>& seed) {
    auto k = color_->intrinsics();
    if (rgb.ndim() != 3 || rgb.shape(0) != k.height || rgb.shape(1) != k.width ||
        rgb.shape(2) != 3 || depth.ndim() != 2 || depth.shape(0) != k.height ||
        depth.shape(1) != k.width)
      throw std::invalid_argument("M3T camera resolution changed.");
    cv::Mat bgr;
    cv::cvtColor(cv::Mat(k.height, k.width, CV_8UC3, const_cast<uint8_t*>(rgb.data())),
                 bgr, cv::COLOR_RGB2BGR);
    color_->Feed(bgr, camera_pose);
    depth_->Feed(cv::Mat(k.height, k.width, CV_16UC1, const_cast<uint16_t*>(depth.data())), camera_pose);
    if (seed) {
      tracker_.StopTracking();
      body_->set_body2world_pose(Transform(*seed));
      tracker_.StartTracking();
      if (!tracker_.CalculateConsistentPoses() || !tracker_.ExecuteStartingStep(0))
        throw std::runtime_error("M3T could not initialize modalities.");
      frame_ = 0;
    } else if (!tracker_.ExecuteTrackingStep(++frame_)) {
      throw std::runtime_error("M3T tracking step failed.");
    }
    return body_->body2world_pose().matrix();
  }
};

PYBIND11_MODULE(wrist_m3t, m) {
  py::class_<WristTracker>(m, "Tracker")
      .def(py::init<const std::string&, const Eigen::Matrix3f&, int, int, int>())
      .def("step", &WristTracker::step);
}
