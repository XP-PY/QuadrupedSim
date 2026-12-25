cmake_minimum_required(VERSION 3.18)
project(wrist_m3t LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(Eigen3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)
find_package(glfw3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui imgcodecs calib3d features2d)
find_package(OpenMP REQUIRED)
find_package(pybind11 CONFIG REQUIRED)
# The wrist stream provides aligned RGB-D, so camera SDKs and the optional
# texture descriptor module are not needed.
set(units common body camera color_histograms renderer_geometry renderer
    basic_depth_renderer normal_renderer silhouette_renderer model depth_model
    region_model modality region_modality depth_modality link constraint
    soft_constraint optimizer detector tracker viewer publisher subscriber refiner)
list(TRANSFORM units PREPEND "${M3T_SOURCE}/src/")
list(TRANSFORM units APPEND ".cpp")
add_library(m3t STATIC ${units})
set_target_properties(m3t PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(m3t PUBLIC "${M3T_SOURCE}/include" "${M3T_SOURCE}/third_party")
target_link_libraries(m3t PUBLIC Eigen3::Eigen OpenGL::GL GLEW::GLEW glfw
    ${OpenCV_LIBRARIES} OpenMP::OpenMP_CXX)
pybind11_add_module(wrist_m3t NO_EXTRAS binding.cpp)
target_link_libraries(wrist_m3t PRIVATE m3t)
