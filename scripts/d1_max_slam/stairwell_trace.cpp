// Observe the mapper's ROS 2 boundary without changing its executables or QoS.
// Both inputs and Odometry begin with a Header whose first member is Time.
#include <rcl/publisher.h>
#include <rcl/subscription.h>
#include <dlfcn.h>
#include <time.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
void record(const char *topic, const void *message) {
    static FILE *stream = std::fopen(std::getenv("D1_MAPPING_TRACE"), "w");
    if (!stream) std::abort();
    int32_t sec;
    uint32_t ns;
    std::memcpy(&sec, message, sizeof(sec));
    std::memcpy(&ns, static_cast<const char *>(message) + sizeof(sec), sizeof(ns));
    timespec wall;
    clock_gettime(CLOCK_MONOTONIC, &wall);
    std::fprintf(stream, "%s,%d%09u,%ld%09ld\n", topic, sec, ns, wall.tv_sec, wall.tv_nsec);
}
}  // namespace

extern "C" rcl_ret_t rcl_take(const rcl_subscription_t *sub, void *msg, rmw_message_info_t *info,
                              rmw_subscription_allocation_t *alloc) {
    static auto take = reinterpret_cast<decltype(&rcl_take)>(dlsym(RTLD_NEXT, "rcl_take"));
    const auto status = take(sub, msg, info, alloc);
    if (status == RCL_RET_OK) {
        const auto *name = rcl_subscription_get_topic_name(sub);
        if (std::strcmp(name, "/front_lidar/imu") == 0) {
            record("imu", msg);
            // Only stepped playback uses this pipe. Gate the sender at half
            // the upstream queue depth without changing the subscriber QoS.
            static const char *fd = std::getenv("D1_IMU_ACK_FD");
            static int count = 0;
            if (fd && ++count % 5 == 0 && write(std::atoi(fd), "i", 1) != 1) std::abort();
        }
        if (std::strcmp(name, "/d1_max_slam/fast_lio/points") == 0) record("scan", msg);
    }
    return status;
}

extern "C" rcl_ret_t rcl_publish(const rcl_publisher_t *pub, const void *msg,
                                 rmw_publisher_allocation_t *alloc) {
    static auto publish = reinterpret_cast<decltype(&rcl_publish)>(dlsym(RTLD_NEXT, "rcl_publish"));
    const auto status = publish(pub, msg, alloc);
    if (status == RCL_RET_OK && std::strcmp(rcl_publisher_get_topic_name(pub), "/Odometry") == 0)
        record("odom", msg);
    return status;
}
