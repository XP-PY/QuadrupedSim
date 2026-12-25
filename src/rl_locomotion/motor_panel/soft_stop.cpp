// Optional, one-way soft stop for the standard D1 Max SDK 0.1.1.
// Never acquire control or clear a stop. A callback is not proof of physical rest.
#include <arpa/inet.h>

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include "robot_sdk/sdk_client.hpp"

class StopAck final : public robot_sdk::IControlCallback {
 public:
  void OnSoftEmergencyStop(bool on) override {
    if (on) acknowledged.store(true);
  }
  std::atomic<bool> acknowledged{false};
};

int main(int argc, char** argv) {
  in_addr ip{};
  if (argc != 2 || inet_pton(AF_INET, argv[1], &ip) != 1) {
    std::cerr << "Expected one robot IPv4 address.\n";
    return 2;
  }
  robot_sdk::ConnectionConfig config;
  config.connect_timeout_ms = 650;
  config.auto_reconnect = false;
  auto ack = std::make_shared<StopAck>();
  robot_sdk::SDKClient client([](const std::error_code&) {}, config);
  client.SetControlCallback(ack);
  if (client.Connect(argv[1], "8082", true) || !client.IsConnected()) return 3;
  if (client.SoftEmergencyStop(true)) return 4;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(800);
  while (!ack->acknowledged.load() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (!ack->acknowledged.load()) return 5;
  std::cout << "Soft stop acknowledged. Verify the actual robot state.\n";
  return 0;
}
