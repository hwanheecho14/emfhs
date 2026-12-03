#include "ros2_runtime.hpp"

#include <atomic>
#include <mutex>
#include <thread>

namespace drone_sim
{

struct Ros2Runtime::Impl
{
  std::mutex mutex;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread spin_thread;
  std::atomic<bool> running{false};
};

Ros2Runtime & Ros2Runtime::Instance()
{
  static Ros2Runtime instance;
  return instance;
}

Ros2Runtime::Ros2Runtime()
: impl_(std::make_unique<Impl>())
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!rclcpp::ok()) {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
  }
  impl_->executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  impl_->running.store(true);
  impl_->spin_thread = std::thread([this]() {
    while (impl_->running.load() && rclcpp::ok()) {
      impl_->executor->spin_some(std::chrono::milliseconds(10));
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });
}

Ros2Runtime::~Ros2Runtime()
{
  impl_->running.store(false);
  if (impl_->spin_thread.joinable()) {
    impl_->spin_thread.join();
  }
}

void Ros2Runtime::AddNode(const rclcpp::Node::SharedPtr & node)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->executor && node) {
    impl_->executor->add_node(node);
  }
}

void Ros2Runtime::RemoveNode(const rclcpp::Node::SharedPtr & node)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->executor && node) {
    impl_->executor->remove_node(node);
  }
}

}  // namespace drone_sim
