#include "nodes.hpp"

#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sys/prctl.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace {

static_assert(ATOMIC_BOOL_LOCK_FREE == 2, "Signal handler requires lock-free atomics");
std::atomic<bool> stopping{false};

/** Request shutdown from a POSIX signal handler. / 在 POSIX 信号处理器中设置退出标记。 */
void stop(int) {
  stopping.store(true);
}

/** Install shutdown handlers and watch the supervisor in workers. / 安装退出信号并监测管理进程。 */
void setShutdownSignals(const char* parent_pid) {
  struct sigaction action {};
  action.sa_handler = stop;
  sigemptyset(&action.sa_mask);
  if (sigaction(SIGINT, &action, nullptr) < 0 || sigaction(SIGTERM, &action, nullptr) < 0) {
    throw std::runtime_error("could not install shutdown signals");
  }
  if (parent_pid) {
    if (prctl(PR_SET_PDEATHSIG, SIGTERM) < 0) {
      throw std::runtime_error("could not watch supervisor process");
    }
    // Close the race between exec and registering the signal. / 处理注册信号前管理节点已经退出的情况。
    if (std::to_string(getppid()) != parent_pid) {
      stopping.store(true);
    }
  }
}

}  // namespace

/** Run the supervisor or an internal worker, returning a process exit code. / 运行管理或接收进程并返回退出码。 */
int main(int argc, char** argv) {
  const bool worker = argc >= 4 && std::strcmp(argv[1], "--worker") == 0;
  const std::string sdk_config_path = worker ? argv[2] : "";
  const std::string parent_pid = worker ? argv[3] : "";
  setShutdownSignals(worker ? parent_pid.c_str() : nullptr);
  if (stopping.load()) {
    return 0;
  }
  ros::init(argc, argv, "livox_multi_lidar", ros::init_options::NoSigintHandler);

  ros::CallbackQueue queue;
  ros::NodeHandle node("~");
  node.setCallbackQueue(&queue);
  std::atomic<bool> callbacks_running{true};
  std::thread callbacks([&]() {
    while (callbacks_running.load() && ros::ok()) {
      queue.callAvailable(ros::WallDuration(0.05));
    }
  });

  int status = 0;
  try {
    if (!stopping.load()) {
      status = worker ? livox_multi_lidar_driver::runReceiver(node, sdk_config_path, stopping)
                      : livox_multi_lidar_driver::runSupervisor(node, stopping);
    }
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM(error.what());
    status = 1;
  }
  callbacks_running.store(false);
  callbacks.join();
  ros::shutdown();
  return status;
}
