#include "config.hpp"
#include "nodes.hpp"

#include <fcntl.h>
#include <ros/ros.h>
#include <spawn.h>
#include <sys/inotify.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <thread>

extern char** environ;

namespace livox_multi_lidar_driver {
namespace {

using Clock = std::chrono::steady_clock;

/** Watch the directory so atomic replacement keeps triggering reloads. / 监听父目录以支持原子替换。 */
class FileWatch {
 public:
  /** Watch writes and replacements at path. / 监听指定文件的写入和替换。 */
  explicit FileWatch(const std::string& path) {
    const auto slash = path.find_last_of('/');
    directory_ = slash == std::string::npos ? "." : path.substr(0, slash + 1);
    basename_ = path.substr(slash == std::string::npos ? 0 : slash + 1);
    fd_ = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(), "inotify_init1");
    }
    watch_ = addWatch();
    if (watch_ < 0) {
      const int error = errno;
      close(fd_);
      throw std::system_error(error, std::generic_category(), "inotify watch " + directory_);
    }
  }

  /** Release the inotify descriptor. / 释放监听描述符。 */
  ~FileWatch() { close(fd_); }
  FileWatch(const FileWatch&) = delete;
  FileWatch& operator=(const FileWatch&) = delete;

  /** Drain queued events and report whether the config needs reloading. / 读取事件并返回是否需要重新加载。 */
  bool changed() {
    if (watch_ < 0) {
      watch_ = addWatch();
      if (watch_ >= 0) {
        return true;
      }
    }
    bool dirty = false;
    alignas(inotify_event) char buffer[4096];
    for (;;) {
      const ssize_t bytes = read(fd_, buffer, sizeof(buffer));
      if (bytes <= 0) {
        if (bytes < 0 && errno == EINTR) {
          continue;
        }
        return dirty;
      }
      for (ssize_t offset = 0; offset < bytes;) {
        const auto* event = reinterpret_cast<const inotify_event*>(buffer + offset);
        if (event->wd == watch_ && (event->mask & (IN_IGNORED | IN_DELETE_SELF | IN_MOVE_SELF))) {
          if (!(event->mask & IN_IGNORED)) {
            inotify_rm_watch(fd_, watch_);
          }
          watch_ = -1;
          dirty = true;
        }
        dirty = dirty || (event->mask & IN_Q_OVERFLOW) ||
                (event->wd == watch_ && event->len && basename_ == event->name);
        offset += sizeof(inotify_event) + event->len;
      }
    }
  }

 private:
  /** Attach the directory watch and return its descriptor. / 注册目录监听并返回监听编号。 */
  int addWatch() const {
    return inotify_add_watch(fd_, directory_.c_str(), IN_CLOSE_WRITE | IN_MOVED_TO | IN_MOVED_FROM |
                             IN_DELETE | IN_DELETE_SELF | IN_MOVE_SELF | IN_ONLYDIR);
  }

  std::string directory_;
  std::string basename_;
  int fd_ = -1;
  int watch_ = -1;
};

/** Own one immutable file shared by the worker and the SDK. / 管理工作进程与 SDK 共用的配置快照。 */
class Snapshot {
 public:
  /** Write one validated receiver's SDK settings to a private file. / 为接收组写入私有配置文件。 */
  explicit Snapshot(const ReceiverConfig& config) {
    const auto contents = makeSdkConfig(config);
    char name[] = "/tmp/livox_multi_lidar_XXXXXX";
    const int fd = mkostemp(name, O_CLOEXEC);
    if (fd < 0) {
      throw std::system_error(errno, std::generic_category(), "create SDK config");
    }
    path_ = name;
    bool saved = true;
    {
      const auto file = std::unique_ptr<FILE, decltype(&fclose)>(fdopen(fd, "w"), &fclose);
      if (!file) {
        close(fd);
        saved = false;
      } else {
        saved = fwrite(contents.data(), 1, contents.size(), file.get()) == contents.size() &&
                fflush(file.get()) == 0;
      }
    }
    if (!saved) {
      unlink(path_.c_str());
      throw std::runtime_error("could not write SDK config for " + config.host_ip);
    }
  }

  /** Remove the snapshot after its worker is reaped. / 在进程回收后清理配置快照。 */
  ~Snapshot() { unlink(path_.c_str()); }
  Snapshot(const Snapshot&) = delete;
  Snapshot& operator=(const Snapshot&) = delete;

  /** Return the temporary configuration path. / 返回配置快照路径。 */
  const std::string& path() const { return path_; }

 private:
  std::string path_;
};

struct Worker {
  /** Prepare a receiver and its snapshot before spawning. / 启动前准备接收组及其快照。 */
  explicit Worker(const ReceiverConfig& settings) : config(settings), snapshot(config) {}
  ReceiverConfig config;
  Snapshot snapshot;
  pid_t pid = 0;
  Clock::time_point restart_at{};
};

/** Reap an exited child and update its retry time. / 回收已退出进程并安排重试。 */
void reap(Worker& worker, bool wait = false) {
  if (worker.pid <= 0) {
    return;
  }
  int status = 0;
  pid_t result;
  do {
    result = waitpid(worker.pid, &status, wait ? 0 : WNOHANG);
  } while (result == -1 && errno == EINTR);
  if (result == worker.pid || (result < 0 && errno == ECHILD)) {
    if (result == worker.pid && (!WIFEXITED(status) || WEXITSTATUS(status) != 0)) {
      ROS_WARN_STREAM("Receiver " << worker.config.host_ip << " (PID " << worker.pid
                      << ") exited with wait status " << status);
    }
    worker.pid = 0;
    worker.restart_at = Clock::now() + std::chrono::seconds(3);
  }
}

/** Start a worker on its own host IP with a unique ROS node name. / 为一个接收 IP 启动独立 ROS 节点。 */
void start(Worker& worker) {
  std::string suffix = worker.config.host_ip;
  std::replace(suffix.begin(), suffix.end(), '.', '_');
  std::array<std::string, 7> arguments = {{
      "livox_multi_lidar_driver_node", "--worker", worker.snapshot.path(), std::to_string(getpid()),
      "__name:=receiver_" + suffix, "__ns:=" + ros::this_node::getName(),
      "__master:=" + ros::master::getURI()}};
  std::array<char*, 8> argv{};
  for (std::size_t i = 0; i < arguments.size(); ++i) {
    argv[i] = &arguments[i][0];
  }
  pid_t pid = 0;
  const int result = posix_spawn(&pid, "/proc/self/exe", nullptr, nullptr, argv.data(), environ);
  if (result == 0) {
    worker.pid = pid;
    ROS_INFO_STREAM("Started receiver " << worker.config.host_ip << " (PID " << pid << ") for "
                    << worker.config.lidars.size() << " LiDAR(s)");
  } else {
    ROS_ERROR_STREAM("Could not start receiver " << worker.config.host_ip << ": "
                     << std::generic_category().message(result));
    worker.restart_at = Clock::now() + std::chrono::seconds(3);
  }
}

/** Stop affected children and reap them before opening replacement sockets. / 先回收受影响的进程，再绑定新配置的套接字。 */
void stopWorkers(const std::vector<Worker*>& workers) {
  for (auto* worker : workers) {
    if (worker->pid > 0) {
      kill(worker->pid, SIGTERM);
    }
  }
  const auto deadline = Clock::now() + std::chrono::seconds(3);
  bool waiting;
  do {
    waiting = false;
    for (auto* worker : workers) {
      reap(*worker);
      waiting = waiting || worker->pid > 0;
    }
    if (waiting) {
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
  } while (waiting && Clock::now() < deadline);
  for (auto* worker : workers) {
    if (worker->pid > 0) {
      kill(worker->pid, SIGKILL);
      reap(*worker, true);
    }
  }
}

/** Manage per-IP processes and stage valid snapshots before replacing running workers. / 按 IP 管理进程并预先生成新配置。 */
class Supervisor {
 public:
  /** Stop and reap owned processes at shutdown. / 退出时停止并回收所属进程。 */
  ~Supervisor() {
    std::vector<Worker*> active;
    for (auto& entry : workers_) {
      active.push_back(entry.second.get());
    }
    stopWorkers(active);
  }

  /** Apply a validated complete YAML configuration. / 应用已验证的完整配置。 */
  void apply(const DriverConfig& config) {
    Workers next;
    for (const auto& entry : config) {
      const auto current = workers_.find(entry.first);
      if (current != workers_.end() && current->second->config == entry.second) {
        next.emplace(entry.first, current->second);
      } else {
        next.emplace(entry.first, std::make_shared<Worker>(entry.second));
      }
    }
    std::vector<Worker*> affected;
    for (auto& entry : workers_) {
      const auto replacement = next.find(entry.first);
      if (replacement == next.end() || replacement->second != entry.second) {
        affected.push_back(entry.second.get());
      }
    }
    stopWorkers(affected);
    workers_.swap(next);
    ROS_INFO_STREAM("Applied Livox configuration for " << workers_.size() << " receiver IP(s)");
  }

  /** Reap failures and retry each group on its own timer. / 回收退出的进程并按接收组独立重试。 */
  void poll() {
    for (auto& entry : workers_) {
      auto& worker = *entry.second;
      reap(worker);
      if (worker.pid == 0 && Clock::now() >= worker.restart_at) {
        start(worker);
      }
    }
  }

 private:
  using Workers = std::map<std::string, std::shared_ptr<Worker>>;
  Workers workers_;
};

}  // namespace

int runSupervisor(const ros::NodeHandle& node, const std::atomic<bool>& stopping) {
  std::string config_path;
  if (!node.getParam("config_file", config_path) || config_path.empty()) {
    throw std::runtime_error("required ROS parameter ~config_file is missing");
  }
  FileWatch watch(config_path);
  Supervisor supervisor;
  supervisor.apply(loadConfig(config_path));
  while (!stopping.load() && ros::ok()) {
    if (watch.changed()) {
      try {
        supervisor.apply(loadConfig(config_path));
      } catch (const std::exception& error) {
        ROS_ERROR_STREAM("Keeping current receiver configuration. YAML reload failed for "
                         << config_path << ": " << error.what());
      }
    }
    if (!stopping.load()) {
      supervisor.poll();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return 0;
}

}  // namespace livox_multi_lidar_driver
