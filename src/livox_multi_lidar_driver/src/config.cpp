#include "config.hpp"

#include <arpa/inet.h>
#include <json/json.h>
#include <ros/names.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace livox_multi_lidar_driver {
namespace {

/** Check the mapping keys at a configuration location. / 验证配置项的键名及唯一性。 */
void checkKeys(const YAML::Node& node, std::initializer_list<std::string> allowed,
               const std::string& location) {
  if (!node.IsMap()) {
    throw std::runtime_error(location + " must be a mapping");
  }
  std::set<std::string> seen;
  for (const auto& entry : node) {
    const auto key = entry.first.as<std::string>();
    if (std::find(allowed.begin(), allowed.end(), key) == allowed.end() || !seen.insert(key).second) {
      throw std::runtime_error(location + " has an unknown or repeated key: " + key);
    }
  }
}

/** Return the SDK handle for a valid IPv4 string. / 校验 IPv4 并返回 SDK 所用的句柄。 */
std::uint32_t parseAddress(const std::string& ip, const std::string& field) {
  struct in_addr address {};
  if (ip.find('\0') != std::string::npos || inet_pton(AF_INET, ip.c_str(), &address) != 1 ||
      address.s_addr == INADDR_ANY || address.s_addr == INADDR_BROADCAST ||
      IN_MULTICAST(ntohl(address.s_addr))) {
    throw std::runtime_error(field + " must be a unicast IPv4 address: " + ip);
  }
  return address.s_addr;
}

/** Insert one address or topic and reject duplicates. / 检查地址或话题是否重复。 */
void requireUnique(std::set<std::string>& values, const std::string& value, const std::string& field) {
  if (!values.insert(value).second) {
    throw std::runtime_error("duplicate " + field + ": " + value);
  }
}

/** Return a device model from YAML. / 将 YAML 型号转为设备类型。 */
Model parseModel(const std::string& model) {
  if (model == "mid360") {
    return Model::Mid360;
  }
  if (model == "mid360s") {
    return Model::Mid360s;
  }
  throw std::runtime_error("model must be mid360 or mid360s: " + model);
}

/** Check a topic and record it across all output types. / 验证话题名并检查跨消息类型的冲突。 */
void checkTopic(const std::string& topic, std::set<std::string>& topics) {
  std::string error;
  if (topic.size() < 2 || topic.front() != '/' || topic.back() == '/' ||
      topic.find("//") != std::string::npos || !ros::names::validate(topic, error)) {
    throw std::runtime_error("topic must be a canonical absolute ROS name: " + topic + " " + error);
  }
  requireUnique(topics, topic, "topic");
}

/** Check that a frame name is usable in message headers. / 验证消息头中的坐标系名。 */
void checkFrame(const std::string& frame) {
  if (frame.empty() || frame.front() == '/' ||
      std::any_of(frame.begin(), frame.end(), [](unsigned char c) { return c <= 32 || c == 127; })) {
    throw std::runtime_error("invalid TF frame_id: " + frame);
  }
}

/** Parse a group into an IP-sorted vector of devices. / 解析接收组并按设备 IP 排序。 */
ReceiverConfig parseReceiver(const std::string& host_ip, const YAML::Node& lidars,
                             std::set<std::string>& addresses, std::set<std::string>& topics) {
  parseAddress(host_ip, "host_ip");
  requireUnique(addresses, host_ip, "IPv4 address");
  if (!lidars.IsSequence() || lidars.size() == 0) {
    throw std::runtime_error("host " + host_ip + " needs a nonempty lidars list");
  }
  ReceiverConfig receiver{host_ip, {}};
  for (const auto& node : lidars) {
    checkKeys(node, {"model", "ip", "point_topic", "frame_id", "publish_freq", "imu_topic", "imu_frame_id"},
              "lidar on " + host_ip);
    const auto ip = node["ip"].as<std::string>();
    LidarConfig lidar{parseModel(node["model"].as<std::string>()), ip, parseAddress(ip, "lidar ip"),
                      node["point_topic"].as<std::string>(), node["frame_id"].as<std::string>(),
                      node["publish_freq"] ? node["publish_freq"].as<double>() : 10.0, {}, {}};
    requireUnique(addresses, lidar.ip, "IPv4 address");
    checkTopic(lidar.point_topic, topics);
    checkFrame(lidar.frame_id);
    if (!std::isfinite(lidar.publish_freq) || lidar.publish_freq < 0.5 || lidar.publish_freq > 100.0) {
      throw std::runtime_error("publish_freq must be between 0.5 and 100 Hz for " + lidar.ip);
    }
    if (node["imu_topic"]) {
      lidar.imu_topic = node["imu_topic"].as<std::string>();
      lidar.imu_frame_id = node["imu_frame_id"] ? node["imu_frame_id"].as<std::string>() : lidar.frame_id;
      checkTopic(lidar.imu_topic, topics);
      checkFrame(lidar.imu_frame_id);
    } else if (node["imu_frame_id"]) {
      throw std::runtime_error("imu_frame_id requires imu_topic for " + lidar.ip);
    }
    receiver.lidars.push_back(std::move(lidar));
  }
  std::sort(receiver.lidars.begin(), receiver.lidars.end(),
            [](const LidarConfig& a, const LidarConfig& b) { return a.ip < b.ip; });
  return receiver;
}

/** Return five SDK UDP ports starting at the device or host offset. / 生成设备端或接收端的五个 SDK UDP 端口。 */
Json::Value sdkPorts(unsigned offset) {
  Json::Value ports(Json::objectValue);
  ports["cmd_data_port"] = 56100u + offset;
  ports["push_msg_port"] = 56200u + offset;
  ports["point_data_port"] = 56300u + offset;
  ports["imu_data_port"] = 56400u + offset;
  ports["log_data_port"] = 56500u + offset;
  return ports;
}

/** Fill one model section with an explicit list of reachable device IPs. / 按型号填入显式设备地址清单。 */
void appendModel(Json::Value& root, const ReceiverConfig& receiver, Model model, const char* sdk_key) {
  Json::Value addresses(Json::arrayValue);
  for (const auto& lidar : receiver.lidars) {
    if (lidar.model == model) {
      addresses.append(lidar.ip);
    }
  }
  if (!addresses.empty()) {
    auto host = sdkPorts(1);
    host["host_ip"] = receiver.host_ip;
    host["lidar_ip"] = std::move(addresses);
    root[sdk_key]["lidar_net_info"] = sdkPorts(0);
    root[sdk_key]["host_net_info"].append(std::move(host));
  }
}

}  // namespace

bool LidarConfig::operator==(const LidarConfig& other) const {
  return std::tie(model, ip, point_topic, frame_id, publish_freq, imu_topic, imu_frame_id) ==
         std::tie(other.model, other.ip, other.point_topic, other.frame_id, other.publish_freq,
                  other.imu_topic, other.imu_frame_id);
}

bool ReceiverConfig::operator==(const ReceiverConfig& other) const {
  return host_ip == other.host_ip && lidars == other.lidars;
}

DriverConfig loadConfig(const std::string& path) {
  const auto documents = YAML::LoadAllFromFile(path);
  if (documents.size() != 1) {
    throw std::runtime_error("expected one YAML document in " + path);
  }
  const auto& root = documents.front();
  checkKeys(root, {"receivers"}, "configuration");
  const auto receivers = root["receivers"];
  if (!receivers.IsSequence()) {
    throw std::runtime_error("receivers must be a list");
  }
  DriverConfig config;
  std::set<std::string> addresses;
  std::set<std::string> topics;
  for (const auto& node : receivers) {
    checkKeys(node, {"host_ip", "lidars"}, "receiver");
    const auto host_ip = node["host_ip"].as<std::string>();
    config.emplace(host_ip, parseReceiver(host_ip, node["lidars"], addresses, topics));
  }
  return config;
}

ReceiverConfig loadReceiverConfig(const std::string& path) {
  const YAML::Node root = YAML::LoadFile(path);
  std::set<std::string> addresses;
  std::set<std::string> topics;
  return parseReceiver(root["host_ip"].as<std::string>(), root["lidar_configs"], addresses, topics);
}

std::string makeSdkConfig(const ReceiverConfig& receiver) {
  Json::Value root(Json::objectValue);
  root["master_sdk"] = true;
  root["host_ip"] = receiver.host_ip;
  appendModel(root, receiver, Model::Mid360, "MID360");
  appendModel(root, receiver, Model::Mid360s, "Mid360s");
  for (const auto& lidar : receiver.lidars) {
    Json::Value node(Json::objectValue);
    node["model"] = lidar.model == Model::Mid360 ? "mid360" : "mid360s";
    node["ip"] = lidar.ip;
    node["point_topic"] = lidar.point_topic;
    node["frame_id"] = lidar.frame_id;
    node["publish_freq"] = lidar.publish_freq;
    if (!lidar.imu_topic.empty()) {
      node["imu_topic"] = lidar.imu_topic;
      node["imu_frame_id"] = lidar.imu_frame_id;
    }
    root["lidar_configs"].append(std::move(node));
  }
  return root.toStyledString();
}

}  // namespace livox_multi_lidar_driver
