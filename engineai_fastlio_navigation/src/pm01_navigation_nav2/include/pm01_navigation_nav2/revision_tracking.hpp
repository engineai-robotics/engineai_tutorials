#pragma once

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <string>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <action_msgs/msg/goal_status_array.hpp>

namespace pm01_fastlio_nav {
inline std::string sessionKey() {
  const auto value = std::getenv("PM01_NAV_SESSION_ID");
  return value ? value : "";
}
inline std::string field(const diagnostic_msgs::msg::DiagnosticStatus & s, const std::string & key) {
  for (const auto & kv : s.values) if (kv.key == key) return kv.value;
  return {};
}
inline int64_t integer(const std::string & text) {
  try {
    size_t used = 0;
    auto value = std::stoll(text, &used);
    return used == text.size() ? value : -1;
  } catch (...) { return -1; }
}
inline std::string goalKey(const std::array<uint8_t, 16> & uuid) {
  static constexpr char hex[] = "0123456789abcdef";
  std::string key;
  for (const auto b : uuid) { key.push_back(hex[b >> 4]); key.push_back(hex[b & 15]); }
  return key;
}
inline void addField(diagnostic_msgs::msg::DiagnosticStatus & status,
                     const std::string & key, const std::string & value) {
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = value;
  status.values.push_back(std::move(item));
}
}  // namespace pm01_fastlio_nav
