#include "recycle_solo/pose_store.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <utility>

#include <yaml-cpp/yaml.h>

namespace recycle_solo
{

namespace
{
// map 의 이름(키)만 순서대로 모은다
template<typename Map>
std::vector<std::string> keysOf(const Map & items)
{
  std::vector<std::string> names;
  for (const auto & item : items) {
    names.push_back(item.first);
  }
  return names;
}
}  // namespace

PoseStore::PoseStore(std::string path)
: path_(std::move(path))
{
  if (std::filesystem::exists(path_)) {
    reload();
  }
}

bool PoseStore::reload()
{
  std::map<std::string, ArmJoints> poses;
  std::map<std::string, std::vector<std::string>> sequences;
  try {
    const YAML::Node root = YAML::LoadFile(path_);
    for (const auto & item : root["poses"]) {
      const auto name = item.first.as<std::string>();
      const auto values = item.second.as<std::vector<double>>();
      if (values.size() != 4) {
        std::cerr << "자세 " << name << ": 값이 4개가 아님, 건너뜀\n";
        continue;
      }
      poses[name] = {values[0], values[1], values[2], values[3]};
    }
    for (const auto & item : root["sequences"]) {
      sequences[item.first.as<std::string>()] = item.second.as<std::vector<std::string>>();
    }
  } catch (const YAML::Exception & e) {
    std::cerr << "자세 파일을 못 읽음 (" << path_ << "): " << e.what() << "\n";
    return false;
  }
  poses_ = std::move(poses);
  sequences_ = std::move(sequences);
  return true;
}

bool PoseStore::save() const
{
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "poses" << YAML::Value << YAML::BeginMap;
  for (const auto & [name, joints] : poses_) {
    out << YAML::Key << name << YAML::Value << YAML::Flow << YAML::BeginSeq;
    for (double value : joints) {
      out << value;
    }
    out << YAML::EndSeq;
  }
  out << YAML::EndMap;
  out << YAML::Key << "sequences" << YAML::Value << YAML::BeginMap;
  for (const auto & [name, steps] : sequences_) {
    out << YAML::Key << name << YAML::Value << YAML::Flow << steps;
  }
  out << YAML::EndMap;
  out << YAML::EndMap;

  std::filesystem::create_directories(std::filesystem::path(path_).parent_path());
  std::ofstream file(path_);
  if (!file) {
    std::cerr << "자세 파일을 못 씀: " << path_ << "\n";
    return false;
  }
  file << out.c_str() << "\n";
  return true;
}

std::optional<ArmJoints> PoseStore::pose(const std::string & name) const
{
  const auto it = poses_.find(name);
  if (it == poses_.end()) {
    return std::nullopt;
  }
  return it->second;
}

void PoseStore::setPose(const std::string & name, const ArmJoints & joints)
{
  poses_[name] = joints;
}

std::optional<std::vector<std::string>> PoseStore::sequence(const std::string & name) const
{
  const auto it = sequences_.find(name);
  if (it == sequences_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::vector<std::string> PoseStore::poseNames() const
{
  return keysOf(poses_);
}

std::vector<std::string> PoseStore::sequenceNames() const
{
  return keysOf(sequences_);
}

}  // namespace recycle_solo
