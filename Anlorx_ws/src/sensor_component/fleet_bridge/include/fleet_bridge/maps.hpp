#pragma once
#include "fleet_bridge/tls.hpp"
#include <nlohmann/json.hpp>
#include <map>
namespace fleet {
using Json = nlohmann::json;
namespace fs = std::filesystem;
inline void send(Tls &s,const Json &j) { s.send_frame(j.dump()); }
inline Json recv(Tls &s,std::chrono::seconds timeout=std::chrono::seconds(30)) {
  auto j=Json::parse(s.read_frame(timeout));
  if (j.value("op","")=="error") throw std::runtime_error(j.value("message","peer error"));
  return j;
}
struct Files {
  std::map<std::string,fs::path> sources;
  fs::path pcd_root, osm_root;
  std::string reference;
};
Json manifest(const Files &,const std::atomic_bool &);
std::string fingerprint(const Json &);
void map_job(Tls &,const Files &,const Json &,const std::atomic_bool &);
}
