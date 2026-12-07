#include "fleet_bridge/maps.hpp"
#include <algorithm>
#include <array>
#include <fstream>
#include <regex>
#include <fcntl.h>
#include <unistd.h>
namespace fleet {
namespace {
constexpr size_t block=256*1024;
const std::array<std::string,3> kinds={"pcd","osm","projector"};
const std::map<std::string,std::string> names={{"pcd","pointcloud_map.pcd"},{"osm","lanelet2_map.osm"},{"projector","map_projector_info.yaml"}};
const std::map<std::string,uint64_t> limits={{"pcd",8ull<<30},{"osm",96ull<<20},{"projector",64ull<<10}};
void check(bool ok,const char *msg) { if (!ok) throw std::runtime_error(msg); }
template<class Consume>
void read_file(const fs::path &path,const std::atomic_bool &run,Consume consume) {
  std::ifstream in(path,std::ios::binary);
  check(in.is_open(),"cannot open source map");
  std::array<char,block> buf;
  while (run && in) {
    in.read(buf.data(),buf.size());
    if (auto n=in.gcount()) consume(buf.data(),static_cast<size_t>(n));
  }
  check(run && in.eof() && !in.bad(),"map read interrupted");
}
fs::path directory(const fs::path &base,const std::string &rel,const std::string &version) {
  check(base.is_absolute(),"destination root must be absolute");
  check(std::regex_match(version,std::regex("[0-9a-f]{32}")),"invalid map version");
  check(rel.empty() || (rel.size()<=180 && std::regex_match(rel,std::regex("[A-Za-z0-9][A-Za-z0-9_-]{0,47}(/[A-Za-z0-9][A-Za-z0-9_-]{0,47})*"))),"invalid destination");
  fs::create_directories(base);
  auto root=fs::canonical(base), dest=root;
  for (const auto &part : fs::path(rel)/version) {
    dest/=part;
    check(!fs::is_symlink(dest),"destination contains symlink");
    fs::create_directory(dest);
  }
  return dest;
}
void sync_path(const fs::path &p) {
  int fd=::open(p.c_str(),O_RDONLY|O_CLOEXEC|O_NOFOLLOW);
  check(fd>=0,"cannot open staged file for sync");
  int status=fsync(fd); close(fd);
  check(status==0,"map sync failed");
}
}
Json manifest(const Files &f,const std::atomic_bool &run) {
  Json files=Json::array();
  for (const auto &k:kinds) {
    auto it=f.sources.find(k);
    if (k=="projector" && (it==f.sources.end() || it->second.empty())) continue;
    check(it!=f.sources.end(),"missing source path");
    auto size=fs::file_size(it->second);
    check(size && size<=limits.at(k),"invalid source file size");
    Digest digest;
    read_file(it->second,run,[&](const char *p,size_t n){digest.add(p,n);});
    files.push_back({{"kind",k},{"size",size},{"sha256",digest.finish()}});
  }
  return files;
}
std::string fingerprint(const Json &files) {
  Digest digest;
  for (size_t i=0;i<files.size();++i) {
    if (i) digest.add(":",1);
    auto s=files.at(i).at("sha256").get<std::string>(); digest.add(s.data(),s.size());
  }
  return digest.finish();
}
void map_job(Tls &tls,const Files &cfg,const Json &cmd,const std::atomic_bool &run) {
  const auto action=cmd.at("op").get<std::string>();
  if (action=="idle") return;
  if (action=="collect") {
    auto list=manifest(cfg,run);
    send(tls,{{"op","manifest"},{"files",list},{"reference",cfg.reference}});
    check(recv(tls).at("op")=="ready","server not ready");
    for (const auto &f:list) {
      auto path=cfg.sources.at(f.at("kind").get<std::string>());
      uint64_t left=f.at("size");
      read_file(path,run,[&](const char *p,size_t n){check(n<=left,"source map changed"); tls.write(p,n); left-=n;});
      check(left==0,"source map changed");
    }
    check(recv(tls,std::chrono::seconds(600)).at("op")=="done","map not committed by server");
    return;
  }
  check(action=="deploy","unknown map operation");
  auto list=cmd.at("files");
  check(list.is_array() && (list.size()==2 || list.size()==3),"invalid map bundle");
  auto key=fingerprint(list);
  check(key==cmd.at("key"),"map manifest fingerprint mismatch");
  std::vector<std::pair<fs::path,fs::path>> paths;
  Json result=Json::object();
  try {
    for (size_t i=0;i<list.size();++i) {
      auto k=kinds[i];
      check(list.at(i).at("kind")==k,"unexpected file order");
      auto size=list.at(i).at("size").get<uint64_t>();
      check(size && size<=limits.at(k),"invalid incoming size");
      const auto &root=k=="pcd"?cfg.pcd_root:cfg.osm_root;
      auto dir=directory(root,cmd.at(k=="pcd"?"pcd_dir":"osm_dir"),cmd.at("version"));
      auto dest=dir/names.at(k);
      auto tmp=dir/(names.at(k)+".part");
      check(!fs::is_symlink(dest) && !fs::is_symlink(tmp),"unsafe destination file");
      paths.emplace_back(tmp,dest); result[k]=dest.string();
    }
    send(tls,{{"op","ready"}});
    std::array<char,block> buf;
    for (size_t i=0;i<list.size();++i) {
      Digest digest;
      std::ofstream out(paths[i].first,std::ios::binary|std::ios::trunc);
      out.exceptions(std::ios::failbit|std::ios::badbit);
      uint64_t left=list.at(i).at("size");
      while (left) {
        size_t n=std::min<uint64_t>(left,buf.size());
        tls.read(buf.data(),n); out.write(buf.data(),n); digest.add(buf.data(),n); left-=n;
      }
      out.close(); sync_path(paths[i].first);
      check(digest.finish()==list.at(i).at("sha256"),"download SHA-256 mismatch");
    }
    for (const auto &p:paths) { fs::rename(p.first,p.second); sync_path(p.second.parent_path()); }
    // Consumers select only immutable versions carrying a completion receipt.
    auto dir=paths[1].second.parent_path();
    auto receipt=dir/"fleet-bundle.json", tmp=dir/"fleet-bundle.json.part";
    check(!fs::is_symlink(tmp) && !fs::is_symlink(receipt),"unsafe receipt");
    { std::ofstream out(tmp); out.exceptions(std::ios::failbit|std::ios::badbit);
      out<<Json{{"key",key},{"files",list},{"paths",result}}.dump(2); out.close(); }
    sync_path(tmp); fs::rename(tmp,receipt); sync_path(dir);
    send(tls,{{"op","stored"},{"key",key},{"paths",result}});
  } catch (...) {
    for (const auto &p:paths) { std::error_code ec; fs::remove(p.first,ec); }
    throw;
  }
}
}
