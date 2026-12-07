#include "fleet_bridge/tls.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <openssl/err.h>
#include <openssl/x509v3.h>

namespace fleet {
using namespace std::chrono_literals;
static void require(bool ok, const char *msg) {
  if (!ok) throw std::runtime_error(msg);
}
Tls::Tls(const Network &net, const std::atomic_bool &running) : running_(running) {
  try {
    ctx_ = SSL_CTX_new(TLS_client_method());
    require(ctx_, "TLS context");
    require(SSL_CTX_set_min_proto_version(ctx_, TLS1_2_VERSION)==1, "TLS version");
    SSL_CTX_set_verify(ctx_, SSL_VERIFY_PEER, nullptr);
    require(SSL_CTX_load_verify_locations(ctx_,net.ca.c_str(),nullptr)==1, "CA file");
    require(SSL_CTX_use_certificate_chain_file(ctx_,net.certificate.c_str())==1, "client certificate");
    require(SSL_CTX_use_PrivateKey_file(ctx_,net.key.c_str(),SSL_FILETYPE_PEM)==1 &&
            SSL_CTX_check_private_key(ctx_)==1, "client private key");
    addrinfo hints{}, *raw = nullptr;
    hints.ai_socktype = SOCK_STREAM;
    require(getaddrinfo(net.host.c_str(),net.port.c_str(),&hints,&raw)==0, "server DNS");
    std::unique_ptr<addrinfo,decltype(&freeaddrinfo)> addresses(raw,&freeaddrinfo);
    for (auto a=raw; a; a=a->ai_next) {
      fd_=socket(a->ai_family, SOCK_STREAM|SOCK_NONBLOCK|SOCK_CLOEXEC, a->ai_protocol);
      if (fd_<0) continue;
      if (::connect(fd_,a->ai_addr,a->ai_addrlen)==0) break;
      if (errno==EINPROGRESS) {
        try {
          wait(POLLOUT,Clock::now()+4s);
          int error=0; socklen_t len=sizeof(error);
          if (getsockopt(fd_,SOL_SOCKET,SO_ERROR,&error,&len)==0 && error==0) break;
        } catch (const std::runtime_error &) {}
      }
      ::close(fd_); fd_=-1;
    }
    require(fd_>=0, "TCP connect");
    int yes=1;
    setsockopt(fd_,IPPROTO_TCP,TCP_NODELAY,&yes,sizeof(yes));
    ssl_=SSL_new(ctx_);
    require(ssl_ && SSL_set_fd(ssl_,fd_)==1,"TLS socket");
    std::array<unsigned char,16> ip{};
    if (inet_pton(AF_INET,net.host.c_str(),ip.data())==1 || inet_pton(AF_INET6,net.host.c_str(),ip.data())==1) {
      require(X509_VERIFY_PARAM_set1_ip_asc(SSL_get0_param(ssl_),net.host.c_str())==1,"TLS IP");
    } else {
      require(SSL_set1_host(ssl_,net.host.c_str())==1 && SSL_set_tlsext_host_name(ssl_,net.host.c_str())==1,"TLS hostname");
    }
    auto deadline=Clock::now()+6s;
    for (;;) {
      int result=SSL_connect(ssl_);
      if (result==1) break;
      int e=SSL_get_error(ssl_,result);
      require(e==SSL_ERROR_WANT_READ || e==SSL_ERROR_WANT_WRITE,"TLS handshake / certificate");
      wait(e==SSL_ERROR_WANT_READ ? POLLIN : POLLOUT,deadline);
    }
  } catch (...) { reset(); throw; }
}
void Tls::reset() noexcept {
  if (ssl_) SSL_free(ssl_);
  if (ctx_) SSL_CTX_free(ctx_);
  if (fd_>=0) ::close(fd_);
  ssl_=nullptr; ctx_=nullptr; fd_=-1;
}
Tls::~Tls() { reset(); }
void Tls::wait(short events,Clock::time_point deadline) {
  pollfd p{fd_,events,0};
  while (running_ && Clock::now()<deadline) {
    int n=poll(&p,1,100);
    if (n>0) {
      if (p.revents & events) return;
      throw std::runtime_error("TCP closed");
    }
    if (n<0 && errno!=EINTR) throw std::runtime_error("TCP poll");
  }
  throw std::runtime_error("TCP timeout / shutdown");
}
void Tls::transfer(void *data,size_t len,bool writing,std::chrono::seconds timeout) {
  auto p=static_cast<unsigned char *>(data);
  auto deadline=Clock::now()+timeout;
  while (len && running_) {
    size_t n=0;
    ERR_clear_error();
    int ok=writing ? SSL_write_ex(ssl_,p,len,&n) : SSL_read_ex(ssl_,p,len,&n);
    if (ok==1 && n>0) { p+=n; len-=n; deadline=Clock::now()+timeout; continue; }
    int e=SSL_get_error(ssl_,ok);
    require(e==SSL_ERROR_WANT_READ || e==SSL_ERROR_WANT_WRITE,"TLS peer closed");
    wait(e==SSL_ERROR_WANT_READ ? POLLIN : POLLOUT,deadline);
  }
  require(!len,"shutdown");
}
void Tls::read(void *p,size_t len,std::chrono::seconds timeout) { transfer(p,len,false,timeout); }
void Tls::write(const void *p,size_t len) { transfer(const_cast<void *>(p),len,true,30s); }
void Tls::send_frame(const std::string &s) {
  require(!s.empty() && s.size()<=(4u<<20),"frame size");
  uint32_t n=htonl(static_cast<uint32_t>(s.size()));
  write(&n,sizeof(n)); write(s.data(),s.size());
}
std::string Tls::read_frame(std::chrono::seconds timeout) {
  uint32_t n;
  read(&n,sizeof(n),timeout); n=ntohl(n);
  require(n && n<=(4u<<20),"frame size");
  std::string s(n,'\0'); read(s.data(),n,timeout); return s;
}
Digest::Digest() : ctx_(EVP_MD_CTX_new()) {
  if (!ctx_ || EVP_DigestInit_ex(ctx_,EVP_sha256(),nullptr)!=1) {
    EVP_MD_CTX_free(ctx_); throw std::runtime_error("SHA-256 init");
  }
}
Digest::~Digest() { EVP_MD_CTX_free(ctx_); }
void Digest::add(const void *p,size_t n) { require(EVP_DigestUpdate(ctx_,p,n)==1,"SHA-256 update"); }
std::string Digest::finish() {
  unsigned char bytes[EVP_MAX_MD_SIZE]; unsigned int n=0;
  require(EVP_DigestFinal_ex(ctx_,bytes,&n)==1,"SHA-256 finish");
  std::ostringstream out; out<<std::hex<<std::setfill('0');
  for (unsigned i=0;i<n;++i) out<<std::setw(2)<<int(bytes[i]);
  return out.str();
}
std::string base64(const unsigned char *p,size_t n) {
  std::string out(4*((n+2)/3)+1,'\0');
  int count=EVP_EncodeBlock(reinterpret_cast<unsigned char *>(out.data()),p,static_cast<int>(n));
  out.resize(count); return out;
}
int64_t wall_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}
}
