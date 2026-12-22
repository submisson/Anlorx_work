#include "ins/protocol.hpp"
#include "ins/serial_port.hpp"
#include <cstdlib>
#include <iostream>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <chrono>
using namespace ins_protocol;
void require(bool ok,const char *name) { if (!ok) throw std::runtime_error(name); }
void put(std::string &s,std::size_t i,uint32_t value,unsigned n) { for(unsigned j=0;j<n;++j) s[i+j]=static_cast<char>((value>>(8*j))&255); }
void checksum(std::string &s,std::size_t n) { uint8_t x=0; for(std::size_t i=0;i<n-1;++i) x^=u8(s,i); s[n-1]=static_cast<char>(x); }
std::string frame(bool week) {
  std::string s(week?63:58,0); s.replace(0,3,"\xBD\xDB\x0B",3);
  put(s,3,8192,2); put(s,5,static_cast<uint16_t>(-4096),2);
  put(s,9,16384,2); put(s,19,static_cast<uint16_t>(-2731),2);
  put(s,21,310000000,4); put(s,25,1210000000,4); put(s,29,12345,4);
  put(s,33,3277,2); put(s,35,6554,2); s[39]=0x35;
  put(s,46,4,2); put(s,48,19,2); put(s,50,2,2); s[56]=32;
  put(s,52,4000,4); checksum(s,58);
  if(week) {put(s,58,2400,4);checksum(s,63);} return s;
}
int main(){
  const auto a=frame(false), b=frame(true); AsensingFrame f;
  Parser p;
  p.append(std::string("noise\xBD",6)); require(!p.next(f),"noise and split header");
  p.append(b.substr(1,57)); require(!p.next(f),"wait for extension");
  p.append(b.substr(58)); require(p.next(f),"fragmented 63");
  require(std::abs(f.roll_deg-90)<1e-9 && std::abs(f.pitch_deg+45)<1e-9,"angles");
  require(std::abs(f.gyro_x_deg_s-150)<1e-9 && std::abs(f.acc_z_g+1)<0.001,"gyro and acceleration");
  require(std::abs(f.latitude-31)<1e-9 && std::abs(f.longitude-121)<1e-9 && std::abs(f.altitude-12.345)<1e-9,"GPS fields");
  require(p.state.gps_week_number==2400 && p.state.sec_of_week==1 && p.state.position_type==4 && p.state.numsv==19 && f.ins_status==5,"GPS time/status");
  require(!p.next(f),"no extra frame");
  p.append(a+a+b+a); require(p.next(f)&&p.next(f)&&p.next(f),"mixed stream");
  require(!p.next(f) && p.next(f,true),"idle flush last 58");
  require(!p.next(f),"all consumed");
  auto bad=a; bad[10]^=1; p.append(bad+b); require(p.next(f),"recover after bad base"); require(p.checksum_errors>=1,"checksum errors counted");
  Parser fixed58(FrameMode::Base58); fixed58.append(a); require(fixed58.next(f),"58 standalone");
  Parser fixed63(FrameMode::Week63); auto bad63=b; bad63[62]^=1; fixed63.append(bad63+b); require(fixed63.next(f)&&fixed63.checksum_errors==1,"strict extension checksum");
  fixed63.reset(); require(std::isnan(fixed63.state.gps_week_number),"reset state");
  for (std::size_t split=0;split<=b.size();++split) { Parser q(FrameMode::Week63); q.append(b.substr(0,split)); bool early=q.next(f); q.append(b.substr(split)); require((early || q.next(f)) && !q.next(f),"every split point"); }
  // Exercise the actual Linux serial implementation using a pseudo terminal.
  int master=posix_openpt(O_RDWR|O_NOCTTY); require(master>=0,"open PTY");
  require(grantpt(master)==0 && unlockpt(master)==0,"grant PTY");
  const char *slave=ptsname(master); require(slave!=nullptr,"PTY name");
  ins_io::SerialPort serial; serial.open(slave,230400);
  require(::write(master,b.data(),b.size())==static_cast<ssize_t>(b.size()),"PTY write");
  Parser via_serial(FrameMode::Week63); bool got=false;
  for(int i=0;i<100&&!got;++i){via_serial.append(serial.readAvailable());got=via_serial.next(f);if(!got)std::this_thread::sleep_for(std::chrono::milliseconds(1));}
  require(got,"serial PTY receive and parse");
  ::close(master); bool disconnected=false; try{serial.readAvailable();}catch(const std::exception&){disconnected=true;} require(disconnected,"detect PTY disconnect");
  std::cout<<"PASS: field scaling, 58/63, mixed frames, fragmented headers, all split points, XOR recovery, idle flush, reset, serial PTY receive/disconnect\n";
}
