#include <rs_driver/driver/decoder/decoder_RSHELIOS.hpp>
#include <rs_driver/msg/point_cloud_msg.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace robosense::lidar;

static void check(bool condition) {
  if (!condition) throw std::runtime_error("RSHELIOS host frame test failed");
}

int main() {
  RSDecoderParam config;
  config.host_frame_period_ms=100;
  DecoderRSHELIOS<PointCloudT<PointXYZIRT>> decoder(config);
  decoder.point_cloud_=std::make_shared<PointCloudT<PointXYZIRT>>();
  std::vector<int64_t> stamps;
  decoder.regCallback([](const Error&) {throw std::runtime_error("Unexpected packet error");},
    [&](uint16_t,double stamp) {
      check(!decoder.point_cloud_->points.empty());
      stamps.push_back(std::llround(stamp*1000.0));
      decoder.point_cloud_->points.clear();
    });
  RSHELIOSDifopPkt difop{};
  const uint8_t did[]={0xa5,0xff,0,0x5a,0x11,0x11,0x55,0x55};
  std::memcpy(difop.id,did,sizeof(did));
  difop.rpm=htons(600);
  decoder.processDifopPkt(reinterpret_cast<uint8_t*>(&difop),sizeof(difop));
  RSHELIOSMsopPkt msop{};
  const uint8_t mid[]={0x55,0xaa,5,0x5a};
  std::memcpy(msop.header.id,mid,sizeof(mid));
  for(auto &block:msop.blocks) {
    block.id[0]=0xff; block.id[1]=0xee;
    block.channels[0]={htons(800),7};
  }
  constexpr uint64_t epoch=1797904324000000ULL;
  auto send=[&](uint64_t elapsed_us) {
    decoder.setHostReceiveTime(epoch+elapsed_us);
    decoder.processMsopPkt(reinterpret_cast<uint8_t*>(&msop),sizeof(msop));
  };
  // Every consecutive 100 ms bucket emits once even without an azimuth crossing.
  for (uint64_t i=0;i<=100;++i) {
    send(i*100000+2100);
    send(i*100000+95400);
  }
  check(stamps.size()==100);
  for (size_t i=0;i<stamps.size();++i)
    check(stamps[i]==static_cast<int64_t>(epoch/1000+i*100));
  send(103*100000+700);  // Missing windows do not replay the queued old scan.
  check(stamps.size()==100);
  send(104*100000+900);
  check(stamps.size()==101 && stamps.back()==static_cast<int64_t>(epoch/1000+10300));
  std::cout<<"RSHELIOS 100 ms host windows passed\n";
}
