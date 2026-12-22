#include "../src/core.hpp"
#include "../src/latest.hpp"
#include "../src/preview.hpp"
#include "../src/perception_audit.hpp"
#include "../src/window_audit.hpp"
#include <future>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace mid360;

void check(bool ok) {
  if (!ok) throw std::runtime_error("Latest output test failed");
}

int main() {
  uint8_t le[]={0,1,0,0,2,0,0,0,4,3,2,1};
  uint8_t be[]={0,0,0,0,0,0,0,2,1,2,3,4};
  check(header_stamp(le,sizeof(le))==2000000000LL+0x01020304);
  check(header_stamp(le,sizeof(le))==header_stamp(be,sizeof(be)));
  check(!header_stamp(le,11) && !header_stamp(nullptr,12));
  be[8]=255;
  le[1]=2;
  check(!header_stamp(be,12) && !header_stamp(le,12));
  PerceptionStats exact,timed;
  const int64_t p=PerceptionStats::period, stop=601*p;
  for (int64_t t=p;t<stop;t+=p) {
    exact.observe(t,t+p,t+p,p,stop,true);
    timed.observe(t+123,t+456,t+456,p,stop,false);
  }
  check(exact.passed(600,true) && timed.passed(600,false) && !exact.passed(601,true));
  exact.observe(p,p+p,p+p,p,stop,true);
  exact.observe(p+1,p+p,p+p,p,stop,true);
  check(!exact.passed(600,true) && exact.duplicates==1 && exact.invalid==1);
  PerceptionStats delayed;
  delayed.observe(p,3*p,3*p,p,stop,true);
  delayed.observe(3*p,5*p,5*p,p,stop,true);
  check(!delayed.passed(2,true) && delayed.max_gap==2*p && delayed.late==2);
  struct TestCloud {
    uint32_t header=0, height=1, width=0, point_step=2, row_step=0;
    std::vector<uint8_t> fields, data;
    bool is_bigendian=false, is_dense=true;
  };
  TestCloud full, small;
  full.header=84;
  full.fields={1,2};
  full.width=6;
  full.row_step=12;
  full.data={0,1,2,3,4,5,6,7,8,9,10,11};
  make_preview(full,small,3);
  check(small.width==3 && small.row_step==6 && small.header==full.header &&
        small.fields==full.fields && small.data==std::vector<uint8_t>({0,1,4,5,8,9}));
  make_preview(full,small,16);
  check(small.width==6 && small.data==full.data);
  full.row_step=11;
  try { make_preview(full,small,2); return 1; } catch(const std::invalid_argument &) {}
  Latest<int> feed,preview;
  Latest<std::unique_ptr<int>> pending;
  Sync<int> sync(2, 0, 100);
  auto produce = [&](int n) {
    const int stamp = n*100;
    for (int i=0; i<5; ++i) check(sync.push(i,stamp,stamp+100+i,n));
    auto group=sync.take_latest(stamp+105);
    check(group && group->oldest_stamp == stamp);
    pending.put(std::make_unique<int>(group->messages[0]));
  };
  for (int i=0; i<1000; ++i) {
    produce(i);
    auto frame=pending.take();
    check(frame && **frame==i);
  }
  check(pending.take_replaced()==0);
  std::promise<void> blocked,resume;
  auto reader=std::async(std::launch::async,[&] {
    auto first=pending.take();
    blocked.set_value();
    resume.get_future().wait();
    auto next=pending.take();
    return first && **first==1000 && next && **next==1003;
  });
  produce(1000);
  blocked.get_future().wait();
  for (int i=1001; i<=1003; ++i) {
    produce(i);
    feed.put(i);
    preview.put(i);
    check(feed.take().value()==i);
  }
  check(feed.take_replaced()==0 && preview.take_replaced()==2 && preview.take().value()==1003);
  feed.close();
  preview.close();
  resume.set_value();
  check(reader.get() && pending.take_replaced()==2);
  produce(1004);
  check(**pending.take()==1004);
  auto waiting=std::async(std::launch::async,[&] {return !pending.take();});
  pending.close();
  check(waiting.get());
  pending.put(std::make_unique<int>(1005));
  check(!pending.take());
  const int64_t start=1797906858000000000LL;
  WindowAudit good(start,600);
  for(int i=0;i<600;++i) {
    const auto t=start+i*WindowAudit::period;
    for(unsigned j=0;j<6;++j) good.observe(j,t,t+110000000,t+110000000,false);
  }
  check(good.passed() && good.complete()==600 && good.stats(5).max_gap==100000000);
  good.observe(5,start,start+110000000,start+110000000,false);
  check(!good.passed() && good.stats(5).duplicates==1);
  WindowAudit bad(start,1);
  for(unsigned j=0;j<5;++j) bad.observe(j,start,start+110000000,0,false);
  bad.observe(5,start+1,start+100000000,0,false);
  check(!bad.passed() && bad.complete()==0 && bad.stats(5).off_grid==1);
  bad.observe(5,start,start+200000000,0,true);
  check(!bad.passed() && bad.stats(5).late==1 && bad.stats(5).empty==1);
  std::cout<<"Passed 1000 consecutive 100 ms windows, blocked sender and recovery\n";
}
