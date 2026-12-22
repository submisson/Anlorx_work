#include "../src/core.hpp"
#include <random>
#include <string>
#include <iostream>
using namespace mid360;
struct FieldInfo {
  static constexpr uint8_t UINT8=2, UINT16=4, FLOAT32=7;
  std::string name;
  uint32_t offset;
  uint8_t datatype;
  uint32_t count=1;
};
struct Cloud {
  uint32_t width=1,height=2,row_step=8,point_step=5;
  bool is_bigendian=true,is_dense=false;
  std::vector<FieldInfo> fields={{"z",0,1},{"x",1,3},{"y",4,2}};
  std::vector<uint8_t> data={255,1,2,0,4,0,0,0,1,0,2,0,3};
};
void check(bool ok) {if(!ok) throw std::runtime_error("Test failed");}

void test_output_formats() {
  // The two real drivers have the same stride but different bytes at offsets 16 and 17.
  Cloud roof;
  roof.height=1;
  roof.row_step=roof.point_step=26;
  roof.is_bigendian=big_host();
  roof.fields={{"x",0,7},{"y",4,7},{"z",8,7},{"intensity",12,7},{"ring",16,4},{"timestamp",18,8}};
  roof.data.resize(26);
  const float xyzi[]={1.25F,-2.5F,3.0F,42.75F};
  const uint16_t ring=0x0123;
  std::memcpy(roof.data.data(),xyzi,16);
  std::memcpy(roof.data.data()+16,&ring,2);
  Cloud side=roof;
  side.fields[4]={"tag",16,2};
  side.fields.push_back({"line",17,2});
  side.data[16]=0x30;
  side.data[17]=5;
  Cloud out;
  out.data.clear();
  const auto format=OutputFormat::XYZIRC;
  append(roof,Pose{},{},out.data,format);
  for(float intensity:{300.0F,-1.0F,std::numeric_limits<float>::quiet_NaN(),100.0F}) {
    std::memcpy(side.data.data()+12,&intensity,4);
    append(side,Pose{},{},out.data,format);
  }
  set_output_layout(out,format);
  check(out.width==5 && out.height==1 && out.point_step==16 && out.row_step==80);
  check(!out.is_bigendian && out.is_dense && out.data.size()==80);
  const std::vector<FieldInfo> expected={
    {"x",0,7},{"y",4,7},{"z",8,7},{"intensity",12,2},{"return_type",13,2},{"channel",14,4}};
  check(out.fields.size()==expected.size());
  for(size_t i=0;i<expected.size();++i) {
    const auto &f=out.fields[i];
    check(f.name==expected[i].name && f.offset==expected[i].offset &&
          f.datatype==expected[i].datatype && f.count==1);
  }
  const uint8_t intensities[]={43,255,0,0,100};
  for(size_t i=0;i<5;++i) {
    auto p=out.data.data()+16*i;
    for(int j=0;j<3;++j) check(read<float>(p+4*j,big_host())==xyzi[j]);
    check(p[12]==intensities[i] && p[13]==0);
    check(read<uint16_t>(p+14,big_host())==(i==0 ? ring : 5));
  }
  // A native XYZIRC input retains its return type and channel.
  out.data[13]=2;
  std::vector<uint8_t> copy;
  append(out,Pose{},{},copy,format);
  check(copy==out.data);

  out.data.clear();
  append(roof,Pose{},{},out.data,OutputFormat::XYZI);
  set_output_layout(out,OutputFormat::XYZI);
  check(out.fields.size()==4 && out.fields[3].datatype==7 && out.width==1);
  check(read<float>(out.data.data()+12,big_host())==xyzi[3]);
}

void test_sync() {
  Sync<int> sync(3,75,250);  // Times are in simulated milliseconds.
  for(int t:{0,100,200}) {
    for(size_t i=0;i<5;++i) check(sync.push(i,t,t,t));
  }
  // The worker was busy during three arrivals. It selects the newest group
  // and leaves no complete historical groups to publish in a burst.
  auto group=sync.take_latest(200);
  check(group && group->messages==std::array<int,5>{200,200,200,200,200});
  check(!sync.take_latest(200));
  check(sync.take_drops().superseded==10);

  // A fast stream is already one frame ahead. Keep it for the next group.
  check(sync.push(0,300,300,300));
  check(sync.push(0,400,400,400));
  check(!sync.push(0,400,400,999));
  check(!sync.push(0,350,401,999));
  for(size_t i=1;i<5;++i) check(sync.push(i,310+i,401,310+static_cast<int>(i)));
  group=sync.take_latest(401);
  check(group && group->messages[0]==300 && group->oldest_rx==300 &&
        group->oldest_stamp==300 && group->newest_index==4);
  for(size_t i=1;i<5;++i) check(sync.push(i,405,410,405));
  group=sync.take_latest(410);
  check(group && group->messages[0]==400 && !sync.take_latest(410));

  // One stopped stream cannot supply a stale frame when the others resume.
  check(sync.push(0,500,500,500));
  for(size_t i=1;i<5;++i) check(sync.push(i,510,751,510));
  check(!sync.take_latest(751));
  check(sync.push(0,520,752,520));
  check(sync.take_latest(752).has_value());

  // An isolated old message leaves the other streams' queued input alone.
  for(size_t i=1;i<5;++i) check(sync.push(i,620,800,620));
  check(!sync.push(0,100,800,100));
  check(sync.push(0,620,801,620));
  check(sync.take_latest(801).has_value());

  // All streams can restart at an earlier stamp after an idle interval.
  for(size_t i=0;i<5;++i) check(sync.push(i,100,1100,100));
  check(sync.take_latest(1100).has_value());

  Sync<int> bounded(2,10,1000);
  for(int t:{100,200,300}) check(bounded.push(0,t,t,t));
  for(size_t i=1;i<5;++i) check(bounded.push(i,100,300,100));
  check(!bounded.take_latest(300));
  for(size_t i=1;i<5;++i) check(bounded.push(i,290,400,290));
  group=bounded.take_latest(400);
  check(group && group->messages[0]==300);  // Inclusive tolerance.
  check(bounded.take_drops().overflow==1);
}

void test_latest_against_exhaustive_search() {
  std::mt19937 gen(17);
  for(int n=0;n<500;++n) {
    Sync<int> sync(3,30,500);
    std::array<std::array<int,3>,5> stamps{};
    for(size_t i=0;i<stamps.size();++i) {
      int t=static_cast<int>(gen()%200);
      for(auto &s:stamps[i]) {
        t+=1+static_cast<int>(gen()%50);
        s=t;
        check(sync.push(i,s,0,s));
      }
    }
    std::optional<std::array<int,5>> expected;
    for(int k=0;k<243;++k) {
      int index=k;
      std::array<int,5> candidate{};
      for(size_t i=0;i<candidate.size();++i) {
        candidate[i]=stamps[i][index%3];
        index/=3;
      }
      const auto [lo,hi]=std::minmax_element(candidate.begin(),candidate.end());
      if(*hi-*lo<=30 && (!expected || candidate>*expected)) expected=candidate;
    }
    const auto result=sync.take_latest(0);
    check(result.has_value()==expected.has_value());
    if(result) check(result->messages==*expected);
  }
}

void test_shared_100ms_windows() {
  Sync<int> sync(3,1,200);  // Milliseconds. Sensor callbacks need not arrive together.
  unsigned output=0;
  for(int n=1;n<=1000;++n) {
    const int stamp=n*100;
    const size_t last=n%5;
    for(size_t j=0;j<5;++j) {
      const auto i=(last+j+1)%5;
      if(n==444 && i==3) continue;
      check(sync.push(i,stamp+(i==0 ? 1 : 0),stamp+100+static_cast<int>(j*6),n));
      const auto g=sync.take_latest(stamp+100+static_cast<int>(j*6));
      if(j<4 || n==444) check(!g);
      else {
        check(g && g->messages==std::array<int,5>{n,n,n,n,n});
        ++output;
      }
    }
  }
  check(output==999);  // Only the missing window is lost. The next window recovers.
}

int main() {
  test_output_formats();
  test_sync();
  test_latest_against_exhaustive_search();
  test_shared_100ms_windows();
  Cloud c;
  std::vector<uint8_t> bytes;
  append(c,Pose{},{},bytes,OutputFormat::XYZIRC);
  check(bytes.size()==32);
  auto value=[&](int i){return read<float>(bytes.data()+4*i,big_host());};
  check(value(0)==258&&value(1)==4&&value(2)==-1&&value(3)==0&&value(4)==2);
  struct TF {struct {double x,y,z,w;} rotation; struct {double x,y,z;} translation;};
  Pose pose(TF{{0,0,2,0},{1,0,0}});
  bytes.clear();
  append(c,pose,{Box{{-1,-3,1},{0,0,2}}},bytes,OutputFormat::XYZIRC);
  check(bytes.size()==16&&value(0)==-257&&value(1)==-4);
  c.data.pop_back();
  bool failed=false;
  try {append(c,pose,{},bytes,OutputFormat::XYZIRC);} catch(const std::runtime_error &) {failed=true;}
  check(failed);
  std::cout<<"Passed core tests\n";
}
