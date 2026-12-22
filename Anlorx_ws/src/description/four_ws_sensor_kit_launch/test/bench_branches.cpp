// Manual 10 s stress test with five synthetic clouds and a 200 ms public writer.
// This measures local processing and queue isolation, without ROS or DDS.
#include <cstdio>
#include "../src/core.hpp"
#include "../src/preview.hpp"
#include "../src/latest.hpp"
#include <chrono>
#include <thread>
#include <string>
#include <stdexcept>
#include <memory>
#include <random>
#include <algorithm>
using namespace mid360;
using C=std::chrono::steady_clock;
struct FieldInfo {
  static constexpr uint8_t UINT8=2,UINT16=4,FLOAT32=7;
  std::string name;
  uint32_t offset;
  uint8_t datatype;
  uint32_t count=1;
};
struct Cloud {uint64_t header=0;
 uint32_t width=0,height=1,row_step=0,point_step=0;
 bool is_bigendian=false,is_dense=true;
 std::vector<FieldInfo> fields;
 std::vector<uint8_t> data;
};
int main(){
 std::array<Cloud,5> inputs;
 std::array<Pose,5> poses;
 std::mt19937 rand(20);
 std::uniform_real_distribution<float> dist(-15,15);
 for(size_t i=0;i<5;i++){
   auto& c=inputs[i];c.width=i==0?120000:20000;c.point_step=i==0?16:26;c.row_step=c.width*c.point_step;c.data.resize(c.row_step);
   if(!i) set_output_layout(c,OutputFormat::XYZIRC);
   else c.fields={{"x",0,7},{"y",4,7},{"z",8,7},{"intensity",12,7},{"tag",16,2},{"line",17,2},{"timestamp",18,8}};
   for(unsigned j=0;j<c.width;++j){
     float p[]={dist(rand),dist(rand),dist(rand)*0.1f,64.0f};
     auto* ptr=c.data.data()+j*c.point_step;
     std::memcpy(ptr,p,16);
     if(i)ptr[17]=j%4;else {ptr[12]=66;ptr[14]=j%32;ptr[15]=0;}
   }
   poses[i].t[0]=0.4*i;poses[i].t[1]=0.2*i;
 }
 std::vector<Box> boxes(2,Box{{-1.358,-.762,-.195},{1.362,.617,1.76}});
 Sync<const Cloud*> sync(2,0,100);
 Latest<std::unique_ptr<Cloud>> pending;
  Latest<std::unique_ptr<Cloud>> slow,preview;
 unsigned slow_count=0,preview_count=0;
 std::thread delayed([&]{
   while(auto out=slow.take()){++slow_count;std::this_thread::sleep_for(std::chrono::milliseconds(200));}
 });
 std::thread display([&]{while(auto out=preview.take()){
   if((*out)->width!=16000)continue;
   ++preview_count;
 }});
 unsigned received=0,gaps=0;
 uint64_t points=0;
 std::thread consumer([&]{
   while(auto out=pending.take()){if((*out)->header!=received)++gaps; ++received; points+=(*out)->width;}
 });
 std::vector<double> work;
 auto start=C::now();
 int missed=0;
 for(int n=0;n<100;++n){
   auto target=start+std::chrono::milliseconds(n*100);
   std::this_thread::sleep_until(target);
   auto t=C::now();
   for(int i=0;i<5;++i) if(!sync.push(i,n*100,n*100+101,&inputs[i])) throw std::runtime_error("push");
   auto g=sync.take_latest(n*100+102);
   if(!g)throw std::runtime_error("match");
   auto out=std::make_unique<Cloud>();
   out->data.reserve(200000*16);
   for(unsigned i=0;i<5;++i)append(*g->messages[i],poses[i],boxes,out->data,OutputFormat::XYZIRC);
   set_output_layout(*out,OutputFormat::XYZIRC);
   out->header=n;
   pending.put(std::make_unique<Cloud>(*out));
   auto small=std::make_unique<Cloud>();make_preview(*out,*small,16000);
   preview.put(std::move(small));
   slow.put(std::move(out));
   auto end=C::now();
   if(end>=target+std::chrono::milliseconds(100))++missed;
   work.push_back(std::chrono::duration<double,std::milli>(end-t).count());
 }
 std::this_thread::sleep_until(start+std::chrono::seconds(10));
  pending.close();consumer.join();
 slow.close();preview.close();display.join();delayed.join();
 std::printf("public_200ms=%u public_replaced=%llu preview=%u feed_",slow_count,(unsigned long long)slow.take_replaced(),preview_count);
 std::sort(work.begin(),work.end());
 std::printf("groups=%u points=%llu missed=%d replaced=%llu p50_us=%d p95_us=%d max_us=%d duration_ms=%lld\n",received,(unsigned long long)points,missed,(unsigned long long)pending.take_replaced(),int(work[49]*1000),int(work[94]*1000),int(work.back()*1000),(long long)std::chrono::duration_cast<std::chrono::milliseconds>(C::now()-start).count());
 return (received==100 && gaps==0 && preview_count==100 && slow_count<60 && !missed && points>0)?0:1;
}

