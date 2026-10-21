#include "../src/washer_recognition.h"
#include "../src/washer_cycle.h"
#include <cassert>
#include <iostream>
using namespace registration;
int main() {
  std::vector<uint8_t> pixels(140*80,20);
  std::vector<Digit> digits(4);
  for(int k=0;k<4;++k) {
    auto &d=digits[k];int x=25+18*k,y=30;
    d.bounds={x,y,13,20};d.allow_blank=k<2;d.italic=k>=2;
    d.samples[0]={x+3,y+1,7,2};d.samples[1]={x+10,y+3,2,6};
    d.samples[2]={x+10,y+11,2,6};d.samples[3]={x+3,y+17,7,2};
    d.samples[4]={x+1,y+11,2,6};d.samples[5]={x+1,y+3,2,6};d.samples[6]={x+3,y+9,7,2};
  }
  Frame frame{pixels.data(),140,80};
  auto paint=[&](const std::vector<int>&bits,int bg,int fg,int dx=0,int dy=0){
    std::fill(pixels.begin(),pixels.end(),bg);
    for(size_t k=0;k<4;++k)for(int s=0;s<7;++s)if(bits[k]&(1<<s)) {
      Box b=shifted(digits[k].samples[s],dx,dy);
      for(int y=b.y;y<b.y+b.h;++y)for(int x=b.x;x<b.x+b.w;++x)pixels[y*140+x]=fg;
    }
  };
  auto normal=[&](){return search(frame,digits,12,8);};
  const int patterns[]={63,6,91,79,102,109,125,7,127,111};
  int count=0;
  for(int bg:{5,25,80})for(int fg:{180,230,255})for(int dx:{-8,0,8}) {
    washer::Reader reader;
    paint({0,0,6,63},bg,fg,dx,3);auto seed=normal();assert(seed.found);
    reader.read(frame,digits,seed,100,12,8);
    for(int v=0;v<10;++v) {
      paint({0,0,0,patterns[v]},bg,fg,dx,3);
      auto r=reader.read(frame,digits,normal(),200,12,8);
      assert(r.kind==washer::Kind::Countdown && r.minutes==v);++count;
    }
    paint({0,0x79,0x54,0x5e},bg,fg,dx,3);
    auto end=reader.read(frame,digits,normal(),300,12,8);
    assert(end.kind==washer::Kind::End);++count;
    washer::Reader cold;
    assert(cold.read(frame,digits,normal(),0,12,8).kind==washer::Kind::End);
    paint({0,0,0,0},bg,fg);
    assert(reader.read(frame,digits,normal(),400,12,8).kind==washer::Kind::None);
  }
  washer::Reader reader;
  paint({0,0,6,63},20,230);reader.read(frame,digits,normal(),100,12,8);
  paint({0,0,6,0},20,230);
  assert(reader.read(frame,digits,normal(),200,12,8).kind==washer::Kind::None);
  paint({0,0,0,111},20,230);
  assert(reader.read(frame,digits,normal(),31UL*60*1000,12,8).kind==washer::Kind::None);
  assert(washer::Reader().read(frame,digits,normal(),0,12,8).kind==washer::Kind::None);
  for(int k=1;k<4;++k)for(int bit=0;bit<7;++bit) {
    std::vector<int> bits={0,0x79,0x54,0x5e};bits[k]^=1<<bit;paint(bits,20,230);
    assert(washer::Reader().read(frame,digits,normal(),0,12,8).kind!=washer::Kind::End);++count;
  }
  washer::Cycle cycle;
  assert(!cycle.finished());assert(cycle.update(true,false,0));assert(cycle.finished());
  assert(!cycle.update(false,false,0));assert(cycle.finished());
  assert(!cycle.update(false,true,0));assert(cycle.finished());
  assert(cycle.update(false,true,40));assert(!cycle.finished());
  washer::Cycle restored(true);assert(restored.finished());
  assert(vote3(1,1,-1)==1 && vote3(1,-1,-1)==-1);
  std::cout<<count<<" synthetic dark/bright/sparse/End cases, negative shapes, expiry and persistent-cycle semantics passed\n";
}
