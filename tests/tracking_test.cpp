#include "../src/washer_recognition.h"
#include <cassert>
#include <iostream>
using namespace registration;
int main() {
  std::vector<uint8_t> pixels(400*240,20);
  Frame frame{pixels.data(),400,240};
  std::vector<Digit> digits(4);
  for(int k=0;k<4;++k) {
    auto &d=digits[k];const int x=150+15*k+(k>=2 ? 4 : 0),y=100;
    d.bounds={x,y,13,20};d.allow_blank=k<2;d.italic=k>=2;
    d.samples[0]={x+3,y+1,7,2};d.samples[1]={x+10,y+3,2,6};
    d.samples[2]={x+10,y+11,2,6};d.samples[3]={x+3,y+17,7,2};
    d.samples[4]={x+1,y+11,2,6};d.samples[5]={x+1,y+3,2,6};d.samples[6]={x+3,y+9,7,2};
  }
  auto paint=[&](const std::vector<int>&bits,int dx,int dy) {
    std::fill(pixels.begin(),pixels.end(),20);
    for(size_t k=0;k<4;++k)for(int s=0;s<7;++s)if(bits[k]&(1<<s)) {
      Box b=shifted(digits[k].samples[s],dx,dy);
      for(int y=b.y;y<b.y+b.h;++y)for(int x=b.x;x<b.x+b.w;++x)pixels[y*400+x]=230;
    }
  };
  int checks=0;
  for(int dx:{-80,-40,40,80})for(int dy:{-35,0,35}) {
    Tracker tracker;washer::Reader reader;
    paint({0,6,63,6},dx,dy);
    assert(!search(frame,digits,24,12).found);
    auto r=tracker.read(frame,digits,24,12);
    assert(r.found && (r.values==std::vector<int>{-2,1,0,1}));++checks;
    reader.read(frame,digits,r,100,24,12);
    paint({0,0x79,0x54,0x5e},dx,dy);
    auto end=reader.read(frame,digits,tracker.read(frame,digits,24,12),200,24,12);
    assert(end.kind==washer::Kind::End);++checks;
    washer::Reader cold;
    assert(cold.read(frame,digits,{},0,24,12).kind==washer::Kind::End);++checks;
    paint({0,0,0,0},dx,dy);
    assert(!tracker.read(frame,digits,24,12).found);++checks;
    // Recovery must work after an abrupt move, without retaining the old centre.
    paint({0,6,63,6},-dx,-dy);
    r=tracker.read(frame,digits,24,12);
    assert(r.found && (r.values==std::vector<int>{-2,1,0,1}));++checks;
  }
  std::cout<<checks<<" acquisition, tracking, abrupt-movement, End and blank checks passed\n";
}
