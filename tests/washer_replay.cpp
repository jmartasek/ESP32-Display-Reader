#include "../src/washer_recognition.h"
#include <fstream>
#include <iostream>
int main(int argc,char **argv) {
 if(argc!=3)return 2;
 std::ifstream spec(argv[1]);int n;spec>>n;
 std::vector<registration::Digit> digits(n);
 for(auto &d:digits) {spec>>d.bounds.x>>d.bounds.y>>d.bounds.w>>d.bounds.h>>d.italic>>d.allow_blank;for(auto&s:d.samples)spec>>s.x>>s.y>>s.w>>s.h;}
 washer::Reader reader;
 registration::Tracker tracker;
 for(int index=0;index<2;++index) {
  std::string magic;int w,h,max;std::cin>>magic>>w>>h>>max;std::cin.get();if(!spec||magic!="P5")return 2;
  std::vector<uint8_t> pixels(w*h);std::cin.read(reinterpret_cast<char*>(pixels.data()),pixels.size());
  registration::Frame f{pixels.data(),w,h};auto normal=tracker.read(f,digits,24,12);
  auto r=reader.read(f,digits,normal,index*1000,24,12);
  if(index==1)std::cout<<"{\"kind\":"<<int(r.kind)<<",\"minutes\":"<<r.minutes<<",\"normal\":"<<normal.found<<",\"normal_minutes\":"<<(normal.found ? normal.values[2]*10+normal.values[3] : -1)<<",\"score\":"<<r.alignment.score<<"}\n";
 }
}
