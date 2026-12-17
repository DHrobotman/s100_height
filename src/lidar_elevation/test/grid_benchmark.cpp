#include "lidar_elevation/grid.hpp"
#include <random>
#include <cstdio>
#include <ctime>
using namespace lidar_elevation;
int main(int argc,char** argv) {
 Config c;c.length=11;c.resolution=.05;c.window=.5;
 for(double speed:{0.,.43,1.2}){
 Grid g(c); std::mt19937 rng(5);std::uniform_real_distribution<float> u(-1,1);
 double total=0; unsigned long long hash=3;
 for(int k=0;k<50;k++){
 double x=speed*k*.05,y=.02*sin(k*.1),t=k*.05;
 std::vector<Point> pts;
 int n=k%2?45000:30000;
 for(int j=0;j<n;j++){
 float a=u(rng)*3.14f,r=std::abs(u(rng))*5.2f;
 pts.push_back({float(x)+r*std::cos(a),float(y)+r*std::sin(a),u(rng)*.15f});
 }
 DiskWindow disk{x,y,std::hypot(4.05,3.)};
 auto start=clock();
 g.add(t,{float(x),float(y),.4f},std::move(pts),1,k*50000000LL);
 auto s=g.snapshot(t,x,y,k*50000000LL,&disk);
 if(k>=10)total+=double(clock()-start)/CLOCKS_PER_SEC;
 for(auto& v:s.cells){
 auto mix=[&](const auto& a){auto p=reinterpret_cast<const unsigned char*>(&a);for(unsigned j=0;j<sizeof(a);j++)hash=hash*31+p[j];};
 mix(v.height);mix(v.variance);mix(v.maximum);mix(v.scans);mix(v.valid);mix(v.observed_at);mix(v.initial_ground);
 }
 }
 printf("%.2f %.3f ms %llx\n",speed,total*25,hash);
 }
}
