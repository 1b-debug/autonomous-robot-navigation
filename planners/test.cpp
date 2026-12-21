#include "search.hpp"
#include <chrono>
#include <iostream>
using namespace indoor_planners;
void check(bool ok) { if (!ok) throw std::logic_error("检查失败"); }
int main() {
  Config c;
  Point a{-2,0}, b{2,0};
  Grid raw{120,100,.05,{-3,-2.5},std::vector<unsigned char>(12000)};
  for (int y=0;y<62;++y) raw.cells[y*120+60]=254;
  raw.cells[90*120+10]=255;
  Grid g=raw;
  g.prepare(.26);
  check(!g.inside({3,0}) && !g.inside({NAN,0}));
  check(g.cost({-.21,0})>=253 && g.cost({-.5,0})==0);
  check(g.cost({-2.48,2.02})>=253 && g.cost({-2.95,0})>=253);
  check(g.edge(a,b,2)==inf);
  auto never=[] {return false;};
  auto begin=std::chrono::steady_clock::now();
  auto path=search(g,a,b,c,never);
  std::cout<<"绕障耗时（毫秒） "<<std::chrono::duration<double,std::milli>(
    std::chrono::steady_clock::now()-begin).count()<<std::endl;
  auto again=search(g,a,b,c,never);
  check(path.size()>2 && path.size()==again.size() && d2(a,path.front())==0 && d2(b,path.back())==0);
  for (size_t i=1;i<path.size();++i) {
    check(d2(path[i],again[i])==0 && std::isfinite(g.edge(path[i-1],path[i],2)));
    for (int k=0;k<=100;++k) {
      auto p=lerp(path[i-1],path[i],k*.01);
      check(std::hypot(std::max({-p.x,0.,p.x-.05}),std::max(0.,p.y-.6))>.26);
    }
  }
  check(search(g,a,b,c,[]{return true;}).empty());
  check(search(g,a,a,c,never).size()==2);
  check(search(g,a,{0,0},c,never).empty());
  for (int y=62;y<100;++y) raw.cells[y*120+60]=255;
  raw.prepare(.26);
  check(search(raw,a,b,c,never).empty());
  for (auto &v: g.cells) v=126;
  check(std::abs(g.edge(a,b,2)-8)<1e-8);
  c.step_m=-1;
  try {c.validate(); return 1;} catch (const std::invalid_argument &) {}
  std::vector<Vertex> t{{a,-1,0,{1,3}}, {b,0,10,{2}}, {b,1,12,{}}, {b,0,2,{}}};
  rewire(t,1,3,4);
  check(t[2].cost==6 && t[1].parent==3 && t[0].children.size()==1);
}
