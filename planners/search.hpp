#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace indoor_planners {
constexpr double inf = std::numeric_limits<double>::infinity();
struct Point { double x, y; };
inline double square(double x) { return x*x; }
inline double d2(Point p, Point q) { return square(p.x-q.x)+square(p.y-q.y); }
inline Point lerp(Point p, Point q, double t) {
  return {p.x+(q.x-p.x)*t, p.y+(q.y-p.y)*t};
}

struct Config {
  int seed=17, max_iterations=2000, timeout_ms=300;
  double robot_radius=.26, step_m=.45, cost_weight=2.;
  void validate() const {
    if (seed<0 || max_iterations<1 || max_iterations>100000 || timeout_ms<1 ||
        !(robot_radius>0 && robot_radius<=5 && step_m>0 && step_m<=10 &&
          cost_weight>=0 && cost_weight<=1000))
      throw std::invalid_argument("规划器参数超出范围");
  }
};

struct Grid {
  int w,h;
  double res;
  Point origin;
  std::vector<unsigned char> cells;
  void prepare(double radius) {
    if (w<=0 || h<=0 || w>30000 || h>30000 || cells.size()!=size_t(w)*h ||
        !(res>=.001 && res<10 && radius>0 && radius<=5))
      throw std::invalid_argument("代价地图尺寸错误");
    // 端点和障碍物格中心各有半个对角线误差，线段采样再加八分之一格。
    const double r=radius/res+std::sqrt(2.)+.125;
    const int m=int(r);
    for (int y=0; y<h; ++y) for (int x=0; x<w; ++x) {
      if (cells[y*w+x]<254) continue;
      for (int j=std::max(0,y-m); j<=std::min(h-1,y+m); ++j) {
        const int n=int(std::sqrt(r*r-square(j-y)));
        for (int i=std::max(0,x-n); i<=std::min(w-1,x+n); ++i) {
          auto &c=cells[j*w+i];
          if (c<253) c=253;
        }
      }
    }
    for (int y=0; y<h; ++y) for (int x=0; x<w; ++x)
      if (std::min({x,y,w-1-x,h-1-y})<=radius/res+.125) cells[y*w+x]=253;
  }
  bool inside(Point p) const {
    const double x=(p.x-origin.x)/res, y=(p.y-origin.y)/res;
    return x>=0 && x<w && y>=0 && y<h;
  }
  int cost(Point p) const {
    if (!inside(p)) return 255;
    return cells[int((p.y-origin.y)/res)*w+int((p.x-origin.x)/res)];
  }
  double edge(Point p, Point q, double weight) const {
    if (!inside(p) || !inside(q)) return inf;
    double d=std::sqrt(d2(p,q)), sum=0;
    int n=std::max(1,int(std::ceil(4*d/res)));
    for (int i=0; i<=n; ++i) {
      int c=cost(lerp(p,q,double(i)/n));
      if (c>=253) return inf;
      sum+=(i==0 || i==n) ? .5*c : c;
    }
    return d*(1.+weight*sum/(252.*n));
  }
};

struct Vertex {
  Point p;
  int parent;
  double cost;
  std::vector<int> children;
};

inline void rewire(std::vector<Vertex> &tree, int node, int parent, double cost) {
  auto &siblings=tree[tree[node].parent].children;
  siblings.erase(std::find(siblings.begin(),siblings.end(),node));
  tree[parent].children.push_back(node);
  tree[node].parent=parent;
  double delta=cost-tree[node].cost;
  std::vector<int> pending{node};
  while (!pending.empty()) {
    int v=pending.back();
    pending.pop_back();
    tree[v].cost+=delta;
    auto &c=tree[v].children;
    pending.insert(pending.end(),c.begin(),c.end());
  }
}

inline std::vector<Point> search(const Grid &g, Point start, Point goal, Config cfg,
                                 const std::function<bool()> &expired) {
  cfg.validate();
  if (g.cost(start)>=253 || g.cost(goal)>=253) return {};
  if (d2(start,goal)<1e-18) return {start,goal};
  std::mt19937 rng(cfg.seed);
  std::uniform_real_distribution<double> u;
  std::vector<Vertex> tree{{start,-1,0,{}}};
  const double step=cfg.step_m;
  for (int it=0; it<cfg.max_iterations && !expired(); ++it) {
    Point p=(it%10==0) ? goal : Point{g.origin.x+u(rng)*g.w*g.res,g.origin.y+u(rng)*g.h*g.res};
    int nearest=0, count=int(tree.size());
    double best=inf;
    for (int i=0; i<count; ++i) {
      double sq=d2(tree[i].p,p);
      if (sq<best) { nearest=i; best=sq; }
    }
    if (best<1e-16) continue;
    if (best>step*step) p=lerp(tree[nearest].p,p,step/std::sqrt(best));
    if (g.cost(p)>=253) continue;
    // 二维重连半径随树增长收缩，最近节点额外保留用于扩展。
    double radius2=std::min(square(2*step),4*g.w*g.h*square(g.res)*std::log(count+1.)/count);
    int parent=-1;
    double cost=inf;
    std::vector<std::pair<int,double>> near;
    for (int i=0; i<count; ++i) {
      auto &v=tree[i];
      if (i!=nearest && d2(v.p,p)>radius2) continue;
      double edge=g.edge(v.p,p,cfg.cost_weight);
      if (!std::isfinite(edge)) continue;
      near.emplace_back(i,edge);
      if (v.cost+edge<cost) { parent=i; cost=v.cost+edge; }
    }
    if (parent<0) continue;
    tree.push_back({p,parent,cost,{}});
    tree[parent].children.push_back(count);
    for (auto [i,d]: near)
      if (cost+d+1e-10<tree[i].cost) rewire(tree,i,count,cost+d);
  }
  int last=-1;
  double best=inf;
  for (int i=0; i<int(tree.size()); ++i) {
    auto &v=tree[i];
    if (d2(v.p,goal)>step*step) continue;
    double total=v.cost+g.edge(v.p,goal,cfg.cost_weight);
    if (total<best) { last=i; best=total; }
  }
  if (last<0) return {};
  std::vector<Point> path{goal};
  while (last>=0) {
    if (d2(tree[last].p,path.back())>1e-18) path.push_back(tree[last].p);
    last=tree[last].parent;
  }
  std::reverse(path.begin(),path.end());
  return path;
}
}  // namespace indoor_planners
