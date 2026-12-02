#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>
#include <cstdint>

namespace pm01_fastlio_nav::corridor {
struct Point { double x{}, y{}; };
using Line = std::vector<Point>;
inline double distance(Point a, Point b) { return std::hypot(a.x-b.x,a.y-b.y); }
inline size_t nearest(const Line& path, Point robot) {
  return std::min_element(path.begin(),path.end(),[robot](Point a,Point b){
    return distance(a,robot)<distance(b,robot);
  })-path.begin();
}
struct Grid {
  enum class Coverage { observed, measured_obstacles };
  unsigned w{}, h{};
  double x{}, y{}, cell{}, radius{};
  std::vector<uint8_t> cost;
  Point occupied_by_robot{NAN,NAN};
  // Check all cells intersected by the circular PM01 footprint. Cost inflation
  // guides side selection; physical collisions and unknown space veto the arc.
  int footprint(Point p, Coverage coverage = Coverage::observed) const {
    if (!(cell>0) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
        p.x-radius<x || p.y-radius<y || p.x+radius>=x+w*cell || p.y+radius>=y+h*cell) return 255;
    int worst=0;
    for (int j=int((p.y-radius-y)/cell);j<=int((p.y+radius-y)/cell);++j)
      for (int i=int((p.x-radius-x)/cell);i<=int((p.x+radius-x)/cell);++i) {
        const double dx=std::max(0.,std::abs(x+(i+.5)*cell-p.x)-cell*.5);
        const double dy=std::max(0.,std::abs(y+(j+.5)*cell-p.y)-cell*.5);
        if (dx*dx+dy*dy>radius*radius) continue;
        const auto value=cost[j*w+i];
        if (value==254) return 254;
        if (value==255 && coverage==Coverage::measured_obstacles) continue;
        // At grid resolution the cells occupied by the standing robot are a
        // known starting footprint. Every newly intersected cell needs sensor
        // coverage. Never mask measured occupied cells, even under the robot.
        if (value==255 && std::isfinite(occupied_by_robot.x)) {
          const double cx=x+(i+.5)*cell, cy=y+(j+.5)*cell;
          const double ox=std::max(0.,std::abs(cx-occupied_by_robot.x)-cell*.5);
          const double oy=std::max(0.,std::abs(cy-occupied_by_robot.y)-cell*.5);
          if (ox*ox+oy*oy<=radius*radius) continue;
        }
        worst=std::max(worst,int(value));
      }
    return worst;
  }
};
struct Reach { Line line; double length{}; bool hit{}; bool occupied{}; };
inline Reach visible(const Grid& grid,const Grid* frozen,const Line& path,Point robot,double horizon) {
  Reach out{{robot},0.,false};
  size_t first=nearest(path,robot);
  // Navfn starts at a grid-cell centre. Do not steer backwards to a sampled
  // point underfoot; check the sweep from the real pose to the next stride.
  while (first+1<path.size() && distance(robot,path[first])<std::min(.15,2*grid.cell)) ++first;
  for (size_t i=first;i<path.size() && out.length<horizon;++i) {
    const auto a=out.line.back(), b=path[i];
    const double length=distance(a,b);
    if (length<1e-5) continue;
    const int steps=std::max(1,int(std::ceil(length/(.4*grid.cell))));
    for (int j=1;j<=steps;++j) {
      const double t=std::min(double(j)/steps,(horizon-out.length)/length);
      Point p{a.x+t*(b.x-a.x),a.y+t*(b.y-a.y)};
      const auto cost=grid.footprint(p);
      if (cost>=254 || (frozen && frozen->footprint(p)>=254)) {
        out.hit=true;out.occupied=(cost==254);out.length+=length*double(j-1)/steps;return out;
      }
      out.line.push_back(p);
      if (t < double(j)/steps || j==steps) {out.length+=t*length; break;}
    }
  }
  return out;
}
inline double length(const Line& path) {
  double total=0.;
  for (size_t i=1;i<path.size();++i) total+=distance(path[i-1],path[i]);
  return total;
}
struct Arc { Line points; size_t join{}; int side{}; };
inline Arc bypass(const Grid& live,const Grid* fixed,const Line& route,Point robot,int prefer,double yaw=0.) {
  Arc best;
  double best_cost=std::numeric_limits<double>::infinity(), travelled=0., next=1.1;
  Point last=robot;
  for (size_t i=nearest(route,robot);i<route.size();++i) {
    const auto end=route[i]; travelled+=distance(last,end); last=end;
    if (travelled<next && i+1<route.size()) continue;
    if (travelled>3.) break;
    next=travelled+.28;
    const double d=distance(robot,end);
    if (d<.7) continue;
    const double dx=(end.x-robot.x)/d, dy=(end.y-robot.y)/d;
    for (const int side : {1,-1}) for (const double offset : {0.,.38,.58,.80,1.05}) {
      Line points; double peak=0.; bool valid=true;
      const int steps=std::ceil((2*d+3.15*offset)/(.4*live.cell));
      const auto& after=route[std::min(i+1,route.size()-1)];
      const double tangent=distance(end,after)>1e-5 ? std::atan2(after.y-end.y,after.x-end.x) : std::atan2(dy,dx);
      for (int j=0;j<=steps;++j) {
        const double t=double(j)/steps, a=std::sin(3.141592653589793*t);
        const double bend=side*offset*a*a;
        const double u=1-t, blend=t*t*(3-2*t);
        Point p{robot.x+blend*d*dx+d*t*u*(u*std::cos(yaw)-t*std::cos(tangent))-bend*dy,
                robot.y+blend*d*dy+d*t*u*(u*std::sin(yaw)-t*std::sin(tangent))+bend*dx};
        const int cost=live.footprint(p);
        if (cost>=254 || (fixed && fixed->footprint(p)>=254)) {valid=false; break;}
        peak=std::max(peak,double(cost));
        points.push_back(p);
      }
      if (!valid) continue;
      // Validate the merge onto the original route as well as the arc itself.
      Line tail(route.begin()+i,route.end());
      if (visible(live,fixed,tail,end,.35).hit) continue;
      const double score=peak/253. + offset/(d*d) + .08*travelled + (prefer && prefer!=side ? 2.:0.);
      if (score<best_cost) {best_cost=score; best={std::move(points),i,side};}
    }
  }
  return best;
}
// Two close obstacles may require two bends before rejoining the guide path.
inline Arc connectedBypass(const Grid& grid, const Grid* fixed, const Line& route,
                           Point robot, int prefer, double yaw) {
  Arc result;
  if (route.empty()) return result;
  const double radius=2.85;
  const int half=static_cast<int>(std::ceil(radius/grid.cell)), width=2*half+1;
  if (width>151) return result;
  const int count=width*width, start=half*width+half;
  auto position=[&](int id) {
    return Point{robot.x+(id%width-half)*grid.cell, robot.y+(id/width-half)*grid.cell};
  };
  auto index=[&](Point p) {
    const int x=half+std::lround((p.x-robot.x)/grid.cell);
    const int y=half+std::lround((p.y-robot.y)/grid.cell);
    return x>=0 && y>=0 && x<width && y<width ? y*width+x : -1;
  };
  auto cost=[&](Point p) {
    return std::max(grid.footprint(p),fixed ? fixed->footprint(p) : 0);
  };
  auto edge=[&](Point a,Point b) {
    const int steps=std::max(1,int(std::ceil(distance(a,b)/(.35*grid.cell))));
    for (int i=1;i<=steps;++i) {
      const double t=double(i)/steps;
      if (cost({a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t})>=254) return false;
    }
    return true;
  };
  if (cost(robot)>=254) return result;
  std::vector<int> joins(count,-1),parent(count,-1),cell_cost(count,-1);
  const auto first=nearest(route,robot);
  double length_on_route=0.;
  Point previous=robot;
  for (auto i=first;i<route.size();++i) {
    length_on_route+=distance(previous,route[i]); previous=route[i];
    if (length_on_route>radius) break;
    if (length_on_route<.45 && i+1<route.size()) continue;
    const int id=index(route[i]);
    if (id<0 || !edge(position(id),route[i])) continue;
    if (visible(grid,fixed,route,route[i],.35).hit) continue;
    joins[id]=int(i);
  }
  if (std::all_of(joins.begin(),joins.end(),[](int i){return i<0;})) return result;
  using Item=std::pair<double,int>;
  std::priority_queue<Item,std::vector<Item>,std::greater<Item>> open;
  std::vector<double> best(count,INFINITY);
  best[start]=0.;open.push({0.,start});
  int finish=-1;
  while (!open.empty()) {
    const auto [score,id]=open.top();open.pop();
    if (score!=best[id]) continue;
    if (id!=start && joins[id]>=0) {finish=id;break;}
    const auto a=position(id);
    for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
      const int x=id%width+dx,y=id/width+dy;
      if ((!dx&&!dy) || x<0 || y<0 || x>=width || y>=width) continue;
      const int n=y*width+x;
      const auto b=position(n);
      if (cell_cost[n]<0) cell_cost[n]=cost(b);
      if (cell_cost[n]>=254 || distance(robot,b)>radius) continue;
      const double direction=(b.x-a.x)*std::cos(yaw)+(b.y-a.y)*std::sin(yaw);
      const double side=(b.y-robot.y)*std::cos(yaw)-(b.x-robot.x)*std::sin(yaw);
      const double step=distance(a,b)*(1.+2.*cell_cost[n]/253.+(prefer*side<-.12 ? .60 : 0.));
      const double proposed=score+step+(id==start && direction<0. ? .5 : 0.);
      if (proposed>=best[n] || !edge(a,b)) continue;
      parent[n]=id;best[n]=proposed;open.push({proposed,n});
    }
  }
  if (finish<0) return result;
  Line reverse;
  for (int id=finish;id!=start;id=parent[id]) reverse.push_back(position(id));
  Line raw{robot};raw.insert(raw.end(),reverse.rbegin(),reverse.rend());
  result.join=joins[finish];raw.push_back(route[result.join]);
  result.points={robot};
  double biggest_side=0.;
  for (size_t i=0;i+1<raw.size();) {
    size_t j=raw.size()-1;
    while (j>i+1 && !edge(raw[i],raw[j])) --j;
    const auto a=raw[i],b=raw[j];
    const int steps=std::max(1,int(std::ceil(distance(a,b)/(.45*grid.cell))));
    for (int k=1;k<=steps;++k) {
      const double f=double(k)/steps;
      Point q{a.x+f*(b.x-a.x),a.y+f*(b.y-a.y)};
      result.points.push_back(q);
      double side=(q.y-robot.y)*std::cos(yaw)-(q.x-robot.x)*std::sin(yaw);
      if (std::abs(side)>std::abs(biggest_side)) biggest_side=side;
    }
    i=j;
  }
  result.side=std::abs(biggest_side)<.05 && prefer ? prefer : (biggest_side>=0. ? 1 : -1);
  return result;
}

// Solve clearance = stride_time * v + v^2 / (2 * deceleration).
inline double speedFor(double clearance,double delay,double deceleration) {
  if (clearance<=0.) return 0.;
  return 2*clearance/(delay+std::sqrt(delay*delay+2*clearance/deceleration));
}
}  // namespace pm01_fastlio_nav::corridor
