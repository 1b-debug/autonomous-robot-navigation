#include "search.hpp"
#include <chrono>
#include <mutex>
#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace indoor_planners {
using Pose = geometry_msgs::msg::PoseStamped;
using Clock = std::chrono::steady_clock;
class RRTStar final : public nav2_core::GlobalPlanner {
  Config config_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  rclcpp::Clock::SharedPtr clock_;
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
                 std::string name, std::shared_ptr<tf2_ros::Buffer>,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    auto node=parent.lock();
    if (!node || !map) throw nav2_core::PlannerException("缺少节点或地图");
    map_=map;
    clock_=node->get_clock();
    auto get=[&](std::string key, auto &value) {
      key=name+"."+key;
      if (!node->has_parameter(key)) node->declare_parameter(key,value);
      node->get_parameter(key,value);
    };
    get("seed",config_.seed);
    get("max_iterations",config_.max_iterations);
    get("timeout_ms",config_.timeout_ms);
    get("step_m",config_.step_m);
    get("robot_radius",config_.robot_radius);
    get("cost_weight",config_.cost_weight);
    config_.validate();
  }
  void cleanup() override { map_.reset(); clock_.reset(); }
  void activate() override {}
  void deactivate() override {}
  nav_msgs::msg::Path createPlan(const Pose &start, const Pose &goal,
                                std::function<bool()> cancel) override {
    auto begin=Clock::now();
    auto expired=[&]() {
      if (cancel && cancel()) throw nav2_core::PlannerCancelled("采样取消");
      return Clock::now()-begin>=std::chrono::milliseconds(config_.timeout_ms);
    };
    nav_msgs::msg::Path result;
    result.header.frame_id=map_->getGlobalFrameID();
    result.header.stamp=clock_->now();
    if (start.header.frame_id!=result.header.frame_id || goal.header.frame_id!=result.header.frame_id)
      throw nav2_core::PlannerTFError("输入与地图坐标系不匹配");
    Grid grid;
    {
      auto cm=map_->getCostmap();
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*cm->getMutex());
      grid.w=cm->getSizeInCellsX();
      grid.h=cm->getSizeInCellsY();
      grid.res=cm->getResolution();
      grid.origin={cm->getOriginX(),cm->getOriginY()};
      grid.cells.assign(cm->getCharMap(),cm->getCharMap()+size_t(grid.w)*grid.h);
    }
    double radius=std::max(config_.robot_radius,map_->getRobotRadius());
    for (const auto &p: map_->getRobotFootprint()) radius=std::max(radius,std::hypot(p.x,p.y));
    grid.prepare(radius);
    Point a{start.pose.position.x,start.pose.position.y}, b{goal.pose.position.x,goal.pose.position.y};
    if (!grid.inside(a)) throw nav2_core::StartOutsideMapBounds("起点越界");
    if (!grid.inside(b)) throw nav2_core::GoalOutsideMapBounds("终点越界");
    if (grid.cost(a)>=253) throw nav2_core::StartOccupied("起点净空不足");
    if (grid.cost(b)>=253) throw nav2_core::GoalOccupied("终点净空不足");
    auto path=search(grid,a,b,config_,expired);
    if (expired()) throw nav2_core::PlannerTimedOut("超出采样时间预算");
    if (path.empty()) throw nav2_core::NoValidPathCouldBeFound("预算内未找到可行路径");
    Pose pose;
    pose.header=result.header;
    for (size_t i=1; i<path.size(); ++i) {
      Point p=path[i-1], q=path[i];
      double half=.5*std::atan2(q.y-p.y,q.x-p.x);
      pose.pose.orientation.z=std::sin(half);
      pose.pose.orientation.w=std::cos(half);
      int n=std::max(1,int(std::ceil(std::sqrt(d2(p,q))/grid.res)));
      for (int j=0; j<n; ++j) {
        auto point=lerp(p,q,double(j)/n);
        pose.pose.position.x=point.x;
        pose.pose.position.y=point.y;
        result.poses.push_back(pose);
      }
    }
    result.poses.front().pose=start.pose;
    pose.pose=goal.pose;
    result.poses.push_back(pose);
    if (expired()) throw nav2_core::PlannerTimedOut("超出输出时间预算");
    RCLCPP_INFO(rclcpp::get_logger("indoor_planners"),"采样完成 %zu 点 %.3f ms",
                result.poses.size(),std::chrono::duration<double,std::milli>(Clock::now()-begin).count());
    return result;
  }
};
}  // namespace indoor_planners
PLUGINLIB_EXPORT_CLASS(indoor_planners::RRTStar, nav2_core::GlobalPlanner)
