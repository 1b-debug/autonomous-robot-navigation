#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_loader.hpp"
int main() {
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  auto plugin = loader.createSharedInstance("indoor_planners::RRTStar");
  return plugin ? 0 : 1;
}
