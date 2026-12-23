// One process per robot hosting the reduced Nav2 stack: controller_server (Regulated Pure Pursuit),
// planner_server (Smac Hybrid) and their lifecycle manager, on one multi-threaded executor.
// Parameters come from the process --params-file (keys robotN/controller_server, robotN/local_costmap/...).
// It replaces a launch-time component container: loading components by service timed out under start-up
// load (robot2 of a two-robot smoke run: "failed to send response to load_node (timeout)").
#include <memory>

#include "nav2_controller/controller_server.hpp"
#include "nav2_lifecycle_manager/lifecycle_manager.hpp"
#include "nav2_planner/planner_server.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto controller = std::make_shared<nav2_controller::ControllerServer>(options);
  auto planner = std::make_shared<nav2_planner::PlannerServer>(options);
  auto manager = std::make_shared<nav2_lifecycle_manager::LifecycleManager>(
    rclcpp::NodeOptions().use_global_arguments(true));
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller->get_node_base_interface());
  executor.add_node(planner->get_node_base_interface());
  executor.add_node(manager);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
