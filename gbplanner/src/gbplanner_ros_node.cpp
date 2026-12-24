#include <string>
#include <vector>

#include <gflags/gflags.h>
#include <glog/logging.h>
#include <rclcpp/rclcpp.hpp>

#include "gbplanner/gbplanner_ros.h"

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  google::InstallFailureSignalHandler();

  // gflags aborts on any unrecognised "--" flag.  Under ROS 1 the extra tokens
  // on the command line were "name:=value" remappings, which gflags skipped;
  // ROS 2 passes "--ros-args --params-file ..." instead, so the ROS arguments
  // have to be stripped before gflags sees them.
  std::vector<std::string> non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char*> non_ros_argv;
  non_ros_argv.reserve(non_ros_args.size());
  for (std::string& arg : non_ros_args) non_ros_argv.push_back(arg.data());
  int non_ros_argc = static_cast<int>(non_ros_argv.size());
  char** non_ros_argv_data = non_ros_argv.data();
  google::ParseCommandLineFlags(&non_ros_argc, &non_ros_argv_data, false);

  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("gbplanner_node");

  GbplannerRos planner(node.get());

  // Five groups, one thread each, standing in for ROS 1's single spin thread
  // (see gbplanner/planner_lock.h):
  //  - planner: every planning callback, mutually exclusive;
  //  - timer: Rrg's timers, kept from overtaking queued planner callbacks;
  //  - query: the D-GHOST services, so they can run while a planning callback
  //    has released the lock in runGlobalPlanner's wait;
  //  - odometry: the pose sources, outside the lock;
  //  - default: voxblox, which takes the same mutex as the planner lock to
  //    integrate a cloud, so it lands between planner callbacks.
  // Planner, timer and query callbacks never overlap: all run under the lock,
  // which serves them in arrival order.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 5);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
