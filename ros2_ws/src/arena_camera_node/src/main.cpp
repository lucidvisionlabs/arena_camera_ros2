#include <csignal>

#include "ArenaCameraNode.h"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  // Closing the terminal tab (Ctrl+W) sends SIGHUP, which used to kill the
  // node with no cleanup, leaving the camera unreleased. Route SIGHUP to
  // rclcpp's SIGINT handling so it shuts down like Ctrl+C. Ignore SIGPIPE so
  // a closed log pipe (tee gone with the tab) can't kill us mid-cleanup.
  std::signal(SIGHUP, [](int) { std::raise(SIGINT); });
  std::signal(SIGPIPE, SIG_IGN);
  int rc = 0;
  {
    std::shared_ptr<ArenaCameraNode> node;
    try {
      node = std::make_shared<ArenaCameraNode>();
      rclcpp::spin(node);
    } catch (GenICam::GenericException& e) {
      RCLCPP_FATAL(rclcpp::get_logger("arena_camera_main"),
                   "fatal camera error, releasing camera and exiting: %s",
                   e.what());
      rc = 1;
    } catch (std::exception& e) {
      RCLCPP_FATAL(rclcpp::get_logger("arena_camera_main"),
                   "fatal error, releasing camera and exiting: %s", e.what());
      rc = 1;
    }
    // node goes out of scope here -> ~ArenaCameraNode() releases the camera
    // (DestroyDevice + CloseSystem) instead of the old abort() with no cleanup.
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return rc;
}
