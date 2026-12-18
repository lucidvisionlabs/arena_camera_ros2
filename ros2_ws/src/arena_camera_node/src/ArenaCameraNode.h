#pragma once

// TODO
// - remove m_ before private members
// - add const to member functions
// fix includes in all files
// - should we rclcpp::shutdown in construction instead
//

// std
#include <atomic>      // std::atomic (acquisition-thread / ptp-lock flags)
#include <chrono>      //chrono_literals
#include <condition_variable>  // interruptible sleep in the trigger loop
#include <cstdint>     // int64_t (action keys / ptp latch value)
#include <functional>  // std::bind , std::placeholders
#include <mutex>       // std::mutex (serialize action-command fires)
#include <thread>      // std::thread (action-mode acquisition loop)

// ros
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>           // WallTimer
#include <camera_info_manager/camera_info_manager.hpp>  // CameraInfoManager
#include <sensor_msgs/msg/camera_info.hpp>  // camera info msg published
#include <sensor_msgs/msg/image.hpp>  //image msg published
#include <std_srvs/srv/trigger.hpp>   // Trigger

// arena sdk
#include "ArenaApi.h"

class ArenaCameraNode : public rclcpp::Node
{
 public:
  ArenaCameraNode() : Node("arena_camera_node")
  {
    // set stdout buffer size for ROS defined size BUFSIZE
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);

    log_info(std::string("Creating \"") + this->get_name() + "\" node");
    parse_parameters_();
    initialize_();
    log_info(std::string("Created \"") + this->get_name() + "\" node");
  }

  ~ArenaCameraNode()
  {
    log_info("Destroying node");
    // Stop the action-mode acquisition loop (if running) before tearing the
    // stream down. join() returns once the loop's current GetImage() returns
    // or times out. For non-action nodes the thread is never started, so
    // joinable() is false and this is a no-op.
    {
      std::lock_guard<std::mutex> lock(m_stop_mutex_);
      m_stop_acquisition_ = true;
    }
    m_stop_cv_.notify_all();
    if (m_continuous_trigger_thread_.joinable()) {
      m_continuous_trigger_thread_.join();
    }
    if (m_acquisition_thread_.joinable()) {
      m_acquisition_thread_.join();
    }
    // m_pDevice / m_pSystem are shared_ptrs with custom deleters that already
    // call DestroyDevice / CloseSystem (see initialize_()). Calling those here
    // AND then resetting the pointer destroyed each object twice -> segfault
    // on Ctrl+C, so the camera was never released cleanly. Reset only; the
    // deleters do the cleanup exactly once. Device before system.
    if (m_pDevice) {
      try {
        m_pDevice->StopStream();
      } catch (...) {}
      m_pDevice.reset();
    }
    if (m_pSystem) {
      m_pSystem.reset();
    }
    log_info("Shutdown complete: device released");
  }

  void log_debug(std::string msg) { RCLCPP_DEBUG(this->get_logger(), msg.c_str()); };
  void log_info(std::string msg) { RCLCPP_INFO(this->get_logger(), msg.c_str()); };
  void log_warn(std::string msg) { RCLCPP_WARN(this->get_logger(), msg.c_str()); };
  void log_err(std::string msg) { RCLCPP_ERROR(this->get_logger(), msg.c_str()); };

 private:
  std::shared_ptr<Arena::ISystem> m_pSystem;
  std::shared_ptr<Arena::IDevice> m_pDevice;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr m_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr m_pub_camera_info_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> m_camera_info_manager_;
  rclcpp::TimerBase::SharedPtr m_wait_for_device_timer_callback_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_trigger_an_image_srv_;

  // -- synchronized (PTP + scheduled GigE Vision Action Command) triggering --
  // Service exposed only on the designated action master; fires one
  // synchronized shot across all cameras. Absolute name "/trigger_all".
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_trigger_all_srv_;
  // Optional steady-rate continuous triggering (action master only). Runs in
  // its own thread, phased to the PTP time grid (see
  // continuous_trigger_loop_()); not a host wall timer.
  std::thread m_continuous_trigger_thread_;
  // Wakes the trigger loop's sleep early on shutdown.
  std::mutex m_stop_mutex_;
  std::condition_variable m_stop_cv_;
  // Action-mode acquisition runs in its own thread so the node can still spin
  // and serve services while waiting for triggered frames.
  std::thread m_acquisition_thread_;
  std::atomic<bool> m_stop_acquisition_{false};
  // Latched once this device's PtpStatus has settled on "Slave".
  std::atomic<bool> m_ptp_locked_{false};
  // Per-camera PTP health (every camera, not just the action master): poll
  // PtpStatus once a second, log every change, and warn every 10 s while not
  // synced. Runs for the whole session so mid-run sync loss is visible too.
  rclcpp::TimerBase::SharedPtr m_ptp_status_timer_;
  std::string m_ptp_last_status_;
  std::chrono::steady_clock::time_point m_ptp_status_since_;
  std::chrono::steady_clock::time_point m_ptp_last_warn_;
  void ptp_status_timer_callback_();
  int m_status_ticks_ = 0;
  bool ptp_status_log_ = true;
  double ptp_restart_after_s_ = 20.0;
  int m_ptp_restarts_ = 0;
  bool m_ptp_unsynced_ = false;
  std::chrono::steady_clock::time_point m_ptp_unsynced_since_;
  double exposure_auto_lock_after_s_ = 0.0;
  bool m_exposure_auto_checked_ = false;
  double exposure_auto_max_us_ = 0.0;
  // File for this camera's full settings (feature_file parameter; "" = off).
  std::string feature_file_;
  // Serializes manual (/trigger_all) and continuous-timer fires.
  std::mutex m_fire_mutex_;

  std::string serial_;
  bool is_passed_serial_;

  std::string topic_;
  std::string camera_name_;
  std::string camera_info_url_;
  std::string camera_intrinsics_file_;
  std::string camera_info_topic_;

  size_t width_;
  bool is_passed_width;

  size_t height_;
  bool is_passed_height;

  double gain_;
  bool is_passed_gain_;

  double exposure_time_;
  bool is_passed_exposure_time_;

  int64_t target_brightness_;
  bool is_passed_target_brightness_;

  double gamma_;
  bool is_passed_gamma_;

  bool reverse_x_;  // horizontal flip (GenICam ReverseX)
  bool reverse_y_;  // vertical flip   (GenICam ReverseY)

  std::string pixelformat_pfnc_;
  std::string pixelformat_ros_;
  bool is_passed_pixelformat_ros_;

  bool trigger_mode_activated_;
  bool load_default_profile_ = true;  // false = skip UserSetLoad Default (diagnostic)

  double frame_rate_;

  // -- params for synchronized action-command triggering (used when
  //    trigger_mode is true; see set_nodes_action_trigger_mode_()) --
  bool action_master_;                  // exactly one node fires the broadcast
  int64_t action_device_key_;           // identical on all six cameras
  int64_t action_group_key_;            // identical on all six cameras
  int64_t action_group_mask_;           // identical on all six cameras
  double action_lead_time_;             // seconds added ahead of exec time
  double action_trigger_rate_;          // Hz; >0 enables continuous triggering
  int64_t action_get_image_timeout_ms_; // GetImage timeout in action loop
  int64_t ptp_domain_;                  // applied only when non-zero
  double ptp_lock_timeout_sec_;         // max wait for PtpStatus == "Slave"
  // GigE Vision stream-channel transmission shaping (0 = leave camera default).
  // Used to stagger when each camera transmits its already-captured frame so
  // the six synchronized frames do not all hit the host at once. Affects
  // TRANSMISSION only, not exposure/capture, so header.stamp sync is unchanged.
  int64_t gev_scpd_;                    // packet delay
  int64_t gev_scftd_;                   // frame-transmission delay (per-camera)
  int64_t mtu_;                         // GevSCPSPacketSize; 0 = auto-negotiated (default), else force e.g. 1500 / 9000

  bool white_balance_enable_;           // BalanceWhiteEnable; master toggle for white balance correction
  std::string white_balance_auto_;      // BalanceWhiteAuto; "Off", "Once", "Continuous"
  bool white_balance_passed_ = false;   // apply WB only when a WB param was passed

  std::string pub_qos_history_;
  bool is_passed_pub_qos_history_;

  size_t pub_qos_history_depth_;
  bool is_passed_pub_qos_history_depth_;

  std::string pub_qos_reliability_;
  bool is_passed_pub_qos_reliability_;

  void parse_parameters_();
  void initialize_();

  void wait_for_device_timer_callback_();

  void run_();
  // TODO :
  // - handle misconfigured device
  Arena::IDevice* create_device_ros_();
  void set_nodes_();
  void set_nodes_load_default_profile_();
  void set_nodes_roi_();
  void set_nodes_gain_();
  void set_nodes_pixelformat_();
  void set_nodes_exposure_();
  void set_nodes_target_brightness_();
  void set_nodes_gamma_();
  // Clamp a float node write into the camera's [min, max] (warns if clamped).
  double clamp_to_node_range_(GenApi::INodeMap* nodemap, const char* node_name,
                              double value);
  // Log ExposureAuto/ExposureTime/GainAuto/Gain/Gamma as the camera reports
  // them after StartStream; errors if static exposure did not take.
  void log_exposure_state_();
  // Write every camera feature to feature_file_ (Arena feature stream).
  void save_feature_file_();
  void set_nodes_reverse_();
  void set_nodes_trigger_mode_();
  void set_nodes_action_trigger_mode_();
  void set_nodes_ptp_();
  void set_nodes_frame_rate_();
  void set_nodes_transmission_delay_();
  void set_nodes_mtu_();
  void set_nodes_white_balance_();
  void set_nodes_test_pattern_image_();
  void publish_images_();
  // Action-mode acquisition loop (runs in m_acquisition_thread_).
  void publish_images_action_();
  // Latch this device's current PTP time (ns).
  int64_t latch_ptp_ns_();
  // Action master only: broadcast one GigE Vision action command that executes
  // at the absolute PTP time exec_time_ns.
  void send_action_command_(int64_t exec_time_ns, int64_t latched_ptp_ns,
                            const char* tag);
  // Action master only: one synchronized shot at the next whole PTP second
  // (+ lead).
  void fire_single_shot_action_command_();
  // Block until this device's PtpStatus settles on "Slave" (or timeout).
  bool wait_for_ptp_lock_();
  // /trigger_all service handler (one synchronized shot).
  void trigger_all_callback_(
      std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  // Continuous-rate trigger loop (runs in m_continuous_trigger_thread_).
  void continuous_trigger_loop_();
  // Sleep up to d; returns false if shutdown was requested meanwhile.
  bool sleep_unless_stopped_(std::chrono::nanoseconds d);

  void publish_an_image_on_trigger_(
      std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void msg_form_image_(Arena::IImage* pImage,
                       sensor_msgs::msg::Image& image_msg);
  sensor_msgs::msg::CameraInfo load_camera_intrinsics_(const std::string& path);
  void publish_camera_info_(const std_msgs::msg::Header& header);
};
