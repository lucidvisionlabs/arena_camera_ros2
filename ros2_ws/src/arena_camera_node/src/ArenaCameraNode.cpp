#include <algorithm>  // std::max (ptp-lock attempt count)
#include <chrono>     // config-step timing
#include <cmath>      // std::llround (trigger rate in mHz)
#include <cstring>    // memcopy
#include <fstream>    // std::ifstream
#include <stdexcept>  // std::runtime_err
#include <string>
#include <vector>

// JSON
#include <nlohmann/json.hpp>

// ROS
#include "rmw/types.h"
#include <sensor_msgs/distortion_models.hpp>

// ArenaSDK
#include "ArenaCameraNode.h"
#include "light_arena/deviceinfo_helper.h"
#include "rclcpp_adapter/pixelformat_translation.h"
#include "rclcpp_adapter/quilty_of_service_translation.cpp"

void ArenaCameraNode::parse_parameters_()
{
  std::string nextParameterToDeclare = "";
  try {
    int serial_integer = this->declare_parameter<int>("serial", 0);
    serial_ = std::to_string(serial_integer);
    is_passed_serial_ = serial_integer != 0;
      
    nextParameterToDeclare = "load_default_profile";
    load_default_profile_ = this->declare_parameter("load_default_profile", true);

    nextParameterToDeclare = "pixelformat";
    pixelformat_ros_ = this->declare_parameter("pixelformat", "");
    is_passed_pixelformat_ros_ = pixelformat_ros_ != "";

    nextParameterToDeclare = "width";
    width_ = this->declare_parameter("width", 0);
    is_passed_width = width_ > 0;

    nextParameterToDeclare = "height";
    height_ = this->declare_parameter("height", 0);
    is_passed_height = height_ > 0;

    nextParameterToDeclare = "gain";
    gain_ = this->declare_parameter("gain", -1.0);
    is_passed_gain_ = gain_ >= 0;

    nextParameterToDeclare = "exposure_time";
    exposure_time_ = this->declare_parameter("exposure_time", -1.0);
    is_passed_exposure_time_ = exposure_time_ >= 0;

    nextParameterToDeclare = "target_brightness";
    target_brightness_ = this->declare_parameter("target_brightness", -1);
    is_passed_target_brightness_ = target_brightness_ >= 0;

    nextParameterToDeclare = "gamma";
    gamma_ = this->declare_parameter("gamma", -1.0);
    is_passed_gamma_ = gamma_ >= 0;

    // Image flip (matches the ReverseX/ReverseY toggles in ArenaView).
    nextParameterToDeclare = "reverse_x";
    reverse_x_ = this->declare_parameter("reverse_x", false);

    nextParameterToDeclare = "reverse_y";
    reverse_y_ = this->declare_parameter("reverse_y", false);

    nextParameterToDeclare = "trigger_mode";
    trigger_mode_activated_ = this->declare_parameter("trigger_mode", false);
    // no need to is_passed_trigger_mode_ because it is already a boolean

    nextParameterToDeclare = "frame_rate";
    frame_rate_ = this->declare_parameter("frame_rate", 30.0);

    // -- synchronized (PTP + scheduled GigE Vision Action Command) triggering --
    // When trigger_mode is true the cameras capture on TriggerSource=Action0.
    // action_master designates the single node that broadcasts the action
    // command. The device/group key/mask MUST be identical on all six cameras
    // and on the fire command.
    nextParameterToDeclare = "action_master";
    action_master_ = this->declare_parameter("action_master", false);

    nextParameterToDeclare = "action_device_key";
    action_device_key_ =
        this->declare_parameter<int64_t>("action_device_key", 1);

    nextParameterToDeclare = "action_group_key";
    action_group_key_ = this->declare_parameter<int64_t>("action_group_key", 1);

    nextParameterToDeclare = "action_group_mask";
    action_group_mask_ =
        this->declare_parameter<int64_t>("action_group_mask", 1);

    nextParameterToDeclare = "action_lead_time";
    action_lead_time_ = this->declare_parameter("action_lead_time", 0.05);

    nextParameterToDeclare = "action_trigger_rate";
    action_trigger_rate_ = this->declare_parameter("action_trigger_rate", 0.0);

    nextParameterToDeclare = "action_get_image_timeout";
    action_get_image_timeout_ms_ =
        this->declare_parameter<int64_t>("action_get_image_timeout", 1000);

    nextParameterToDeclare = "ptp_domain";
    ptp_domain_ = this->declare_parameter<int64_t>("ptp_domain", 0);

    nextParameterToDeclare = "ptp_lock_timeout";
    ptp_lock_timeout_sec_ = this->declare_parameter("ptp_lock_timeout", 60.0);

    // GigE Vision transmission shaping. gev_scftd staggers per-camera frame
    // transmission so synchronized frames do not all arrive at the host at once
    // (helps high-rate multi-camera recording); gev_scpd spaces out packets.
    // 0 = leave the camera default. These affect transmission only, not capture.
    nextParameterToDeclare = "gev_scpd";
    gev_scpd_ = this->declare_parameter<int64_t>("gev_scpd", 0);

    nextParameterToDeclare = "gev_scftd";
    gev_scftd_ = this->declare_parameter<int64_t>("gev_scftd", 0);

    nextParameterToDeclare = "ptp_restart_after";
    // Experimental recovery: if this camera's PTP stays un-synced (Listening,
    // Uncalibrated, ...) for this many seconds, turn PTP off and on again,
    // up to 3 times. 0 = off. "unreadable" (camera not answering) is excluded.
    ptp_restart_after_s_ = this->declare_parameter("ptp_restart_after", 20.0);

    nextParameterToDeclare = "ptp_status_log";
    // Poll PtpStatus once a second and log changes (diagnostic). false = off.
    ptp_status_log_ = this->declare_parameter("ptp_status_log", true);

    nextParameterToDeclare = "exposure_auto_lock_after";
    // Seconds to let ExposureAuto=Once converge before forcing it Off (locking
    // the current exposure). 0 (default) = off: locking too early can freeze a
    // camera mid-convergence. Prefer exposure_auto_max to protect the rate.
    exposure_auto_lock_after_s_ =
        this->declare_parameter("exposure_auto_lock_after", 0.0);

    nextParameterToDeclare = "exposure_auto_max";
    // Upper limit (us) for auto exposure. 0 (default) = camera default limit.
    // In trigger mode exposure + frame readout (~21 ms on TRT023S at full res)
    // must fit in the trigger period, or the camera skips every other trigger:
    // at 30 Hz keep exposure under ~12 ms (the launcher passes 10000).
    exposure_auto_max_us_ = this->declare_parameter("exposure_auto_max", 0.0);

    nextParameterToDeclare = "feature_file";
    // Save the camera's full settings to this file once the driver has
    // applied all of them, before the trigger starts. "" (default) = off.
    feature_file_ = this->declare_parameter("feature_file", std::string(""));

    nextParameterToDeclare = "mtu";
    // 0 (default) = leave the packet size to StreamAutoNegotiatePacketSize,
    // which picks jumbo frames when the NIC/switch support them. Forcing 1500
    // here would silently undo jumbo frames on the vehicle.
    mtu_ = this->declare_parameter<int64_t>("mtu", 0);

    nextParameterToDeclare = "white_balance_enable";
    white_balance_enable_ = this->declare_parameter("white_balance_enable", true);

    nextParameterToDeclare = "white_balance_auto";
    white_balance_auto_ = this->declare_parameter("white_balance_auto", std::string("Continuous"));
    // Only touch white balance when either parameter is passed explicitly, so
    // launches that don't ask for it keep the camera's own default behavior.
    {
      const auto& overrides =
          this->get_node_parameters_interface()->get_parameter_overrides();
      white_balance_passed_ = overrides.count("white_balance_enable") > 0 ||
                              overrides.count("white_balance_auto") > 0;
    }

    nextParameterToDeclare = "camera_name";
    camera_name_ = this->declare_parameter("camera_name", "arena_camera");
    // no need to is_passed_camera_name_

    nextParameterToDeclare = "topic";
    topic_ = this->declare_parameter(
        "topic", std::string("/") + this->get_name() + "/images");
    // no need to is_passed_topic_

    nextParameterToDeclare = "camera_info_url";
    camera_info_url_ = this->declare_parameter("camera_info_url", "");
    // empty means camera_info_manager default
    // (~/.ros/camera_info/<camera_name>.yaml) or uncalibrated

    nextParameterToDeclare = "camera_intrinsics_file";
    camera_intrinsics_file_ =
        this->declare_parameter("camera_intrinsics_file", "");
    // JSON intrinsics e.g. camera_intrinsics/intrinsics_matlab-cam1.json
    // overrides camera_info_url when passed

    nextParameterToDeclare = "camera_info_topic";
    // default is a sibling of the image topic
    // e.g. /arena_camera_node/images -> /arena_camera_node/camera_info
    auto last_slash = topic_.rfind('/');
    auto default_camera_info_topic =
        (last_slash == std::string::npos ? std::string("")
                                         : topic_.substr(0, last_slash + 1)) +
        "camera_info";
    camera_info_topic_ = this->declare_parameter("camera_info_topic",
                                                 default_camera_info_topic);

    nextParameterToDeclare = "qos_history";
    pub_qos_history_ = this->declare_parameter("qos_history", "");
    is_passed_pub_qos_history_ = pub_qos_history_ != "";

    nextParameterToDeclare = "qos_history_depth";
    pub_qos_history_depth_ = this->declare_parameter("qos_history_depth", 0);
    is_passed_pub_qos_history_depth_ = pub_qos_history_depth_ > 0;

    nextParameterToDeclare = "qos_reliability";
    pub_qos_reliability_ = this->declare_parameter("qos_reliability", "");
    is_passed_pub_qos_reliability_ = pub_qos_reliability_ != "";

  } catch (rclcpp::ParameterTypeException& e) {
    log_err(nextParameterToDeclare + " argument");
    throw;
  }
}

void ArenaCameraNode::initialize_()
{
  using namespace std::chrono_literals;
  // ARENASDK ---------------------------------------------------------------
  // Custom deleter for system
  m_pSystem =
      std::shared_ptr<Arena::ISystem>(nullptr, [=](Arena::ISystem* pSystem) {
        if (pSystem) {  // this is an issue for multi devices
          Arena::CloseSystem(pSystem);
          log_info("System is destroyed");
        }
      });
  // NOTE: shared_ptr::reset(raw) REPLACES the custom deleter above with plain
  // `delete`, which is wrong for Arena objects (segfault on shutdown). Pass the
  // deleter explicitly so CloseSystem runs exactly once.
  m_pSystem.reset(Arena::OpenSystem(), [this](Arena::ISystem* pSystem) {
    if (pSystem) {
      Arena::CloseSystem(pSystem);
      log_info("System is destroyed");
    }
  });

  // Custom deleter for device
  m_pDevice =
      std::shared_ptr<Arena::IDevice>(nullptr, [=](Arena::IDevice* pDevice) {
        if (m_pSystem && pDevice) {
          m_pSystem->DestroyDevice(pDevice);
          log_info("Device is destroyed");
        }
      });

  //
  // CHECK DEVICE CONNECTION ( timer ) --------------------------------------
  //
  // TODO
  // - Think of design that allow the node to start stream as soon as
  // it is initialized without waiting for spin to be called
  // - maybe change 1s to a smaller value
  m_wait_for_device_timer_callback_ = this->create_wall_timer(
      1s, std::bind(&ArenaCameraNode::wait_for_device_timer_callback_, this));

  //
  // TRIGGER (service) ------------------------------------------------------
  //
  using namespace std::placeholders;
  m_trigger_an_image_srv_ = this->create_service<std_srvs::srv::Trigger>(
      std::string(this->get_name()) + "/trigger_image",
      std::bind(&ArenaCameraNode::publish_an_image_on_trigger_, this, _1, _2));

  //
  // TRIGGER ALL (service) --------------------------------------------------
  //
  // Only the designated action master exposes /trigger_all. The name is
  // absolute (leading '/') so a single node owns it; the broadcast action
  // command it sends reaches every camera. Creating it only on the master
  // avoids the collision that would happen if all six nodes registered it.
  if (trigger_mode_activated_ && action_master_) {
    m_trigger_all_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/trigger_all",
        std::bind(&ArenaCameraNode::trigger_all_callback_, this, _1, _2));
    log_info(
        "\taction master: /trigger_all service is ready (fires one "
        "synchronized shot across all cameras)");
  }

  //
  // Publisher --------------------------------------------------------------
  //
  // m_pub_qos is rclcpp::SensorDataQoS has these defaults
  // https://github.com/ros2/rmw/blob/fb06b57975373b5a23691bb00eb39c07f1660ed7/rmw/include/rmw/qos_profiles.h#L25

  /*
  static const rmw_qos_profile_t rmw_qos_profile_sensor_data =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    5, // history depth
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false // avoid ros namespace conventions
  };
  */
  rclcpp::SensorDataQoS pub_qos_;
  // QoS history
  if (is_passed_pub_qos_history_) {
    if (is_supported_qos_histroy_policy(pub_qos_history_)) {
      pub_qos_.history(
          K_CMDLN_PARAMETER_TO_QOS_HISTORY_POLICY[pub_qos_history_]);
    } else {
      log_err(pub_qos_history_ + " is not supported for this node");
      // TODO
      // should thorow instead??
      // should this keeps shutting down if for some reasons this node is kept
      // alive
      throw;
    }
  }
  // QoS depth
  if (is_passed_pub_qos_history_depth_ &&
      K_CMDLN_PARAMETER_TO_QOS_HISTORY_POLICY[pub_qos_history_] ==
          RMW_QOS_POLICY_HISTORY_KEEP_LAST) {
    // TODO
    // test err msg withwhen -1
    pub_qos_.keep_last(pub_qos_history_depth_);
  }

  // Qos reliability
  if (is_passed_pub_qos_reliability_) {
    if (is_supported_qos_reliability_policy(pub_qos_reliability_)) {
      pub_qos_.reliability(
          K_CMDLN_PARAMETER_TO_QOS_RELIABILITY_POLICY[pub_qos_reliability_]);
    } else {
      log_err(pub_qos_reliability_ + " is not supported for this node");
      throw;
    }
  }

  // rmw_qos_history_policy_t history_policy_ = RMW_QOS_
  // rmw_qos_history_policy_t;
  // auto pub_qos_init = rclcpp::QoSInitialization(history_policy_, );

  m_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      this->get_parameter("topic").as_string(), pub_qos_);

  std::stringstream pub_qos_info;
  auto pub_qos_profile = pub_qos_.get_rmw_qos_profile();
  pub_qos_info
      << '\t' << "QoS history     = "
      << K_QOS_HISTORY_POLICY_TO_CMDLN_PARAMETER[pub_qos_profile.history]
      << '\n';
  pub_qos_info << "\t\t\t\t"
               << "QoS depth       = " << pub_qos_profile.depth << '\n';
  pub_qos_info << "\t\t\t\t"
               << "QoS reliability = "
               << K_QOS_RELIABILITY_POLICY_TO_CMDLN_PARAMETER[pub_qos_profile
                                                                  .reliability]
               << '\n';

  log_info(pub_qos_info.str());

  //
  // Camera info ------------------------------------------------------------
  //
  // also provides the set_camera_info service used by camera_calibration
  m_camera_info_manager_ =
      std::make_shared<camera_info_manager::CameraInfoManager>(
          this, camera_name_, camera_info_url_);
  if (!camera_intrinsics_file_.empty()) {
    if (!camera_info_url_.empty()) {
      log_warn("camera_intrinsics_file overrides camera_info_url");
    }
    m_camera_info_manager_->setCameraInfo(
        load_camera_intrinsics_(camera_intrinsics_file_));
    log_info(std::string("camera intrinsics loaded from ") +
             camera_intrinsics_file_);
  }
  m_pub_camera_info_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, pub_qos_);
  log_info(std::string("camera info published to ") + camera_info_topic_ +
           (m_camera_info_manager_->isCalibrated()
                ? " (calibrated)"
                : " (uncalibrated; only width/height are set)"));
}

void ArenaCameraNode::wait_for_device_timer_callback_()
{
  // something happend while checking for cameras
  if (!rclcpp::ok()) {
    log_err("Interrupted while waiting for arena camera. Exiting.");
    rclcpp::shutdown();
  }

  // camera discovery
  m_pSystem->UpdateDevices(100);  // in millisec
  auto device_infos = m_pSystem->GetDevices();

  // no camera is connected
  if (!device_infos.size()) {
    log_info("No arena camera is connected. Waiting for device(s)...");
  }
  // at least on is found
  else {
    m_wait_for_device_timer_callback_->cancel();
    log_info(std::to_string(device_infos.size()) +
             " arena device(s) has been discoved.");
    run_();
  }
}

void ArenaCameraNode::run_()
{
  auto device = create_device_ros_();
  // Explicit deleter (see note in initialize_): DestroyDevice, never `delete`.
  m_pDevice.reset(device, [this](Arena::IDevice* pDevice) {
    if (m_pSystem && pDevice) {
      m_pSystem->DestroyDevice(pDevice);
      log_info("Device is destroyed");
    }
  });
  set_nodes_();

  if (m_camera_info_manager_->isCalibrated()) {
    auto camera_info = m_camera_info_manager_->getCameraInfo();
    if (camera_info.width != width_ || camera_info.height != height_) {
      log_warn(std::string("camera calibration resolution ") +
               std::to_string(camera_info.width) + "X" +
               std::to_string(camera_info.height) +
               " does not match image resolution " + std::to_string(width_) +
               "X" + std::to_string(height_));
    }
  }

  log_info("\tset_nodes_ complete, starting stream...");
  m_pDevice->StartStream();
  log_info("\tstream started");

  if (is_passed_target_brightness_ && !is_passed_exposure_time_) {
    // Autoexposure mode: converge once on the startup scene, then lock. NOTE
    // this locks at whatever the lighting was at launch -- if the scene gets
    // brighter later in the run (shade -> sun) the frames blow out. Use a
    // static exposure_time for runs where that matters.
    if (exposure_auto_max_us_ > 0.0) {
      // [verify] LUCID node names; guarded so an unsupported camera just warns.
      try {
        auto nodemap = m_pDevice->GetNodeMap();
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ExposureAutoLimitAuto", "Off");
        Arena::SetNodeValue<double>(nodemap, "ExposureAutoUpperLimit", exposure_auto_max_us_);
        log_info("\tExposureAutoUpperLimit set to " +
                 std::to_string(Arena::GetNodeValue<double>(nodemap, "ExposureAutoUpperLimit")) +
                 " us");
      } catch (GenICam::GenericException& e) {
        log_warn(std::string("\tcould not cap auto exposure: ") + e.what());
      }
    }
    Arena::SetNodeValue<GenICam::gcstring>(m_pDevice->GetNodeMap(), "ExposureAuto", "Continuous");
    log_info("\tExposureAuto set to Continuous (capped)");
  }

  // Read back what the camera is actually doing now that it is streaming, so a
  // static exposure that did not "take" is visible in the log instead of only
  // in the (too bright) images.
  log_exposure_state_();

  // Before the master's trigger timer exists: on the single-threaded
  // executor a later save would delay the triggers.
  save_feature_file_();

  if (trigger_mode_activated_) {
    // PTP is enabled in synchronized mode: report its status on every camera.
    m_ptp_status_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&ArenaCameraNode::ptp_status_timer_callback_, this));
  }

  if (!trigger_mode_activated_) {
    // free-run: blocking publish loop, exactly as before.
    publish_images_();
  } else {
    // trigger_mode=true: synchronized capture via PTP + scheduled action
    // commands. Frames arrive only when a scheduled action command fires, so
    // run the GetImage/publish loop in a background thread; the node keeps
    // spinning to serve /trigger_all (master) and the continuous timer.
    m_stop_acquisition_ = false;
    m_acquisition_thread_ =
        std::thread(&ArenaCameraNode::publish_images_action_, this);

    if (action_master_ && action_trigger_rate_ > 0.0) {
      m_continuous_trigger_thread_ =
          std::thread(&ArenaCameraNode::continuous_trigger_loop_, this);
      log_info(std::string("\tcontinuous action triggering enabled at ") +
               std::to_string(action_trigger_rate_) +
               " Hz (aligned to the PTP time grid)");
    }
  }
}

void ArenaCameraNode::publish_images_()
{
  Arena::IImage* pImage = nullptr;
  while (rclcpp::ok()) {
    try {
      auto p_image_msg = std::make_unique<sensor_msgs::msg::Image>();
      pImage = m_pDevice->GetImage(1000);
      msg_form_image_(pImage, *p_image_msg);

      auto header = p_image_msg->header;
      m_pub_->publish(std::move(p_image_msg));
      publish_camera_info_(header);

      log_info(std::string("image ") + std::to_string(pImage->GetFrameId()) +
               " published to " + topic_);
      this->m_pDevice->RequeueBuffer(pImage);
      pImage = nullptr;

    } catch (GenICam::GenericException& e) {
      if (pImage) {
        this->m_pDevice->RequeueBuffer(pImage);
        pImage = nullptr;
      }
      log_warn(std::string("GenICam exception while publishing an image\n") +
               e.what());
    } catch (std::exception& e) {
      if (pImage) {
        this->m_pDevice->RequeueBuffer(pImage);
        pImage = nullptr;
      }
      log_warn(std::string("Exception occurred while publishing an image\n") +
               e.what());
    }
  };
}

void ArenaCameraNode::publish_images_action_()
{
  // Action-mode acquisition loop. Frames arrive only when a scheduled action
  // command fires, so GetImage() routinely times out while idle; those
  // timeouts are expected and swallowed quietly to avoid log spam.
  Arena::IImage* pImage = nullptr;
  while (rclcpp::ok() && !m_stop_acquisition_) {
    try {
      pImage = m_pDevice->GetImage(
          static_cast<uint64_t>(action_get_image_timeout_ms_));
      auto p_image_msg = std::make_unique<sensor_msgs::msg::Image>();
      msg_form_image_(pImage, *p_image_msg);
      auto header = p_image_msg->header;
      m_pub_->publish(std::move(p_image_msg));
      publish_camera_info_(header);
      log_info(std::string("image ") + std::to_string(pImage->GetFrameId()) +
               " published to " + topic_);
      m_pDevice->RequeueBuffer(pImage);
      pImage = nullptr;
    } catch (GenICam::TimeoutException&) {
      // [verify] GenICam::TimeoutException is the standard Arena/LUCID type
      // thrown by GetImage() on timeout. Expected between triggers -> keep
      // waiting quietly. No buffer was handed out, so nothing to requeue.
      continue;
    } catch (GenICam::GenericException& e) {
      if (pImage) {
        m_pDevice->RequeueBuffer(pImage);
        pImage = nullptr;
      }
      log_warn(std::string("GenICam exception in action acquisition loop\n") +
               e.what());
    } catch (std::exception& e) {
      if (pImage) {
        m_pDevice->RequeueBuffer(pImage);
        pImage = nullptr;
      }
      log_warn(std::string("Exception in action acquisition loop\n") +
               e.what());
    }
  }
}

bool ArenaCameraNode::wait_for_ptp_lock_()
{
  if (m_ptp_locked_) {
    return true;
  }
  auto nodemap = m_pDevice->GetNodeMap();

  // "Settled" is approximated by a sustained run of consecutive "Slave" reads
  // (PTP can briefly report Slave before the offset converges).
  const int required_consecutive = 5;
  const auto poll_interval = std::chrono::milliseconds(500);
  const int max_attempts =
      std::max(1, static_cast<int>((ptp_lock_timeout_sec_ * 1000.0) /
                                   static_cast<double>(poll_interval.count())));

  int consecutive = 0;
  for (int attempt = 0;
       attempt < max_attempts && rclcpp::ok() && !m_stop_acquisition_;
       ++attempt) {
    std::string status;
    try {
      // [verify] PtpStatus enum string "Slave" on the vehicle SDK.
      status = Arena::GetNodeValue<GenICam::gcstring>(nodemap, "PtpStatus");
    } catch (GenICam::GenericException& e) {
      log_warn(std::string("could not read PtpStatus: ") + e.what());
    }

    if (status == "Slave") {
      if (++consecutive >= required_consecutive) {
        m_ptp_locked_ = true;
        log_info(
            "PTP locked: this camera reports 'Slave' (synchronized to the RTK "
            "grandmaster)");
        return true;
      }
    } else {
      consecutive = 0;
      log_info(std::string("waiting for PTP lock; PtpStatus=") + status);
    }
    std::this_thread::sleep_for(poll_interval);
  }

  log_err(
      "PTP did not settle on 'Slave' within ptp_lock_timeout; refusing to fire "
      "the action command. Check the grandmaster (RTK), the PTP domain, and "
      "the switch.");
  return false;
}

int64_t ArenaCameraNode::latch_ptp_ns_()
{
  // Latch this device's current PTP time (disciplined to the RTK GPS
  // grandmaster) and read it back in nanoseconds.
  auto deviceNodeMap = m_pDevice->GetNodeMap();
  Arena::ExecuteNode(deviceNodeMap, "PtpDataSetLatch");
  return Arena::GetNodeValue<int64_t>(deviceNodeMap, "PtpDataSetLatchValue");
}

void ArenaCameraNode::send_action_command_(int64_t exec_time_ns,
                                           int64_t latched_ptp_ns,
                                           const char* tag)
{
  std::lock_guard<std::mutex> lock(m_fire_mutex_);
  auto systemNodeMap = m_pSystem->GetTLSystemNodeMap();

  // Configure and fire the broadcast action command on the system nodemap.
  // [verify] the six ActionCommand* system-nodemap node names on the vehicle
  // SDK. The keys/mask MUST match what every camera was configured with.
  Arena::SetNodeValue<int64_t>(systemNodeMap, "ActionCommandDeviceKey",
                               action_device_key_);
  Arena::SetNodeValue<int64_t>(systemNodeMap, "ActionCommandGroupKey",
                               action_group_key_);
  Arena::SetNodeValue<int64_t>(systemNodeMap, "ActionCommandGroupMask",
                               action_group_mask_);
  // Broadcast to every camera on the subnet.
  Arena::SetNodeValue<int64_t>(systemNodeMap, "ActionCommandTargetIP",
                               static_cast<int64_t>(0xFFFFFFFF));
  Arena::SetNodeValue<int64_t>(systemNodeMap, "ActionCommandExecuteTime",
                               exec_time_ns);
  Arena::ExecuteNode(systemNodeMap, "ActionCommandFireCommand");

  log_info(std::string("fired scheduled action command: exec_time(ns, RTK)=") +
           std::to_string(exec_time_ns) +
           " latched_ptp(ns)=" + std::to_string(latched_ptp_ns) + " [" + tag +
           "]");
}

void ArenaCameraNode::fire_single_shot_action_command_()
{
  const int64_t curr_ptp = latch_ptp_ns_();
  const int64_t lead_ns = static_cast<int64_t>(action_lead_time_ * 1e9);
  const int64_t one_second_ns = 1000000000LL;
  // Round the latched time UP to the next whole second, then add the lead so
  // even a latch landing just before a second boundary keeps full margin.
  const int64_t next_second = ((curr_ptp / one_second_ns) + 1) * one_second_ns;
  send_action_command_(next_second + lead_ns, curr_ptp, "single shot");
}

bool ArenaCameraNode::sleep_unless_stopped_(std::chrono::nanoseconds d)
{
  std::unique_lock<std::mutex> lock(m_stop_mutex_);
  return !m_stop_cv_.wait_for(lock, d, [this] {
    return m_stop_acquisition_.load() || !rclcpp::ok();
  });
}

// Continuous triggering, aligned to a fixed grid on the PTP clock.
//
// Frame k fires at exactly slot_time(k) = floor(k * 1e9 / rate) ns of PTP time
// (TAI since the PTP epoch), so the capture instants are pinned to the RTK
// grandmaster: for integer rates every frame lands on the same sub-second
// phase, and whole-second boundaries are always slots. The host clock only
// decides *when we send* each command, never *when the cameras fire*, so host
// oscillator drift and scheduling jitter no longer leak into frame timing.
//
// Each command is sent `action_lead_time` before its slot (as before), which
// keeps at most ceil(lead / period) commands pending at the cameras -- one when
// lead < 1/rate, matching LUCID's single-pending-scheduled-action model. After
// each send, the loop sleeps (on the host steady clock) until the next slot's
// send time, measured from the PTP latch it just took; the host clock only has
// to be accurate over one period, and every iteration re-latches PTP.
//
// If a send arrives too late (less than half the lead left before its slot),
// that slot is skipped instead of being fired with too little margin, and the
// drop is logged. Slots are never fired twice.
void ArenaCameraNode::continuous_trigger_loop_()
{
  // Rate as an exact integer in millihertz, so slot times are computed with
  // integer arithmetic (no rounding error builds up, even for e.g. 3 Hz).
  const int64_t rate_mhz =
      static_cast<int64_t>(std::llround(action_trigger_rate_ * 1000.0));
  if (rate_mhz <= 0) {
    log_err("continuous trigger: action_trigger_rate too small; not starting");
    return;
  }
  constexpr __int128 kNsPerSecTimesMhz = static_cast<__int128>(1000000000000LL);
  // PTP time of slot k (floor). Monotonic in k.
  auto slot_time = [&](int64_t k) -> int64_t {
    return static_cast<int64_t>(static_cast<__int128>(k) * kNsPerSecTimesMhz /
                                rate_mhz);
  };
  // Smallest k with slot_time(k) >= t (t >= 0).
  auto first_slot_at_or_after = [&](int64_t t) -> int64_t {
    const __int128 num = static_cast<__int128>(t) * rate_mhz;
    return static_cast<int64_t>((num + kNsPerSecTimesMhz - 1) /
                                kNsPerSecTimesMhz);
  };

  const int64_t period_ns = slot_time(1);
  const int64_t lead_ns = static_cast<int64_t>(action_lead_time_ * 1e9);
  // Minimum margin a command must still have before its execute time;
  // anything later is skipped rather than risk arriving after it.
  const int64_t min_margin_ns = lead_ns / 2;
  if (lead_ns >= period_ns) {
    log_warn(
        "continuous trigger: action_lead_time >= 1/action_trigger_rate, so "
        "more than one scheduled action will be pending at the cameras; "
        "lower action_lead_time if frames are dropped");
  }

  int64_t last_k = -1;  // last slot sent; -1 = (re)start
  int64_t sent = 0;
  int64_t skipped = 0;
  auto last_skip_log = std::chrono::steady_clock::now() - std::chrono::hours(1);

  while (rclcpp::ok() && !m_stop_acquisition_) {
    // Gate on PTP lock (re-checked after a PTP restart clears m_ptp_locked_).
    if (!m_ptp_locked_) {
      if (!wait_for_ptp_lock_()) {
        log_warn("continuous trigger: PTP not locked yet; retrying");
        if (!sleep_unless_stopped_(std::chrono::seconds(1))) break;
        continue;
      }
      last_k = -1;  // the PTP clock may have stepped: re-anchor on the grid
    }

    try {
      const int64_t curr_ptp = latch_ptp_ns_();
      const auto host_at_latch = std::chrono::steady_clock::now();

      int64_t k;
      if (last_k < 0) {
        k = first_slot_at_or_after(curr_ptp + lead_ns);
      } else {
        k = last_k + 1;
        if (slot_time(k) - curr_ptp < min_margin_ns) {
          // Woke too late for slot k (or the PTP time jumped): skip ahead to
          // the first slot we can still reach with full lead.
          const int64_t next_k = first_slot_at_or_after(curr_ptp + lead_ns);
          skipped += next_k - k;
          k = next_k;
          const auto now = std::chrono::steady_clock::now();
          if (now - last_skip_log > std::chrono::seconds(5)) {
            log_warn("continuous trigger: woke too late, skipped slot(s); "
                     "total skipped=" + std::to_string(skipped) +
                     " sent=" + std::to_string(sent));
            last_skip_log = now;
          }
        } else if (slot_time(k) - curr_ptp > lead_ns + period_ns) {
          // Woke early (should not happen: host steady clock vs PTP over one
          // period is ppm-level). Do not send yet; that would stack a second
          // pending command. Sleep until slot k's send time and retry.
          const auto wait = std::chrono::nanoseconds(slot_time(k) - lead_ns -
                                                     curr_ptp);
          if (!sleep_unless_stopped_(wait)) break;
          continue;
        }
      }

      const int64_t exec_time_ns = slot_time(k);
      if (last_k < 0 || exec_time_ns - curr_ptp > lead_ns) {
        // First slot after (re)start may be up to one period beyond the lead:
        // sleep until its send time so we keep the normal lead.
        const int64_t wait_ns = exec_time_ns - lead_ns - curr_ptp;
        if (wait_ns > 0) {
          const auto wake =
              host_at_latch + std::chrono::nanoseconds(wait_ns);
          if (!sleep_unless_stopped_(wake - std::chrono::steady_clock::now()))
            break;
        }
      }

      send_action_command_(exec_time_ns, curr_ptp, "continuous");
      last_k = k;
      ++sent;

      // Sleep until slot k+1's send time (lead before it), measured on the
      // host steady clock from the latch above. Over one period the host/PTP
      // rate difference is negligible, and the next iteration re-latches.
      const int64_t next_send_ptp = slot_time(k + 1) - lead_ns;
      const auto wake =
          host_at_latch + std::chrono::nanoseconds(next_send_ptp - curr_ptp);
      const auto now = std::chrono::steady_clock::now();
      if (wake > now && !sleep_unless_stopped_(wake - now)) break;
    } catch (GenICam::GenericException& e) {
      log_warn(std::string("continuous fire GenICam exception: ") + e.what());
      last_k = -1;
      if (!sleep_unless_stopped_(std::chrono::nanoseconds(period_ns))) break;
    } catch (std::exception& e) {
      log_warn(std::string("continuous fire exception: ") + e.what());
      last_k = -1;
      if (!sleep_unless_stopped_(std::chrono::nanoseconds(period_ns))) break;
    }
  }
}

void ArenaCameraNode::trigger_all_callback_(
    std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!trigger_mode_activated_ || !action_master_) {
    response->success = false;
    response->message =
        "this node is not the action master (needs trigger_mode:=true and "
        "action_master:=true)";
    log_warn(response->message);
    return;
  }

  if (!wait_for_ptp_lock_()) {
    response->success = false;
    response->message = "PTP is not locked; refusing to fire";
    return;
  }

  try {
    fire_single_shot_action_command_();
    response->success = true;
    response->message =
        "scheduled action command fired (single synchronized shot)";
    log_info(response->message);
  } catch (GenICam::GenericException& e) {
    response->success = false;
    response->message =
        std::string("GenICam exception while firing action command: ") +
        e.what();
    log_warn(response->message);
  } catch (std::exception& e) {
    response->success = false;
    response->message =
        std::string("exception while firing action command: ") + e.what();
    log_warn(response->message);
  }
}

void ArenaCameraNode::msg_form_image_(Arena::IImage* pImage,
                                      sensor_msgs::msg::Image& image_msg)
{
  try {
    // 1 ) Header
    //      - stamp.sec
    //      - stamp.nanosec
    //      - Frame ID
    //
    // The camera timestamp is PTP time (TAI). Convert it to UTC so stamps line
    // up with the other sensors (lidar etc.). Only the published stamp is
    // shifted; action-command scheduling stays on raw PTP time.
    // TAI - UTC = 37 s since 2017-01-01; update if a leap second is added.
    constexpr int64_t kTaiUtcOffsetNs = 37LL * 1000000000LL;
    const int64_t utc_ns =
        static_cast<int64_t>(pImage->GetTimestampNs()) - kTaiUtcOffsetNs;
    image_msg.header.stamp.sec = static_cast<int32_t>(utc_ns / 1000000000);
    image_msg.header.stamp.nanosec =
        static_cast<uint32_t>(utc_ns % 1000000000);
    image_msg.header.frame_id = camera_name_;

    //
    // 2 ) Height
    //
    image_msg.height = height_;

    //
    // 3 ) Width
    //
    image_msg.width = width_;

    //
    // 4 ) encoding
    //
    image_msg.encoding = pixelformat_ros_;

    //
    // 5 ) is_big_endian
    //
    // TODO what to do if unknown
    image_msg.is_bigendian = pImage->GetPixelEndianness() ==
                             Arena::EPixelEndianness::PixelEndiannessBig;
    //
    // 6 ) step
    //
    // TODO could be optimized by moving it out
    auto pixel_length_in_bytes = pImage->GetBitsPerPixel() / 8;
    auto width_length_in_bytes = pImage->GetWidth() * pixel_length_in_bytes;
    image_msg.step =
        static_cast<sensor_msgs::msg::Image::_step_type>(width_length_in_bytes);

    //
    // 7) data
    //
    auto image_data_length_in_bytes = width_length_in_bytes * height_;
    image_msg.data.resize(image_data_length_in_bytes);
    auto x = pImage->GetData();
    std::memcpy(&image_msg.data[0], pImage->GetData(),
                image_data_length_in_bytes);

  } catch (...) {
    log_warn(
        "Failed to create Image ROS MSG. Published Image Msg might be "
        "corrupted");
  }
}

sensor_msgs::msg::CameraInfo ArenaCameraNode::load_camera_intrinsics_(
    const std::string& path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("could not open camera_intrinsics_file " + path);
  }

  sensor_msgs::msg::CameraInfo camera_info;
  try {
    auto intrinsics = nlohmann::json::parse(file);

    camera_info.width = intrinsics.at("image_width").get<uint32_t>();
    camera_info.height = intrinsics.at("image_height").get<uint32_t>();

    // K: 3x3 row-major, principal point 0-based (OpenCV)
    auto& camera_matrix = intrinsics.at("camera_matrix");
    for (size_t row = 0; row < 3; ++row) {
      for (size_t col = 0; col < 3; ++col) {
        camera_info.k[row * 3 + col] =
            camera_matrix.at(row).at(col).get<double>();
      }
    }

    // D: OpenCV order (k1, k2, p1, p2, k3[, k4, k5, k6])
    camera_info.d = intrinsics.at("dist_coeffs").get<std::vector<double>>();
  } catch (nlohmann::json::exception& e) {
    throw std::runtime_error("invalid camera_intrinsics_file " + path + ": " +
                             e.what());
  }

  if (camera_info.d.size() == 5) {
    camera_info.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
  } else if (camera_info.d.size() == 8) {
    camera_info.distortion_model =
        sensor_msgs::distortion_models::RATIONAL_POLYNOMIAL;
  } else {
    throw std::runtime_error(
        "camera_intrinsics_file " + path + " has " +
        std::to_string(camera_info.d.size()) +
        " dist_coeffs; expected 5 (plumb_bob) or 8 (rational_polynomial)");
  }

  // monocular: no rectification rotation, projection is K
  const auto& k = camera_info.k;
  camera_info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  camera_info.p = {k[0], k[1], k[2], 0, k[3], k[4], k[5], 0, k[6], k[7], k[8], 0};

  return camera_info;
}

void ArenaCameraNode::publish_camera_info_(const std_msgs::msg::Header& header)
{
  auto p_camera_info_msg = std::make_unique<sensor_msgs::msg::CameraInfo>(
      m_camera_info_manager_->getCameraInfo());

  // uncalibrated: still report the image size
  if (p_camera_info_msg->width == 0 || p_camera_info_msg->height == 0) {
    p_camera_info_msg->width = static_cast<uint32_t>(width_);
    p_camera_info_msg->height = static_cast<uint32_t>(height_);
  }
  p_camera_info_msg->header = header;

  m_pub_camera_info_->publish(std::move(p_camera_info_msg));
}

void ArenaCameraNode::publish_an_image_on_trigger_(
    std::shared_ptr<std_srvs::srv::Trigger::Request> request /*unused*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!trigger_mode_activated_) {
    std::string msg =
        "Failed to trigger image because the device is not in trigger mode."
        "run `ros2 run arena_camera_node run --ros-args -p trigger_mode:=true`";
    log_warn(msg);
    response->message = msg;
    response->success = false;
  }

  log_info("A client triggered an image request");

  Arena::IImage* pImage = nullptr;
  try {
    // trigger
    bool triggerArmed = false;
    auto waitForTriggerCount = 10;
    do {
      // infinite loop when I step in (sometimes)
      triggerArmed =
          Arena::GetNodeValue<bool>(m_pDevice->GetNodeMap(), "TriggerArmed");

      if (triggerArmed == false && (waitForTriggerCount % 10) == 0) {
        log_info("waiting for trigger to be armed");
      }

    } while (triggerArmed == false);

    log_debug("trigger is armed; triggering an image");
    Arena::ExecuteNode(m_pDevice->GetNodeMap(), "TriggerSoftware");

    // get image
    auto p_image_msg = std::make_unique<sensor_msgs::msg::Image>();

    log_debug("getting an image");
    pImage = m_pDevice->GetImage(1000);
    auto msg = std::string("image ") + std::to_string(pImage->GetFrameId()) +
               " published to " + topic_;
    msg_form_image_(pImage, *p_image_msg);
    auto header = p_image_msg->header;
    m_pub_->publish(std::move(p_image_msg));
    publish_camera_info_(header);
    response->message = msg;
    response->success = true;

    log_info(msg);
    this->m_pDevice->RequeueBuffer(pImage);

  }

  catch (std::exception& e) {
    if (pImage) {
      this->m_pDevice->RequeueBuffer(pImage);
      pImage = nullptr;
    }
    auto msg =
        std::string("Exception occurred while grabbing an image\n") + e.what();
    log_warn(msg);
    response->message = msg;
    response->success = false;

  }

  catch (GenICam::GenericException& e) {
    if (pImage) {
      this->m_pDevice->RequeueBuffer(pImage);
      pImage = nullptr;
    }
    auto msg =
        std::string("GenICam Exception occurred while grabbing an image\n") +
        e.what();
    log_warn(msg);
    response->message = msg;
    response->success = false;
  }
}

Arena::IDevice* ArenaCameraNode::create_device_ros_()
{
  m_pSystem->UpdateDevices(100);  // in millisec
  auto device_infos = m_pSystem->GetDevices();
  if (!device_infos.size()) {
    // TODO: handel disconnection
    throw std::runtime_error(
        "camera(s) were disconnected after they were discovered");
  }

  // A camera that is busy (or still recovering) can miss a discovery round,
  // so retry for a while instead of aborting on the first miss.
  size_t index = 0;
  if (is_passed_serial_) {
    auto t0 = std::chrono::steady_clock::now();
    while (true) {
      try {
        index = DeviceInfoHelper::get_index_of_serial(device_infos, serial_);
        break;
      } catch (std::invalid_argument&) {
        if (!rclcpp::ok() ||
            std::chrono::steady_clock::now() - t0 > std::chrono::seconds(30)) {
          throw;
        }
        log_warn("\tserial " + serial_ + " not found in discovery (" +
                 std::to_string(device_infos.size()) +
                 " devices), retrying...");
        std::this_thread::sleep_for(std::chrono::seconds(1));
        m_pSystem->UpdateDevices(500);
        device_infos = m_pSystem->GetDevices();
      }
    }
  }

  auto pDevice = m_pSystem->CreateDevice(device_infos.at(index));
  log_info(std::string("device created ") +
           DeviceInfoHelper::info(device_infos.at(index)));
  // Log firmware so every run's per-camera log records it.
  try {
    GenICam::gcstring fw = Arena::GetNodeValue<GenICam::gcstring>(
        pDevice->GetNodeMap(), "DeviceFirmwareVersion");
    log_info(std::string("firmware serial=") + serial_ + " DeviceFirmwareVersion=" + fw.c_str());
  } catch (GenICam::GenericException& e) {
    log_info(std::string("firmware read failed: ") + e.what());
  }
  return pDevice;
}

// --- config timing (diagnostic) ---
// Runs fn and logs a WARN with the step name if it took longer than
// slow_ms. Used to find which camera register write stalls during setup.
#define ARENA_TIMED(name, slow_ms, ...)                                        \
  do {                                                                         \
    auto _t0 = std::chrono::steady_clock::now();                               \
    __VA_ARGS__;                                                               \
    double _ms = std::chrono::duration<double, std::milli>(                    \
                     std::chrono::steady_clock::now() - _t0).count();          \
    if (_ms > (slow_ms))                                                       \
      log_warn(std::string("\t[slow] ") + (name) + " took " +                  \
               std::to_string(static_cast<int>(_ms)) + " ms");                 \
  } while (0)

void ArenaCameraNode::set_nodes_()
{
  // Robustness: cameras occasionally go unresponsive for ~10-15 s during setup
  // (register writes return GC_ERR_BUSY or time out). Previously that threw out
  // of setup and aborted the process with no cleanup, which left the camera
  // wedged until a power cycle. Each step is idempotent, so retry it until it
  // succeeds or kStepDeadline passes. Stop retrying on Ctrl+C. If a step still
  // fails, the exception propagates to main(), which releases the camera
  // cleanly before exiting.
  const auto kStepDeadline = std::chrono::seconds(30);
  auto step = [this, kStepDeadline](const std::string& name, auto&& fn) {
    auto t0 = std::chrono::steady_clock::now();
    int attempt = 0;
    while (true) {
      ++attempt;
      std::string err;
      try {
        fn();
        double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0).count();
        if (ms > 300 || attempt > 1)
          log_warn("\t[slow] step " + name + " took " +
                   std::to_string(static_cast<int>(ms)) + " ms (" +
                   std::to_string(attempt) + " attempt(s))");
        return;
      } catch (GenICam::GenericException& e) {
        err = e.what();
      } catch (std::exception& e) {
        err = e.what();
      }
      bool out_of_time =
          std::chrono::steady_clock::now() - t0 > kStepDeadline;
      if (!rclcpp::ok() || out_of_time) {
        log_err("\t[FAIL] step " + name + " gave up after " +
                std::to_string(attempt) + " attempt(s): " + err);
        throw std::runtime_error("setup step '" + name + "' failed: " + err);
      }
      log_warn("\t[retry] step " + name + " attempt " +
               std::to_string(attempt) + " failed: " + err.substr(0, 160));
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  };

  step("load_default_profile", [&] { set_nodes_load_default_profile_(); });
  step("roi", [&] { set_nodes_roi_(); });
  step("gain", [&] { set_nodes_gain_(); });
  // Apply the flip BEFORE PixelFormat: flipping changes the effective Bayer
  // order, so the camera must already be reversed for the matching Bayer
  // PixelFormat (e.g. bayer_bggr8 for a 180 flip of an RGGB sensor) to be valid.
  step("reverse", [&] { set_nodes_reverse_(); });
  step("pixelformat", [&] { set_nodes_pixelformat_(); });
  step("exposure", [&] { set_nodes_exposure_(); });
  step("target_brightness", [&] { set_nodes_target_brightness_(); });
  step("gamma", [&] { set_nodes_gamma_(); });
  if (trigger_mode_activated_) {
    // trigger_mode=true: synchronized capture via PTP + scheduled GigE Vision
    // action commands. The action command gates every frame, so the free-run
    // AcquisitionFrameRate is intentionally NOT enabled here (see
    // set_nodes_action_trigger_mode_()).
    step("action_trigger_mode", [&] { set_nodes_action_trigger_mode_(); });
    step("ptp", [&] { set_nodes_ptp_(); });
  } else {
    // trigger_mode=false: free-run, exactly as before.
    set_nodes_trigger_mode_();
    set_nodes_ptp_();
    set_nodes_frame_rate_();
  }
  // configure Auto Negotiate Packet Size and Packet Resend
  log_info("\tconfiguring TL stream nodes...");
  try {
    Arena::SetNodeValue<bool>(m_pDevice->GetTLStreamNodeMap(), "StreamAutoNegotiatePacketSize", true);
    log_info("\t\tStreamAutoNegotiatePacketSize set");
  } catch (GenICam::GenericException& e) {
    log_warn(std::string("\tcould not set StreamAutoNegotiatePacketSize: ") + e.what());
  } catch (...) {}
  try {
    Arena::SetNodeValue<bool>(m_pDevice->GetTLStreamNodeMap(), "StreamPacketResendEnable", true);
    log_info("\t\tStreamPacketResendEnable set");
  } catch (GenICam::GenericException& e) {
    log_warn(std::string("\tcould not set StreamPacketResendEnable: ") + e.what());
  } catch (...) {}
  set_nodes_transmission_delay_();
  set_nodes_mtu_();
  set_nodes_white_balance_();

  //set_nodes_test_pattern_image_();
}

void ArenaCameraNode::set_nodes_load_default_profile_()
{
  if (!load_default_profile_) {
    log_info("\tdefault profile load SKIPPED (load_default_profile=false)");
    return;
  }
  auto nodemap = m_pDevice->GetNodeMap();
  // device run on default profile all the time if no args are passed
  // otherwise, overwise only these params
  Arena::SetNodeValue<GenICam::gcstring>(nodemap, "UserSetSelector", "Default");
  // execute the profile
  Arena::ExecuteNode(nodemap, "UserSetLoad");
  log_info("\tdefault profile is loaded");
}

void ArenaCameraNode::set_nodes_roi_()
{
  auto nodemap = m_pDevice->GetNodeMap();

  // Width -------------------------------------------------
  if (is_passed_width) {
    Arena::SetNodeValue<int64_t>(nodemap, "Width", width_);
  } else {
    width_ = Arena::GetNodeValue<int64_t>(nodemap, "Width");
  }

  // Height ------------------------------------------------
  if (is_passed_height) {
    Arena::SetNodeValue<int64_t>(nodemap, "Height", height_);
  } else {
    height_ = Arena::GetNodeValue<int64_t>(nodemap, "Height");
  }

  // TODO only if it was passed by ros arg
  log_info(std::string("\tROI set to ") + std::to_string(width_) + "X" +
           std::to_string(height_));
}

void ArenaCameraNode::set_nodes_gain_()
{
  auto nodemap = m_pDevice->GetNodeMap();
  if (is_passed_gain_) {  // not default
    // The default user set leaves GainAuto running, which would immediately
    // overwrite the value written below. Turn it off first, otherwise a "fixed"
    // exposure still drifts in brightness because auto-gain compensates for it.
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "GainAuto", "Off");
    gain_ = clamp_to_node_range_(nodemap, "Gain", gain_);
    Arena::SetNodeValue<double>(nodemap, "Gain", gain_);
    log_info(std::string("\tGainAuto set to Off, Gain set to ") +
             std::to_string(gain_) + " dB");
  } else if (is_passed_exposure_time_) {
    // Static exposure requested but no gain given. GainAuto must still be
    // turned off: with a fixed (short) exposure the camera's auto-gain would
    // otherwise crank gain to hit its brightness target, which is exactly the
    // "static exposure but the image is bright and noisy" symptom. 0 dB is the
    // sensor's clean floor and the right default when brightness is going to be
    // recovered in post. Pass gain:=<dB> to choose a different fixed gain.
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "GainAuto", "Off");
    Arena::SetNodeValue<double>(nodemap, "Gain", 0.0);
    log_info(
        "\tstatic exposure: GainAuto set to Off, Gain set to 0.0 dB "
        "(default; pass gain:=<dB> to override)");
  }
}

double ArenaCameraNode::clamp_to_node_range_(GenApi::INodeMap* nodemap,
                                             const char* node_name,
                                             double value)
{
  // Writing a float node outside its [min, max] throws a GenICam exception and
  // kills the node at startup. Clamp instead and say so, so a typo'd or
  // out-of-range exposure/gain still launches with the nearest legal value.
  try {
    GenApi::CFloatPtr pNode = nodemap->GetNode(node_name);
    if (!pNode || !GenApi::IsReadable(pNode)) {
      return value;
    }
    const double lo = pNode->GetMin();
    const double hi = pNode->GetMax();
    if (value < lo || value > hi) {
      const double clamped = std::min(std::max(value, lo), hi);
      log_warn(std::string("\t") + node_name + " " + std::to_string(value) +
               " is outside the camera's range [" + std::to_string(lo) + ", " +
               std::to_string(hi) + "]; using " + std::to_string(clamped));
      return clamped;
    }
  } catch (GenICam::GenericException& e) {
    log_warn(std::string("\tcould not read range of ") + node_name + ": " +
             e.what());
  }
  return value;
}

void ArenaCameraNode::set_nodes_pixelformat_()
{
  auto nodemap = m_pDevice->GetNodeMap();
  // TODO ---------------------------------------------------------------------
  // PIXEL FORMAT HANDLEING

  if (is_passed_pixelformat_ros_) {
    pixelformat_pfnc_ = K_ROS2_PIXELFORMAT_TO_PFNC[pixelformat_ros_];
    if (pixelformat_pfnc_.empty()) {
      throw std::invalid_argument("pixelformat is not supported!");
    }

    try {
      Arena::SetNodeValue<GenICam::gcstring>(nodemap, "PixelFormat",
                                             pixelformat_pfnc_.c_str());
      log_info(std::string("\tPixelFormat set to ") + pixelformat_pfnc_);

    } catch (GenICam::GenericException& e) {
      // TODO
      // an rcl expectation might be expected
      auto x = std::string("pixelformat is not supported by this camera");
      x.append(e.what());
      throw std::invalid_argument(x);
    }
  } else {
    pixelformat_pfnc_ =
        Arena::GetNodeValue<GenICam::gcstring>(nodemap, "PixelFormat");
    pixelformat_ros_ = K_PFNC_TO_ROS2_PIXELFORMAT[pixelformat_pfnc_];

    if (pixelformat_ros_.empty()) {
      log_warn(
          "the device current pixelfromat value is not supported by ROS2. "
          "please use --ros-args -p pixelformat:=\"<supported pixelformat>\".");
      // TODO
      // print list of supported pixelformats
    }
  }
}

void ArenaCameraNode::set_nodes_exposure_()
{
  if (is_passed_exposure_time_) {
    // Static exposure mode. Every frame of the run is exposed for exactly
    // exposure_time_ us; nothing on the camera adapts to the scene (gain is
    // locked in set_nodes_gain_(), target_brightness is ignored in
    // set_nodes_target_brightness_()). Expose DARK and lift in post.
    auto nodemap = m_pDevice->GetNodeMap();
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto", "Off");
    // Range is only meaningful once ExposureAuto is Off, hence the order.
    exposure_time_ = clamp_to_node_range_(nodemap, "ExposureTime", exposure_time_);
    Arena::SetNodeValue<double>(nodemap, "ExposureTime", exposure_time_);
    // The camera rounds to its exposure increment; log what it actually took.
    const double applied = Arena::GetNodeValue<double>(nodemap, "ExposureTime");
    log_info(std::string("\tExposureAuto set to Off, ExposureTime set to ") +
             std::to_string(applied) + " us (requested " +
             std::to_string(exposure_time_) + ")");
  }
}

void ArenaCameraNode::set_nodes_target_brightness_()
{
  if (is_passed_target_brightness_) {
    if (is_passed_exposure_time_) {
      // A static exposure_time is an explicit request for a fixed exposure;
      // it takes precedence. (Previously this ran after set_nodes_exposure_()
      // and switched ExposureAuto back on, silently discarding the fixed
      // exposure -- so a "static" launch came out auto-exposed and bright.)
      log_warn(
          "\tboth exposure_time and target_brightness were passed: keeping the "
          "static exposure_time and IGNORING target_brightness (ExposureAuto "
          "stays Off).");
      return;
    }
    auto nodemap = m_pDevice->GetNodeMap();
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto", "Continuous");
    Arena::SetNodeValue<int64_t>(nodemap, "TargetBrightness", target_brightness_);
    log_info(std::string("\tTargetBrightness set to ") + std::to_string(target_brightness_));
  }
}

void ArenaCameraNode::log_exposure_state_()
{
  // One line of ground truth from the camera after StartStream: exposure/gain
  // auto state and the values in effect. In static mode anything other than
  // ExposureAuto=Off / GainAuto=Off is an error worth shouting about, because
  // the images will be auto-brightened even though the launch asked for static.
  try {
    auto nodemap = m_pDevice->GetNodeMap();
    const std::string exposure_auto =
        Arena::GetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto").c_str();
    const std::string gain_auto =
        Arena::GetNodeValue<GenICam::gcstring>(nodemap, "GainAuto").c_str();
    const double exposure_us =
        Arena::GetNodeValue<double>(nodemap, "ExposureTime");
    const double gain_db = Arena::GetNodeValue<double>(nodemap, "Gain");
    std::string gamma_str = "n/a";
    try {
      gamma_str = std::to_string(Arena::GetNodeValue<double>(nodemap, "Gamma"));
    } catch (GenICam::GenericException&) {
    }

    // Auto-exposure settings, to compare cameras when one never converges.
    // Each read is optional: nodes a model lacks are shown as "n/a".
    std::string ae = "";
    auto rd_enum = [&](const char* n) {
      try { ae += std::string(" ") + n + "=" +
                  Arena::GetNodeValue<GenICam::gcstring>(nodemap, n).c_str(); }
      catch (GenICam::GenericException&) { ae += std::string(" ") + n + "=n/a"; }
    };
    auto rd_num = [&](const char* n) {
      try { ae += std::string(" ") + n + "=" +
                  std::to_string(Arena::GetNodeValue<double>(nodemap, n)); }
      catch (GenICam::GenericException&) {
        try { ae += std::string(" ") + n + "=" +
                    std::to_string(Arena::GetNodeValue<int64_t>(nodemap, n)); }
        catch (GenICam::GenericException&) { ae += std::string(" ") + n + "=n/a"; }
      }
    };
    rd_enum("ExposureAutoLimitAuto");
    rd_num("ExposureAutoLowerLimit");
    rd_num("ExposureAutoUpperLimit");
    rd_num("ExposureAutoDamping");
    rd_enum("ExposureAutoAlgorithm");
    rd_num("TargetBrightness");
    rd_enum("TriggerMode");
    rd_num("AcquisitionFrameRate");

    const std::string mode = is_passed_exposure_time_ ? "STATIC" : "auto";
    log_info(std::string("\texposure state (") + mode +
             "): ExposureAuto=" + exposure_auto + " ExposureTime=" +
             std::to_string(exposure_us) + " us, GainAuto=" + gain_auto +
             " Gain=" + std::to_string(gain_db) + " dB, Gamma=" + gamma_str +
             " |" + ae);

    if (is_passed_exposure_time_ &&
        (exposure_auto != "Off" || gain_auto != "Off")) {
      log_err(
          "\tstatic exposure was requested but the camera still reports "
          "ExposureAuto=" + exposure_auto + " / GainAuto=" + gain_auto +
          ". Frames will NOT be statically exposed.");
    }
  } catch (GenICam::GenericException& e) {
    log_warn(std::string("\tcould not read back exposure state: ") + e.what());
  }
}

void ArenaCameraNode::save_feature_file_()
{
  if (feature_file_.empty())
    return;
  const auto t0 = std::chrono::steady_clock::now();
  try {
    // All streamable features are selected unless Select() is called.
    Arena::FeatureStream stream(m_pDevice->GetNodeMap());
    stream.Write(feature_file_.c_str());
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - t0);
    log_info("\tcamera settings saved to " + feature_file_ + " (" +
             std::to_string(ms.count()) + " ms)");
  } catch (GenICam::GenericException& e) {
    log_warn("\tcould not save camera settings to " + feature_file_ + ": " +
             e.what());
  } catch (std::exception& e) {
    log_warn("\tcould not save camera settings to " + feature_file_ + ": " +
             e.what());
  }
}

void ArenaCameraNode::set_nodes_gamma_()
{
  if (is_passed_gamma_) {
    auto nodemap = m_pDevice->GetNodeMap();
    Arena::SetNodeValue<double>(nodemap, "Gamma", gamma_);
    log_info(std::string("\tGamma set to ") + std::to_string(gamma_));
  }
}

void ArenaCameraNode::set_nodes_reverse_()
{
  // Flip the image in the camera (same as the ReverseX/ReverseY toggles in
  // ArenaView). Set unconditionally so the value is deterministic each launch
  // (defaults are false). Must be set before StartStream.
  auto nodemap = m_pDevice->GetNodeMap();
  Arena::SetNodeValue<bool>(nodemap, "ReverseX", reverse_x_);
  Arena::SetNodeValue<bool>(nodemap, "ReverseY", reverse_y_);
  log_info(std::string("\tReverseX=") + (reverse_x_ ? "true" : "false") +
           " ReverseY=" + (reverse_y_ ? "true" : "false"));
}

void ArenaCameraNode::set_nodes_trigger_mode_()
{
  auto nodemap = m_pDevice->GetNodeMap();
  if (trigger_mode_activated_) {
    if (exposure_time_ < 0) {
      log_warn(
          "\tavoid long waits wating for triggered images by providing proper "
          "exposure_time.");
    }
    // Enable trigger mode before setting the source and selector
    // and before starting the stream. Trigger mode cannot be turned
    // on and off while the device is streaming.

    // Make sure Trigger Mode set to 'Off' after finishing this example
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerMode", "On");

    // Set the trigger source to software in order to trigger buffers
    // without the use of any additional hardware.
    // Lines of the GPIO can also be used to trigger.
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerSource",
                                           "Software");
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerSelector",
                                           "FrameStart");
    auto msg =
        std::string(
            "\ttrigger_mode is activated. To trigger an image run `ros2 run ") +
        this->get_name() + " trigger_image`";
    log_warn(msg);
  }
  // unset device from being in trigger mode if user did not pass trigger
  // mode parameter because the trigger nodes are not rest when loading
  // the user default profile
  else {
    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerMode", "Off");
  }
}

void ArenaCameraNode::set_nodes_action_trigger_mode_()
{
  auto nodemap = m_pDevice->GetNodeMap();

  if (exposure_time_ < 0) {
    log_warn(
        "\ttrigger_mode (synchronized): no fixed exposure_time provided. A "
        "fixed (bounded) exposure is recommended for deterministic "
        "synchronized capture under triggering.");
  }

  // Trigger configuration: capture exactly one frame per scheduled action
  // command. Select the trigger first, then enable it and route it to Action0.
  ARENA_TIMED("TriggerSelector", 100, Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerSelector",
                                         "FrameStart"));
  ARENA_TIMED("TriggerMode", 100, Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerMode", "On"));
  ARENA_TIMED("TriggerSource", 100, Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerSource", "Action0"));

  // Action command configuration. These keys/mask MUST be identical on all six
  // cameras and on the fire command (see send_action_command_()).
  ARENA_TIMED("ActionUnconditionalMode", 100, Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ActionUnconditionalMode",
                                         "On"));
  ARENA_TIMED("ActionSelector", 100, Arena::SetNodeValue<int64_t>(nodemap, "ActionSelector", 0));
  ARENA_TIMED("ActionDeviceKey", 100, Arena::SetNodeValue<int64_t>(nodemap, "ActionDeviceKey", action_device_key_));
  ARENA_TIMED("ActionGroupKey", 100, Arena::SetNodeValue<int64_t>(nodemap, "ActionGroupKey", action_group_key_));
  ARENA_TIMED("ActionGroupMask", 100, Arena::SetNodeValue<int64_t>(nodemap, "ActionGroupMask", action_group_mask_));

  // The scheduled action command fully gates acquisition; do not also cap the
  // free-run acquisition frame rate (which could silently drop triggered
  // frames). Guarded because the node may be read-only in some device states.
  try {
    ARENA_TIMED("AcquisitionFrameRateEnable", 100, Arena::SetNodeValue<bool>(nodemap, "AcquisitionFrameRateEnable", false));
  } catch (GenICam::GenericException&) {
    // not fatal; leave the camera's default frame-rate gating in place
  }

  log_info(
      std::string(
          "\ttrigger_mode activated (synchronized): TriggerSource=Action0 "
          "(scheduled GigE Vision action commands). device_key=") +
      std::to_string(action_device_key_) +
      " group_key=" + std::to_string(action_group_key_) +
      " group_mask=" + std::to_string(action_group_mask_));
}

void ArenaCameraNode::ptp_status_timer_callback_()
{
  if (!m_pDevice) return;
  // Exposure right after startup is the pre-convergence default; log what auto
  // exposure actually settled on, so slow frame rates can be explained.
  ++m_status_ticks_;
  if (exposure_auto_lock_after_s_ > 0.0 && !m_exposure_auto_checked_ &&
      m_status_ticks_ >= static_cast<int>(exposure_auto_lock_after_s_) &&
      is_passed_target_brightness_ && !is_passed_exposure_time_) {
    m_exposure_auto_checked_ = true;
    try {
      auto nodemap = m_pDevice->GetNodeMap();
      const std::string mode =
          Arena::GetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto").c_str();
      if (mode != "Off") {
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto", "Off");
        log_warn("auto exposure did not converge within " +
                 std::to_string(static_cast<int>(exposure_auto_lock_after_s_)) +
                 " s (ExposureAuto was " + mode +
                 "); locked at current exposure to keep the trigger rate");
      }
    } catch (GenICam::GenericException& e) {
      log_warn(std::string("could not check/lock auto exposure: ") + e.what());
    }
  }
  if (m_status_ticks_ == 5 || m_status_ticks_ == 60) {
    log_info("exposure after " + std::to_string(m_status_ticks_) + " s:");
    log_exposure_state_();
  }
  if (!ptp_status_log_) return;
  std::string status;
  try {
    status = Arena::GetNodeValue<GenICam::gcstring>(m_pDevice->GetNodeMap(),
                                                    "PtpStatus")
                 .c_str();
  } catch (GenICam::GenericException&) {
    status = "unreadable";
  }
  auto now = std::chrono::steady_clock::now();
  if (status != m_ptp_last_status_) {
    std::string msg = "PTP status: " +
                      (m_ptp_last_status_.empty() ? std::string("(start)")
                                                  : m_ptp_last_status_) +
                      " -> " + status;
    if (!m_ptp_last_status_.empty()) {
      auto held = std::chrono::duration_cast<std::chrono::seconds>(
                      now - m_ptp_status_since_).count();
      msg += " (after " + std::to_string(held) + " s)";
    }
    if (status == "Slave") log_info(msg); else log_warn(msg);
    m_ptp_last_status_ = status;
    m_ptp_status_since_ = now;
    m_ptp_last_warn_ = now;
  } else if (status != "Slave" &&
             now - m_ptp_last_warn_ > std::chrono::seconds(10)) {
    auto held = std::chrono::duration_cast<std::chrono::seconds>(
                    now - m_ptp_status_since_).count();
    log_warn("PTP NOT SYNCED: still " + status + " for " +
             std::to_string(held) + " s");
    m_ptp_last_warn_ = now;
  }

  // Track how long PTP has been un-synced (across intermediate states).
  if (status == "Slave") {
    m_ptp_unsynced_ = false;
  } else if (!m_ptp_unsynced_) {
    m_ptp_unsynced_ = true;
    m_ptp_unsynced_since_ = now;
  }

  // Experimental: restart PTP on a camera stuck un-synced.
  if (ptp_restart_after_s_ > 0.0 && m_ptp_unsynced_ && status != "unreadable" &&
      m_ptp_restarts_ < 3 &&
      now - m_ptp_unsynced_since_ >
          std::chrono::duration<double>(ptp_restart_after_s_)) {
    ++m_ptp_restarts_;
    log_warn("PTP RESTART " + std::to_string(m_ptp_restarts_) + "/3: " +
             status + " for " +
             std::to_string(static_cast<int>(ptp_restart_after_s_)) +
             "+ s; turning PTP off and on");
    try {
      auto nodemap = m_pDevice->GetNodeMap();
      Arena::SetNodeValue<bool>(nodemap, "PtpEnable", false);
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      Arena::SetNodeValue<bool>(nodemap, "PtpSlaveOnly", true);
      Arena::SetNodeValue<bool>(nodemap, "PtpEnable", true);
      m_ptp_locked_ = false;  // master: re-check lock before firing again
    } catch (GenICam::GenericException& e) {
      log_warn(std::string("PTP restart failed: ") + e.what());
    }
    m_ptp_unsynced_since_ = now;  // give the restart a full window
  }
}

void ArenaCameraNode::set_nodes_ptp_()
{
  auto nodemap = m_pDevice->GetNodeMap();
  // Slave-only BEFORE enabling PTP, so the camera never runs PTP as a possible
  // master (even briefly) and only ever follows the RTK grandmaster. If this
  // model only allows PtpSlaveOnly while PTP is enabled, fall back to the old
  // order (enable, then slave-only).
  try {
    Arena::SetNodeValue<bool>(nodemap, "PtpSlaveOnly", true);
    Arena::SetNodeValue<bool>(nodemap, "PtpEnable", true);
    log_info("\tPTP: slave-only set before enable");
  } catch (GenICam::GenericException& e) {
    log_warn(std::string("\tPTP: could not set slave-only before enable (") +
             e.what() + "); using enable-then-slave-only");
    Arena::SetNodeValue<bool>(nodemap, "PtpEnable", true);
    Arena::SetNodeValue<bool>(nodemap, "PtpSlaveOnly", true);
  }
  // The PTP domain must match the grandmaster (OXTS RTK) and the switch.
  // Default (0) leaves the camera at its default assumption, so the original
  // behavior is unchanged. A non-zero value is attempted in a try/catch since
  // not every LUCID model exposes a writable domain node.
  if (ptp_domain_ != 0) {
    try {
      // [verify] node name on the vehicle's Arena SDK; many LUCID models
      // assume domain 0 and may not expose a writable PTP domain node.
      Arena::SetNodeValue<int64_t>(nodemap, "PtpDomainNumber", ptp_domain_);
      log_info(std::string("\tPTP domain set to ") +
               std::to_string(ptp_domain_));
    } catch (GenICam::GenericException& e) {
      log_warn(
          std::string(
              "\tcould not set PTP domain (camera may not expose a writable "
              "domain node); ensure RTK/switch/cameras all use the same PTP "
              "domain. ") +
          e.what());
    }
  }
  log_info("\tPTP enabled (slave-only mode)");
}

void ArenaCameraNode::set_nodes_frame_rate_()
{
  auto nodemap = m_pDevice->GetNodeMap();
  Arena::SetNodeValue<bool>(nodemap, "AcquisitionFrameRateEnable", true);
  Arena::SetNodeValue<double>(nodemap, "AcquisitionFrameRate", frame_rate_);
  log_info(std::string("\tAcquisitionFrameRate set to ") + std::to_string(frame_rate_));
}

void ArenaCameraNode::set_nodes_transmission_delay_()
{
  // GigE Vision stream-channel transmission shaping. Staggering gev_scftd
  // per-camera spreads when each camera transmits its already-captured frame so
  // the six synchronized frames do not all arrive at the host at the same
  // instant (which overflows the receive buffers at high rates). This shapes
  // TRANSMISSION only: exposure/capture stays driven by the shared trigger, so
  // the PTP capture timestamp (header.stamp) and cross-camera sync are
  // unchanged. Defaults of 0 leave the camera at its normal behavior.
  //
  // [verify] GevSCPD / GevSCFTD node names, nodemap, and units on the vehicle
  // SDK (LUCID Arena typically exposes these on the device nodemap; units are
  // commonly nanoseconds). Guarded so a missing/read-only node is non-fatal.
  auto nodemap = m_pDevice->GetNodeMap();
  if (gev_scpd_ > 0) {
    try {
      Arena::SetNodeValue<int64_t>(nodemap, "GevSCPD", gev_scpd_);
      log_info(std::string("\tGevSCPD (packet delay) set to ") +
               std::to_string(gev_scpd_));
    } catch (GenICam::GenericException& e) {
      log_warn(std::string("\tcould not set GevSCPD: ") + e.what());
    }
  }
  if (gev_scftd_ > 0) {
    try {
      Arena::SetNodeValue<int64_t>(nodemap, "GevSCFTD", gev_scftd_);
      log_info(std::string("\tGevSCFTD (frame transmission delay) set to ") +
               std::to_string(gev_scftd_));
    } catch (GenICam::GenericException& e) {
      log_warn(std::string("\tcould not set GevSCFTD: ") + e.what());
    }
  }
}

void ArenaCameraNode::set_nodes_mtu_()
{
  if (mtu_ <= 0) {
    return;  // keep the auto-negotiated packet size
  }
  auto nodemap = m_pDevice->GetNodeMap();
  try {
    Arena::SetNodeValue<int64_t>(nodemap, "GevSCPSPacketSize", mtu_);
    log_info(std::string("\tGevSCPSPacketSize (MTU) set to ") + std::to_string(mtu_));
  } catch (GenICam::GenericException& e) {
    log_warn(std::string("\tcould not set GevSCPSPacketSize: ") + e.what());
  }
}

void ArenaCameraNode::set_nodes_white_balance_()
{
  if (!white_balance_passed_) {
    return;  // camera default white balance
  }
  auto nodemap = m_pDevice->GetNodeMap();

  // BalanceWhiteEnable is the master toggle. Mono cameras may not expose it.
  try {
    Arena::SetNodeValue<bool>(nodemap, "BalanceWhiteEnable", white_balance_enable_);
    log_info(std::string("\tBalanceWhiteEnable set to ") +
             (white_balance_enable_ ? "true" : "false"));
  } catch (GenICam::GenericException& e) {
    log_warn(std::string("\tcould not set BalanceWhiteEnable: ") + e.what());
  }

  // BalanceWhiteAuto only takes effect when white balance is enabled.
  if (white_balance_enable_) {
    try {
      Arena::SetNodeValue<GenICam::gcstring>(nodemap, "BalanceWhiteAuto",
                                             white_balance_auto_.c_str());
      log_info(std::string("\tBalanceWhiteAuto set to ") + white_balance_auto_);
    } catch (GenICam::GenericException& e) {
      log_warn(std::string("\tcould not set BalanceWhiteAuto: ") + e.what());
    }
  }
}

// just for debugging
void ArenaCameraNode::set_nodes_test_pattern_image_()
{
  auto nodemap = m_pDevice->GetNodeMap();
  Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TestPattern", "Pattern3");
}
