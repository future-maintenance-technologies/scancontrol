#include "micro_epsilon_scancontrol_driver/driver.h"

#include <rcpputils/join.hpp>
#include <bitset>
#include <chrono>
#include <thread>

namespace scancontrol_driver
{
ScanControlDriver::ScanControlDriver(const rclcpp::NodeOptions& options)
  : Node("scancontrol_driver", options)
{
  /*
      Extract the relevant parameters.
  */

  // Device settings
  this->declare_parameter<int>("resolution", 0);

  // Multiple device parameters
  this->declare_parameter<std::string>("serial", std::string(""));
  this->get_parameter_or("serial", config_.serial, std::string(""));
  this->declare_parameter<std::string>("frame_id", std::string(DEFAULT_FRAME_ID));
  this->get_parameter_or("frame_id", config_.frame_id, std::string(DEFAULT_FRAME_ID));
  this->declare_parameter<std::string>("topic_name", std::string(DEFAULT_TOPIC_NAME));
  this->get_parameter_or("topic_name", config_.topic_name, std::string(DEFAULT_TOPIC_NAME));

  // TODO: Are these parameters needed?
  this->declare_parameter<int>("partial_profile_start_point", 0);
  this->get_parameter_or("partial_profile_start_point", config_.pp_start_point, 0);
  this->declare_parameter<int>("partial_profile_start_point_data", 0);
  this->get_parameter_or("partial_profile_start_point_data", config_.pp_start_point_data, 0);
  this->declare_parameter<int>("partial_profile_point_count", -1);
  this->get_parameter_or("partial_profile_point_count", config_.pp_point_count, -1);
  this->declare_parameter<int>("partial_profile_data_width", 8);
  this->get_parameter_or("partial_profile_data_width", config_.pp_point_data_width, 8);

  // Stamping: profiles are stamped at mid-exposure, mapped from the sensor clock onto the host clock as
  // the smallest host - shutter-close offset seen over sensor_clock_window seconds; latency_offset (s) is
  // then subtracted to remove the minimum readout and delivery delay that offset still contains.
  this->declare_parameter<double>("sensor_clock_window", 5.0);
  const double sensor_clock_window = this->get_parameter("sensor_clock_window").as_double();
  if (sensor_clock_window <= 0.0 || sensor_clock_window >= 60.0)
  {
    throw std::invalid_argument("sensor_clock_window must be in (0, 60) s: the sensor clock wraps every 128 s");
  }
  sensor_clock_ = std::make_unique<SensorClock>(static_cast<int64_t>(sensor_clock_window * 1e9));
  this->declare_parameter<double>("latency_offset", 0.0);
  latency_offset_ns_ = static_cast<int64_t>(this->get_parameter("latency_offset").as_double() * 1e9);

  this->declare_parameter<double>("device_search_timeout", 5.0);
  double device_search_timeout;
  this->get_parameter_or("device_search_timeout", device_search_timeout, 5.0);




  // Create driver interface object:
  device_interface_ptr = std::make_unique<CInterfaceLLT>();

  /*
      Search for available scanCONTROL interfaces
          Retries for up to 'device_search_timeout' seconds (default 30 s) before
          giving up and killing the node. This allows other nodes to start normally
          when one specific device is temporarily unavailable.

          The code only supports a maximum of MAX_DEVICE_INTERFACE_COUNT devices. If
          more are connected the devices found after that limit are not considered. This
          is a limitation of the API. If the limit is insufficient, redefine
          MAX_DEVICE_INTERFACE_COUNT to accommodate the additional devices.
  */
  gint8 selected_interface = -1;
  gint32 interface_count = 0;
  std::vector<char*> available_interfaces(MAX_DEVICE_INTERFACE_COUNT);
  {
    const auto search_start = std::chrono::steady_clock::now();

    while (selected_interface == -1)
    {
      interface_count = 0;
      available_interfaces.assign(MAX_DEVICE_INTERFACE_COUNT, nullptr);

      if (auto return_code =
              device_interface_ptr->GetDeviceInterfaces(&available_interfaces[0], MAX_DEVICE_INTERFACE_COUNT);
          return_code == ERROR_GETDEVINTERFACE_REQUEST_COUNT)
      {
        RCLCPP_WARN_STREAM(this->get_logger(),
                           "There are more than " << MAX_DEVICE_INTERFACE_COUNT << " scanCONTROL sensors connected.");
        interface_count = MAX_DEVICE_INTERFACE_COUNT;
      }
      else if (return_code < 0)
      {
        RCLCPP_WARN_STREAM(this->get_logger(),
                           "An error occured while searching for connected scanCONTROL devices. Code: " << return_code);
        interface_count = 0;
      }
      else
      {
        interface_count = return_code;
      }

      if (interface_count == 0)
      {
        RCLCPP_WARN(this->get_logger(), "No scanCONTROL devices found, retrying...");
      }
      else if (config_.serial.empty())
      {
        // No serial specified – select the first available device.
        selected_interface = 0;
        RCLCPP_INFO_STREAM(this->get_logger(),
                           "No 'serial' set, selecting first interface: " << available_interfaces[0]);
      }
      else
      {
        // Search for the device matching the configured serial.
        RCLCPP_INFO_STREAM(this->get_logger(),
                           "Searching for serial " << config_.serial << " among " << interface_count
                                                   << " connected device(s).");
        for (int i = 0; i < interface_count; i++)
        {
          std::string interface(available_interfaces[i]);
          if (interface.find(config_.serial) != std::string::npos)
          {
            RCLCPP_INFO_STREAM(this->get_logger(), "Interface found: " << interface);
            selected_interface = i;
            break;
          }
        }
        if (selected_interface == -1)
        {
          RCLCPP_WARN_STREAM(this->get_logger(),
                             "Serial " << config_.serial << " not found among " << interface_count
                                       << " connected device(s). Retrying...");
        }
      }

      if (selected_interface == -1)
      {
        const double elapsed_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - search_start).count();
        if (elapsed_s >= device_search_timeout)
        {
          RCLCPP_FATAL_STREAM(this->get_logger(),
                              "Could not find scanCONTROL device with serial '" << config_.serial << "' after "
                                                                                 << device_search_timeout
                                                                                 << " s. Shutting down node.");
          goto stop_initialization;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    }
  }

  /*
      Set the selected device to the driver interface class and catch possible errors
  */
  config_.interface = std::string(available_interfaces[selected_interface]);
  config_.serial = std::string(config_.interface.end() - 9, config_.interface.end());
  if (auto return_code = device_interface_ptr->SetDeviceInterface(available_interfaces[selected_interface]);
      return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_FATAL_STREAM(this->get_logger(), "Error while setting device ID! Code: " << return_code);
    goto stop_initialization;
  }

  /*
      Connect to scanCONTROL device
          Retries for up to 'device_search_timeout' seconds to handle race conditions
          when multiple nodes connect simultaneously (error -1005: already connected).
  */
  {
    const auto connect_start = std::chrono::steady_clock::now();
    bool connected = false;
    while (!connected)
    {
      if (auto return_code = device_interface_ptr->Connect(); return_code >= GENERAL_FUNCTION_OK)
      {
        connected = true;
      }
      else
      {
        const double elapsed_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - connect_start).count();
        if (elapsed_s >= device_search_timeout)
        {
          RCLCPP_FATAL_STREAM(this->get_logger(),
                              "Error while connecting to device '" << config_.serial << "' after "
                                                                   << device_search_timeout
                                                                   << " s. Code: " << return_code);
          goto stop_initialization;
        }
        RCLCPP_WARN_STREAM(this->get_logger(),
                           "Could not connect to device '" << config_.serial << "' (code: " << return_code
                                                           << "), retrying...");
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    }
  }

  /*
      Identify device type and store information on type and serial
  */
  if (auto return_code = device_interface_ptr->GetLLTType(&device_type); return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_FATAL_STREAM(this->get_logger(), "Error while retrieving device type! Code: " << return_code);
    goto stop_initialization;
  }
  if (device_type >= scanCONTROL27xx_25 && device_type <= scanCONTROL27xx_xxx)
  {
    RCLCPP_INFO_STREAM(this->get_logger(),
                       "The scanCONTROL is a scanCONTROL27xx, with serial number " << config_.serial << ".");
    config_.model = std::string("scanCONTROL27xx");
  }
  else if (device_type >= scanCONTROL26xx_25 && device_type <= scanCONTROL26xx_xxx)
  {
    RCLCPP_INFO_STREAM(this->get_logger(),
                       "The scanCONTROL is a scanCONTROL26xx, with serial number " << config_.serial << ".");
    config_.model = std::string("scanCONTROL26xx");
  }
  else if (device_type >= scanCONTROL29xx_25 && device_type <= scanCONTROL29xx_xxx)
  {
    RCLCPP_INFO_STREAM(this->get_logger(),
                       "The scanCONTROL is a scanCONTROL29xx, with serial number " << config_.serial << ".");
    config_.model = std::string("scanCONTROL29xx");
  }
  else if (device_type >= scanCONTROL30xx_25 && device_type <= scanCONTROL30xx_xxx)
  {
    RCLCPP_INFO_STREAM(this->get_logger(),
                       "The scanCONTROL is a scanCONTROL30xx, with serial number " << config_.serial << ".");
    config_.model = std::string("scanCONTROL30xx");
  }
  else if (device_type >= scanCONTROL25xx_25 && device_type <= scanCONTROL25xx_xxx)
  {
    RCLCPP_INFO_STREAM(this->get_logger(),
                       "The scanCONTROL is a scanCONTROL25xx, with serial number " << config_.serial << ".");
    config_.model = std::string("scanCONTROL25xx");
  }
  else
  {
    RCLCPP_FATAL(this->get_logger(),
                 "The scanCONTROL device is a undefined type.\nPlease contact Micro-Epsilon for a newer SDK or update "
                 "the driver.");
    goto stop_initialization;
  }

  /*
      Initialize the sensor resolution.
  */
  InitResolution();

  /*
      Prepare the partial profile
  */
  if (auto return_code = SetPartialProfile(); return_code < GENERAL_FUNCTION_OK)
  {
    goto stop_initialization;
  }

  /*
      Register callback functions
          RegisterBufferCallback > NewProfile: Triggered when the sensor has a new profile available in the buffer.
          RegisterControlLostCallback > ControlLostCallback: Triggered when control of the device is lost.
  */
  if (auto return_code = device_interface_ptr->RegisterBufferCallback((gpointer)&NewProfileCallback, this);
      return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_FATAL_STREAM(this->get_logger(), "Error while registering buffer callback. Code: " << return_code);
    goto stop_initialization;
  }
  if (auto return_code = device_interface_ptr->RegisterControlLostCallback((gpointer)&ControlLostCallback, this);
      return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_FATAL_STREAM(this->get_logger(), "Error while registering control lost callback. Code: " << return_code);
    goto stop_initialization;
  }

  /*
      Initialization finished and successfully connected to scanCONTROL device.
  */
  initialized_ = true;

// goto location when initialization fails
stop_initialization:
  if (!initialized_)
  {
    throw std::runtime_error("ScanControlDriver: Initialization failed.");
  }

  // Advertise topic
  publisher = this->create_publisher<sensor_msgs::msg::PointCloud2>(config_.topic_name, 10);
  timing_publisher =
      this->create_publisher<micro_epsilon_scancontrol_msgs::msg::ProfileTiming>(config_.topic_name + "_timing", 10);

  using std::placeholders::_1;
  using std::placeholders::_2;

  // Advertise services
  get_feature_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::GetFeature>(
      "~/get_feature", std::bind(&ScanControlDriver::ServiceGetFeature, this, _1, _2));
  set_feature_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::SetFeature>(
      "~/set_feature", std::bind(&ScanControlDriver::ServiceSetFeature, this, _1, _2));
  get_resolution_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::GetResolution>(
      "~/get_resolution", std::bind(&ScanControlDriver::ServiceGetResolution, this, _1, _2));
  set_resolution_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::SetResolution>(
      "~/set_resolution", std::bind(&ScanControlDriver::ServiceSetResolution, this, _1, _2));
  get_available_resolutions_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::GetAvailableResolutions>(
      "~/get_available_resolutions", std::bind(&ScanControlDriver::ServiceGetAvailableResolutions, this, _1, _2));
  invert_z_srv = this->create_service<std_srvs::srv::SetBool>(
      "~/invert_z", std::bind(&ScanControlDriver::ServiceInvertZ, this, _1, _2));
  invert_x_srv = this->create_service<std_srvs::srv::SetBool>(
      "~/invert_x", std::bind(&ScanControlDriver::ServiceInvertX, this, _1, _2));
  set_exposure_duration_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::SetDuration>(
      "~/set_exposure_duration", std::bind(&ScanControlDriver::ServiceSetExposureDuration, this, _1, _2));
  get_exposure_duration_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::GetDuration>(
      "~/get_exposure_duration", std::bind(&ScanControlDriver::ServiceGetExposureDuration, this, _1, _2));
  set_idle_duration_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::SetDuration>(
      "~/set_idle_duration", std::bind(&ScanControlDriver::ServiceSetIdleDuration, this, _1, _2));
  get_idle_duration_srv = this->create_service<micro_epsilon_scancontrol_msgs::srv::GetDuration>(
      "~/get_idle_duration", std::bind(&ScanControlDriver::ServiceGetIdleDuration, this, _1, _2));
  toggle_laser_srv = this->create_service<std_srvs::srv::SetBool>(
      "~/toggle_laser", std::bind(&ScanControlDriver::ServiceToggleLaserPower, this, _1, _2));

  // Declare and get the trigger_mode parameter
  this->declare_parameter<std::string>("trigger_mode", "internal");
  auto trigger_mode = this->get_parameter("trigger_mode").as_string();

  uint32_t temp_value;

  // Declare and get the divider parameter
  this->declare_parameter<int>("divider", 4095);
  auto divider = this->get_parameter("divider").as_int();

  if (trigger_mode == "internal") {
    // Internal trigger mode
    GetFeature(feature2id["FEATURE_FUNCTION_TRIGGER"], &temp_value);
    temp_value &= ~0x03000000;
    SetFeature(feature2id["FEATURE_FUNCTION_TRIGGER"], temp_value);
  } else if (trigger_mode == "external") {
    // External trigger mode
    GetFeature(feature2id["FEATURE_FUNCTION_TRIGGER"], &temp_value);
    temp_value &= ~0x00000FFF;
    temp_value &= ~0x0000F000;
    temp_value &= ~0x03000000;
    temp_value &= ~(7 << 21);
    temp_value |= (divider & 0xFFF); // set the divider
    temp_value |= (3 << 16);
    temp_value |= (1 << 21);
    temp_value |= (1 << 24);
    temp_value &= (0 << 25);
    SetFeature(feature2id["FEATURE_FUNCTION_TRIGGER"], temp_value);

    // Set encoder divider on
    GetFeature(feature2id["FEATURE_FUNCTION_MAINTENANCEFUNCTIONS"], &temp_value);
    temp_value &= ~(1 << 3);
    temp_value |= (1 << 3);
    SetFeature(feature2id["FEATURE_FUNCTION_MAINTENANCEFUNCTIONS"], temp_value);

    // Set digital IO
    GetFeature(feature2id["FEATURE_FUNCTION_RS422_INTERFACE_FUNCTION"], &temp_value);
    temp_value &= ~(1 << 9);
    temp_value &= ~(0xF << 4);
    temp_value |= (1 << 4);
    temp_value |= (1 << 10);
    temp_value |= (1 << 11);
    temp_value |= (1 << 8);
    SetFeature(feature2id["FEATURE_FUNCTION_RS422_INTERFACE_FUNCTION"], temp_value);
  } else {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Invalid trigger_mode parameter: " << trigger_mode);
  }

  // Apply exposure time and profile frequency if configured.
  // idle_time = (1e6 / profile_frequency_hz) - exposure_time_us
  // Both must be set to derive idle time; exposure_time_us alone is also valid.
  this->declare_parameter<int>("exposure_time_us", 0);
  this->declare_parameter<double>("profile_frequency_hz", 0.0);
  int exposure_time_us = this->get_parameter("exposure_time_us").as_int();
  double profile_frequency_hz = this->get_parameter("profile_frequency_hz").as_double();

  if (exposure_time_us > 0) {
    if (SetDuration(FEATURE_FUNCTION_EXPOSURE_TIME, static_cast<unsigned int>(exposure_time_us)) < GENERAL_FUNCTION_OK) {
      RCLCPP_WARN_STREAM(this->get_logger(), "Failed to set exposure_time_us=" << exposure_time_us);
    } else {
      RCLCPP_INFO_STREAM(this->get_logger(), "Exposure time set to " << exposure_time_us << " µs");
    }

    if (profile_frequency_hz > 0.0) {
      int period_us = static_cast<int>(1e6 / profile_frequency_hz);
      int idle_time_us = period_us - exposure_time_us;
      if (idle_time_us < 1) {
        RCLCPP_WARN_STREAM(this->get_logger(),
                           "Computed idle_time_us=" << idle_time_us << " is < 1 µs for frequency="
                           << profile_frequency_hz << " Hz and exposure=" << exposure_time_us
                           << " µs. Clamping to 1 µs.");
        idle_time_us = 1;
      }
      if (SetDuration(FEATURE_FUNCTION_IDLE_TIME, static_cast<unsigned int>(idle_time_us)) < GENERAL_FUNCTION_OK) {
        RCLCPP_WARN_STREAM(this->get_logger(), "Failed to set idle_time_us=" << idle_time_us);
      } else {
        RCLCPP_INFO_STREAM(this->get_logger(), "Idle time set to " << idle_time_us << " µs ("
                           << profile_frequency_hz << " Hz profile rate)");
      }
    }
  } else if (profile_frequency_hz > 0.0) {
    RCLCPP_WARN(this->get_logger(),
                "profile_frequency_hz is set but exposure_time_us is not — cannot compute idle time. "
                "Set exposure_time_us to enable frequency control.");
  }
}
/**
 * @brief Initializes and applies the scanCONTROL device resolution.
 *
 * This function reads the "resolution" parameter from the node, validates it,
 * retrieves the list of supported resolutions from the device, and selects an
 * appropriate resolution to apply.
 *
 * Resolution selection logic:
 *  - If the parameter is negative, an error is logged.
 *  - If the device resolutions cannot be retrieved, a std::runtime_error is thrown.
 *  - If the parameter is greater than zero, it is checked against the list of
 *    supported resolutions.
 *  - If the parameter is zero or not supported, the first available resolution
 *    from the device is selected as a fallback.
 *
 * Once a valid resolution is determined, the function attempts to apply it using
 * SetResolution(). If this operation fails, a std::runtime_error is thrown.
 *
 * Logging:
 *  - Logs the requested resolution (if > 0).
 *  - Logs available resolutions when the requested one is unsupported.
 *  - Logs the final selected resolution before applying it.
 *
 * @throws std::runtime_error if resolution retrieval or resolution application fails.
 */
void ScanControlDriver::InitResolution()
{
  auto resolution = this->get_parameter("resolution").as_int();
  if (resolution < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(),
                        "Parameter 'resolution' must be non-negative, got " << std::to_string(resolution));
  }

  auto result = GetResolutions();
  if (!result)
  {
    throw std::runtime_error("Unable to retrieve available resolutions from the scanCONTROL device. Error code: " +
                             std::to_string(result.error()));
  }

  const auto& resolutions = *result;
  if (resolution > 0)
  {
    RCLCPP_DEBUG_STREAM(this->get_logger(), "Requested resolution: " << std::to_string(resolution));
  }

  const bool supported = std::find(resolutions.begin(), resolutions.end(), resolution) != resolutions.end();

  if (!supported)
  {
    RCLCPP_DEBUG_STREAM(this->get_logger(), "Available resolutions: " << rcpputils::join(resolutions, ", ") << ".");
  }

  if (resolution == 0 || !supported)
  {
    resolution = resolutions.front();
  }
  RCLCPP_DEBUG_STREAM(this->get_logger(), "Selected Resolution: " + std::to_string(resolution));

  if (auto result = SetResolution(resolution); !result)
  {
    throw std::runtime_error("Unable to set resolution. Error code: " + std::to_string(result.error()));
  }

  this->set_parameter(rclcpp::Parameter("resolution", resolution));
}

int ScanControlDriver::SetPartialProfile()
{
  auto resolution = this->get_parameter("resolution").as_int();

  // Set profile configuration to partial profile
  if (auto return_code = device_interface_ptr->SetProfileConfig(PARTIAL_PROFILE); return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(),
                       "Error while setting profile config to PARTIAL_PROFILE. Code: " << return_code);
    return GENERAL_FUNCTION_FAILED;
  }

  // Create partial profile object and send to device
  t_partial_profile_.nStartPoint = config_.pp_start_point;
  t_partial_profile_.nStartPointData = config_.pp_start_point_data;
  t_partial_profile_.nPointDataWidth = config_.pp_point_data_width;
  t_partial_profile_.nPointCount =
      (config_.pp_point_count == -1 || config_.pp_point_count > resolution) ? resolution : config_.pp_point_count;

  // Send partial profile settings to device
  if (auto return_code = device_interface_ptr->SetPartialProfile(&t_partial_profile_);
      return_code < GENERAL_FUNCTION_OK)
  {
    // Restore nPointCount to old value
    t_partial_profile_.nPointCount =
        (config_.pp_point_count == -1 || config_.pp_point_count > resolution) ? resolution : config_.pp_point_count;

    // Send warning and return failed
    RCLCPP_WARN_STREAM(this->get_logger(), "Error while setting partial profile settings. Code: " << return_code);
    return GENERAL_FUNCTION_FAILED;
  }

  // Resize buffers - values contain less than the point count, due to the timestamp data
  profile_buffer.resize(t_partial_profile_.nPointCount * t_partial_profile_.nPointDataWidth);
  lost_values = (16 + t_partial_profile_.nPointDataWidth - 1) / t_partial_profile_.nPointDataWidth;
  value_x.resize(t_partial_profile_.nPointCount);
  value_z.resize(t_partial_profile_.nPointCount);
  maximum_intensity.resize(t_partial_profile_.nPointCount);
  threshold.resize(t_partial_profile_.nPointCount);
  RCLCPP_INFO_STREAM(this->get_logger(), "Profile is losing " << std::to_string(lost_values)
                                                              << " values due to timestamp of 16 byte at the end of "
                                                                 "the profile.");

  // Prepare new point cloud message
  point_cloud_msg.reset(new point_cloud_t);
  point_cloud_msg->header.frame_id = config_.frame_id;
  point_cloud_msg->height = 1;
  point_cloud_msg->width = resolution;
  for (int i = 0; i < resolution; i++)
  {
    pcl::PointXYZI point(1.0);
    point_cloud_msg->points.push_back(point);
  }

  return GENERAL_FUNCTION_OK;
}

/* Start the transfer of new profiles */
int ScanControlDriver::StartProfileTransfer()
{
  if (auto return_code = device_interface_ptr->TransferProfiles(NORMAL_TRANSFER, true);
      return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Error while starting profile transfer! Code: " << return_code);
    return return_code;
  }
  transfer_active_ = true;
  return GENERAL_FUNCTION_OK;
}

/* Stop the transfer of new profiles */
int ScanControlDriver::StopProfileTransfer()
{
  if (auto return_code = device_interface_ptr->TransferProfiles(NORMAL_TRANSFER, false);
      return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Error while stopping profile transfer. Code: " << return_code);
    return return_code;
  }
  transfer_active_ = false;
  return GENERAL_FUNCTION_OK;
}

/* Process raw profile data and create the point cloud message */
int ScanControlDriver::Profile2PointCloud()
{
  auto resolution = this->get_parameter("resolution").as_int();
  int ret_code = device_interface_ptr->ConvertPartProfile2Values(
      &profile_buffer[0], profile_buffer.size(), &t_partial_profile_, device_type, 0, NULL, &maximum_intensity[0],
      &threshold[0], &value_x[0], &value_z[0], NULL, NULL);
  for (int i = 0; i < resolution; i++)
  {
    point_cloud_msg->points[i].x = value_x[i] / 1000;

    // Fill in NaN if the scanner is to close or far away (sensor returns ~32.232) and for the final few points which
    // are overwritten by the timestamp data
    if ((value_z[i] < 32.5) || (i >= resolution - lost_values))
    {
      point_cloud_msg->points[i].z = std::numeric_limits<double>::infinity();
    }
    else
    {
      point_cloud_msg->points[i].z = value_z[i] / 1000;
      point_cloud_msg->points[i].intensity = maximum_intensity[i];
    }
  }
  return GENERAL_FUNCTION_OK;
}

/* Process and publish profile */
int ScanControlDriver::ProcessAndPublishProfile(const void* data, size_t data_size)
{
  const rclcpp::Time received = this->get_clock()->now();

  // Copy sensor data to local buffer
  if (data != NULL && data_size == profile_buffer.size())
  {
    memcpy(&profile_buffer[0], data, data_size);
  }

  // The sensor's own timing sits in the last 16 bytes of the profile: profile_number skips show lost
  // profiles, and the shutter times give the capture time on the sensor clock.
  micro_epsilon_scancontrol_msgs::msg::ProfileTiming timing;
  CInterfaceLLT::Timestamp2TimeAndCount(&profile_buffer[profile_buffer.size() - 16], &timing.shutter_opened,
                                        &timing.shutter_closed, &timing.profile_number,
                                        &timing.enc_times2_or_digin);
  timing.received = received;

  // Timestamp: mid-exposure, on the host clock. The clock is matched on shutter close, because the delay
  // after it (readout, processing, transfer) does not depend on exposure, then stepped back half the exposure.
  const double exposure_s = SensorClock::Wrap(timing.shutter_closed - timing.shutter_opened);
  const rclcpp::Time stamp(sensor_clock_->ToHost(timing.shutter_closed, received.nanoseconds()) -
                               std::llround(exposure_s / 2 * 1e9) - latency_offset_ns_,
                           received.get_clock_type());
  pcl_conversions::toPCL(stamp, point_cloud_msg->header.stamp);

  // Process buffer and publish point cloud
  ScanControlDriver::Profile2PointCloud();
  // TODO: Is their a better way as long as pcl_ros is not ported to ROS2
  sensor_msgs::msg::PointCloud2 output_msg;
  pcl::toROSMsg<pcl::PointXYZI>(*point_cloud_msg, output_msg);

  publisher->publish(output_msg);

  timing.header = output_msg.header;
  timing_publisher->publish(timing);

  return GENERAL_FUNCTION_OK;
}

/* Retrieve the current value of a setting/feature. Consult the scanCONTROL API documentation for a list of available
 * features */
int ScanControlDriver::GetFeature(unsigned int setting_id, unsigned int* value)
{
  if (auto return_code = device_interface_ptr->GetFeature(setting_id, value); return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Setting could not be retrieved. Code: " << return_code);
    return return_code;
  }
  return GENERAL_FUNCTION_OK;
}

/*
    Attempt to set the a setting/feature to the requested value.
        The function temporarily halts the transfer of new profiles if the setting can cause the profiles to be
   corrupted.
*/
int ScanControlDriver::SetFeature(unsigned int setting_id, unsigned int value)
{
  if ((std::find(features_with_corruption_risk.begin(), features_with_corruption_risk.end(), setting_id) !=
       features_with_corruption_risk.end()) &&
      transfer_active_)
  {
    RCLCPP_INFO(this->get_logger(), "Risk of profile corruption, temporarily stopping profile transfer.");
    if (auto return_code = ScanControlDriver::StopProfileTransfer(); return_code < GENERAL_FUNCTION_OK)
    {
      RCLCPP_WARN_STREAM(this->get_logger(), "Profile transfer could not be stopped. Code: " << return_code);
      return -1;
    }
    if (auto return_code = device_interface_ptr->SetFeature(setting_id, value); return_code < GENERAL_FUNCTION_OK)
    {
      RCLCPP_WARN_STREAM(this->get_logger(), "Feature could not be set. Code: " << return_code);
      return return_code;
    }
    if (auto return_code = ScanControlDriver::StartProfileTransfer(); return_code < GENERAL_FUNCTION_OK)
    {
      RCLCPP_WARN_STREAM(this->get_logger(),
                         "Profile transfer could not be restarted after changing feature. Code: " << return_code);
      return -1;
    }
    return GENERAL_FUNCTION_OK;
  }
  if (auto return_code = device_interface_ptr->SetFeature(setting_id, value); return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Feature could not be set. Code: " << return_code);
    return return_code;
  }
  return GENERAL_FUNCTION_OK;
}

/**
 * @brief Retrieves the list of supported resolutions from the scanCONTROL device.
 *
 * This function queries the underlying device interface for all available
 * resolutions and returns them in a vector. On success, the returned
 * tl::expected contains a vector whose size corresponds to the number of
 * resolutions reported by the device. The vector is resized accordingly.
 *
 * If the device reports an error (i.e., a return code less than
 * GENERAL_FUNCTION_OK), the function returns std::unexpected containing the
 * device's error code. No exceptions are thrown.
 *
 * @return tl::expected<std::vector<unsigned int>, int>
 *         - On success: a vector of available resolutions.
 *         - On failure: tl::unexpected with the device error code.
 */
tl::expected<std::vector<unsigned int>, int> ScanControlDriver::GetResolutions()
{
  std::vector<unsigned int> resolutions(MAX_RESOLUTION_COUNT);

  const auto rc = device_interface_ptr->GetResolutions(resolutions.data(), MAX_RESOLUTION_COUNT);
  if (rc < GENERAL_FUNCTION_OK)
    return tl::unexpected<int>(rc);

  resolutions.resize(static_cast<std::size_t>(rc));
  return resolutions;
}

/**
 * @brief Set the resolution of the laser line sensor measurement.
 *
 * Calls the underlying device interface to set the requested resolution.
 * If the operation fails (i.e., the return code is less than GENERAL_FUNCTION_OK),
 * the error code is returned as an unexpected value.
 *
 * @param resolution  The desired resolution to configure on the device.
 *
 * @return tl::expected<void, int>
 *         - Success: an empty expected (no value).
 *         - Failure: tl::unexpected containing the device error code.
 */
tl::expected<void, int> ScanControlDriver::SetResolution(int resolution)
{
  const auto rc = device_interface_ptr->SetResolution(resolution);
  if (rc < GENERAL_FUNCTION_OK)
    return tl::unexpected<int>(rc);

  return {};
}

/* Wrapper of the SetFeature call for use by the ServiceSetFeature service */
void ScanControlDriver::ServiceSetFeature(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetFeature::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetFeature::Response> response)
{
  response->return_code = ScanControlDriver::SetFeature(request->setting, request->value);
}

/* Wrapper of the GetFeature call for use by the ServiceGetFeature service */
void ScanControlDriver::ServiceGetFeature(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetFeature::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetFeature::Response> response)
{
  response->return_code = ScanControlDriver::GetFeature(request->setting, &(response->value));
}

/* Wrapper of the SetResolution call for use by the ServiceSetResolution service */
void ScanControlDriver::ServiceSetResolution(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetResolution::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetResolution::Response> response)
{
  response->return_code = StopProfileTransfer();
  if (response->return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Error while stopping transmission! Code: " << response->return_code);
    return;
  }
  response->return_code = device_interface_ptr->SetResolution(request->resolution);
  if (response->return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Error while setting device resolution! Code: " << response->return_code);
    return;
  }
  this->set_parameter(rclcpp::Parameter("resolution", static_cast<int>(request->resolution)));

  response->return_code = SetPartialProfile();
  if (response->return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Error while setting partial profile. Code: " << response->return_code);
    return;
  }
  response->return_code = StartProfileTransfer();
  if (response->return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Error while starting transmission! Code: " << response->return_code);
    return;
  }
}

/* Wrapper of the GetResolution call for use by the ServiceGetResolution service */
void ScanControlDriver::ServiceGetResolution(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetResolution::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetResolution::Response> response)
{
  response->return_code = device_interface_ptr->GetResolution(&(response->resolution));
}

/* Wrapper of the GetResolutions call for use by the ServiceGetAvailableResolutions service */
void ScanControlDriver::ServiceGetAvailableResolutions(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetAvailableResolutions::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetAvailableResolutions::Response> response)
{
  guint32 available_resolutions[MAX_RESOLUTION_COUNT] = { 0 };
  response->return_code = device_interface_ptr->GetResolutions(&available_resolutions[0], MAX_RESOLUTION_COUNT);
  for (int i = 0; i < MAX_RESOLUTION_COUNT; i++)
  {
    if (available_resolutions[i] > 0)
    {
      response->resolutions.push_back(available_resolutions[i]);
    }
  }
}

/*
Enable or disable the inversion of Z values on the scanCONTROL device:
    If request->data == true > Enable the inversion of Z values on the scanCONTROL device. (Default of the scanCONTROL
device) If request->data == false > Disable the inversion of Z values on the scanCONTROL device.
*/
void ScanControlDriver::ServiceInvertZ(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                       std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  unsigned int value;

  // Retrieve current settings
  if (auto return_code = ScanControlDriver::GetFeature(FEATURE_FUNCTION_PROCESSING_PROFILEDATA, &value);
      return_code < GENERAL_FUNCTION_OK)
  {
    // Failed to get PROCESSING feature
    response->success = false;
    response->message =
        std::string("Failed to get 'Profile Data Processing' feature. Error code: ") + std::to_string(return_code);
    return;
  }

  // Set 6th bit according to the SetBool service request
  value = value & ~(1 << 6);
  if (request->data)
  {
    value |= (1 << 6);
  }

  // Send the updated settings
  if (auto return_code = ScanControlDriver::SetFeature(FEATURE_FUNCTION_PROCESSING_PROFILEDATA, value);
      return_code < GENERAL_FUNCTION_OK)
  {
    // Failed to set PROCESSING feature
    response->success = false;
    response->message =
        std::string("Failed to set 'Profile Data Processing' feature. Error code: ") + std::to_string(return_code);
    return;
  }

  response->success = true;
}

/*
Enable or disable the inversion of X values on the scanCONTROL device:
    If request->data == true > Enable the inversion of X values on the scanCONTROL device. (Default of the scanCONTROL
device) If request->data == false > Disable the inversion of X values on the scanCONTROL device.
*/
void ScanControlDriver::ServiceInvertX(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                       std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  unsigned int value;

  // Retrieve current settings
  if (auto return_code = ScanControlDriver::GetFeature(FEATURE_FUNCTION_PROCESSING_PROFILEDATA, &value);
      return_code < GENERAL_FUNCTION_OK)
  {
    // Failed to get PROCESSING feature
    response->success = false;
    response->message =
        std::string("Failed to get 'Profile Data Processing' feature. Error code: ") + std::to_string(return_code);
    return;
  }
  {
    value |= (1 << 7);
  }

  // Send the updated settings
  if (auto return_code = ScanControlDriver::SetFeature(FEATURE_FUNCTION_PROCESSING_PROFILEDATA, value);
      return_code < GENERAL_FUNCTION_OK)
  {
    // Failed to set PROCESSING feature
    response->success = false;
    response->message =
        std::string("Failed to set 'Profile Data Processing' feature. Error code: ") + std::to_string(return_code);
    return;
  }

  response->success = true;
}

/*
  Generic function for setting duration based values, like exposure and idle time.
    setting_id: id used for the SetFeature call
    value: time in microseconds. min: 1 mus, max: 40950 mus ; e.g. 1005 = 1.005ms
*/
int ScanControlDriver::SetDuration(unsigned int setting_id, unsigned int value)
{
  // Encoded the value to a binary format in 1 mus steps. See "Operation manual part B scancontrol" for details.
  uint32_t remainder = ((value % 10) << 12) & 0xF000;  // Remainder is left shifted first and bits 0-12 are masked. the
                                                       // quotient will occupy this area.
  uint32_t quotient = ((value / 10)) & 0xFFF;          // take the quotient and mask bits 12-15
  uint32_t encoded_value = remainder + quotient;

  // success if value was sent AND set.
  if (auto return_code = SetFeature(setting_id, encoded_value); return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "SetFeature failed. Return code:" << return_code);
    return return_code;
  }

  // Check if returned value from laser matches the request
  unsigned int actual_value = 0;
  if (auto return_code = GetDuration(setting_id, &actual_value); actual_value != value)
  {
    RCLCPP_WARN(this->get_logger(), "Requested value and actual value do not match.");
    return return_code;
  }
  return GENERAL_FUNCTION_OK;
}

/*
  Generic function for getting duration based values, like exposure and idle time.
    setting_id: id used for the GetFeature call
    value: time in microseconds. min: 1 mus, max: 40950 mus ; e.g. 1005 = 1.005ms
*/
int ScanControlDriver::GetDuration(unsigned int setting_id, unsigned int* value)
{
  if (auto return_code = GetFeature(setting_id, value); return_code < GENERAL_FUNCTION_OK)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "GetFeature failed. Return code: " << return_code);
    return return_code;
  }

  // Decode the binary value. See "Operation manual part B scancontrol" for details.
  uint32_t quotient = *value & 0xFFF;         // Extract ExposureTime / 10
  uint32_t remainder = (*value >> 12) & 0xF;  // Extract ExposureTime % 10
  *value = (quotient * 10) + remainder;       // Reconstruct ExposureTime

  return GENERAL_FUNCTION_OK;
}

/*
  Set the exposure time (duration) of the scanCONTROL device.
    request->duration: time in microseconds. min: 1 mus, max: 40950 mus ; e.g. 1005 = 1.005ms
*/
void ScanControlDriver::ServiceSetExposureDuration(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetDuration::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetDuration::Response> response)
{
  response->return_code = SetDuration(FEATURE_FUNCTION_EXPOSURE_TIME, request->duration);
}

/*
  Get the exposure time (duration) of the scanCONTROL device.
    response->duration: time in microseconds. min: 1 mus, max: 40950 mus ; e.g. 1005 = 1.005ms
*/
void ScanControlDriver::ServiceGetExposureDuration(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetDuration::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetDuration::Response> response)
{
  response->return_code = GetDuration(FEATURE_FUNCTION_EXPOSURE_TIME, &(response->duration));
}

/*
  Set the idle time (duration) of the scanCONTROL device.
    request->duration: time in microseconds. min: 1 mus, max: 40950 mus ; e.g. 1005 = 1.005ms
*/
void ScanControlDriver::ServiceSetIdleDuration(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetDuration::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::SetDuration::Response> response)
{
  response->return_code = SetDuration(FEATURE_FUNCTION_IDLE_TIME, request->duration);
}

/*
  Get the idle time (duration) of the scanCONTROL device.
    response->duration: time in microseconds. min: 1 mus, max: 40950 mus ; e.g. 1005 = 1.005ms
*/
void ScanControlDriver::ServiceGetIdleDuration(
    const std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetDuration::Request> request,
    std::shared_ptr<micro_epsilon_scancontrol_msgs::srv::GetDuration::Response> response)
{
  response->return_code = GetDuration(FEATURE_FUNCTION_IDLE_TIME, &(response->duration));
}

/*
  Turn the laser power on or off and start/stop the profile transfer accordingly.
    If request->data == true > Turn On Laser and start profile transfer.
    If request->data == false > Turn Off Laser and stop profile transfer.
*/
void ScanControlDriver::ServiceToggleLaserPower(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                                std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  int ret_code;
  if (request->data)
  {  // Turn On Laser
    this->SetFeature(FEATURE_FUNCTION_LASERPOWER, 2);
    ret_code = this->StartProfileTransfer();
  }
  else
  {  // Turn Off Laser
    this->SetFeature(FEATURE_FUNCTION_LASERPOWER, 0);
    ret_code = this->StopProfileTransfer();
  }

  if (ret_code < GENERAL_FUNCTION_OK)
  {
    response->success = false;
    return;
  }
  response->success = true;
}

/* Callback for when a new profile is read, for use with the scanCONTROL API. */
void NewProfileCallback(const void* data, size_t data_size, gpointer user_data)
{
  // Cast user_data to a driver class pointer and process and publish point cloud
  ScanControlDriver* driver_ptr = static_cast<ScanControlDriver*>(user_data);

  // Call member function
  driver_ptr->ProcessAndPublishProfile(data, data_size);
}

/* Callback for when connection to the device is lost, for use with the scanCONTROL API. */
void ControlLostCallback(ArvGvDevice* mydevice, gpointer user_data)
{
  RCLCPP_FATAL(rclcpp::get_logger("scanCONTROL API"), "Control of scanCONTROL device lost!");
  rclcpp::shutdown();
}

}  // namespace scancontrol_driver

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(scancontrol_driver::ScanControlDriver)
