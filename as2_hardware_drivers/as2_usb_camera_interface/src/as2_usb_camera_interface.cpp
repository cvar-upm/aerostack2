// Copyright 2024 Universidad Politécnica de Madrid
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Universidad Politécnica de Madrid nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/**
* @file as2_usb_camera_interface.cpp
*
* @brief Implementation of the generic camera interface
*
* @authors David Perez Saura, Miguel Fernandez Cortizas
*/

#include "as2_usb_camera_interface.hpp"

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cinttypes>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <system_error>
#include <vector>

#include "as2_core/utils/tf_utils.hpp"

#if defined(AS2_USB_CAMERA_INTERFACE_ARGUS)
#include "as2_argus_capture/argus_capture.hpp"
#else
namespace as2_argus_capture
{
class ArgusCapture {};  // Built without it: never created
}  // namespace as2_argus_capture
#endif

namespace usb_camera_interface
{

namespace
{

// Ids of this process's threads
std::set<pid_t> processThreads()
{
  std::set<pid_t> threads;
  std::error_code error;
  for (const auto & entry : std::filesystem::directory_iterator("/proc/self/task", error)) {
    threads.insert(static_cast<pid_t>(std::stoi(entry.path().filename().string())));
  }
  return threads;
}

// argus: longest wait for a frame, and how many frames' delays are logged at the start
constexpr int64_t kArgusTimeoutNs = 1000000000;
constexpr size_t kArgusWaitsLogged = 300;

int64_t steadyNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string threadName(pid_t thread)
{
  std::ifstream file("/proc/self/task/" + std::to_string(thread) + "/comm");
  std::string name;
  std::getline(file, name);
  return name;
}

}  // namespace

UsbCameraInterface::UsbCameraInterface(as2::Node * node_ptr)
: node_ptr_(node_ptr)
{
  // as2::sensors::Camera reads the camera_info and the camera TF from ROS
  // parameters (when the "camera_name" parameter is set) and handles the
  // image / camera_info publishing.
  camera_ = std::make_shared<as2::sensors::Camera>(node_ptr_);

  // The threads opening the camera starts (for the arducam, nvarguscamerasrc's and Argus's)
  const std::set<pid_t> threads_before = processThreads();
  setupCamera();
  std::vector<pid_t> camera_threads;
  for (const pid_t thread : processThreads()) {
    if (threads_before.count(thread) == 0) {
      camera_threads.push_back(thread);
    }
  }
  cameraInfoSetup();
  setupNominalCamera();

  publish_images_ = node_ptr_->getParameter<bool>("publish_images");
  encoding_ = node_ptr_->getParameter<std::string>("encoding");
  // Added to every frame's stamp. Negative moves it back to when the image was really taken, e.g.
  // kalibr's timeshift_cam_imu.
  timestamp_offset_ = rclcpp::Duration::from_seconds(
    node_ptr_->getParameter<double>("timestamp_offset", 0.0));

  const int output_queue_size =
    node_ptr_->getParameter<int>("output_queue_size", 1);
  output_queue_.setMaxSize(output_queue_size > 0 ? static_cast<size_t>(output_queue_size) : 1);

  // With "image_folder" set, every frame is also saved there as <stamp in ns>.bmp. "save_threads"
  // writer threads do the disk writes so they never delay the capture.
  image_folder_ = node_ptr_->getParameter<std::string>("image_folder", "");
  if (!image_folder_.empty()) {
    std::error_code error;
    std::filesystem::create_directories(image_folder_, error);
    if (error) {
      RCLCPP_ERROR(
        node_ptr_->get_logger(), "Cannot create image_folder '%s': %s. Images will not be saved",
        image_folder_.c_str(), error.message().c_str());
      image_folder_.clear();
    } else {
      const int save_threads = node_ptr_->getParameter<int>("save_threads", 1);
      for (int i = 0; i < std::max(save_threads, 1); ++i) {
        image_writer_threads_.emplace_back(&UsbCameraInterface::saveImages, this);
      }
    }
  }
  // Whether the frames are saved: "save_images" at start, then the save_images service
  // (std_srvs/SetBool). Not saved, they are still read, published and handed on.
  save_images_ = node_ptr_->getParameter<bool>("save_images", true);
  // In a group of its own: in the node's default one it waits for every other callback there,
  // such as a host node's busy timer (seconds on Jazzy behind a 500 Hz behavior tick)
  save_images_callback_group_ = node_ptr_->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  save_images_service_ = node_ptr_->create_service<std_srvs::srv::SetBool>(
    "sensor_measurements/" + (camera_name_.empty() ? std::string("camera") : camera_name_) +
    "/save_images",
    std::bind(
      &UsbCameraInterface::setSaveImages, this, std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default, save_images_callback_group_);
  if (!image_folder_.empty()) {
    RCLCPP_INFO(
      node_ptr_->get_logger(), "%s images to '%s'; %s switches it",
      save_images_ ? "Saving" : "Not saving yet", image_folder_.c_str(),
      save_images_service_->get_service_name());
  }

  // The camera runs at "framerate" and is read at that pace in a thread of its own; at most
  // "read_freq" frames a second go on. A second thread remaps, saves and hands them on, so a slow
  // step there never makes a read miss a frame.
  if (read_freq_ <= 0.0) {
    RCLCPP_ERROR(
      node_ptr_->get_logger(),
      "read_freq must be > 0: set read_freq (or framerate). No images will be read");
    return;
  }
  capture_thread_ = std::thread(&UsbCameraInterface::captureLoop, this);
  process_thread_ = std::thread(&UsbCameraInterface::processLoop, this);

  // Under CPU load the camera's own threads wait for a core and the camera drops frames before
  // they are read (drone 2: 98 of 120 frames/s read with the refiner and 4 busy cores, 117 with
  // them at SCHED_FIFO 40)
  const int realtime_priority = node_ptr_->getParameter<int>("realtime_priority", 0);
  if (realtime_priority > 0) {
    setRealtimePriority(realtime_priority, camera_threads);
  }
  // "cpu_affinity": the cores the capture thread and the camera's own threads may run on, so the
  // camera can have cores of its own. Empty, the default, leaves them where the process runs
  const std::vector<int64_t> cpu_affinity =
    node_ptr_->getParameter<std::vector<int64_t>>("cpu_affinity", std::vector<int64_t>{});
  if (!cpu_affinity.empty()) {
    setCpuAffinity(cpu_affinity, camera_threads);
  }
}

UsbCameraInterface::~UsbCameraInterface()
{
  {
    std::lock_guard<std::mutex> lock(captured_mutex_);
    stop_capture_ = true;
  }
  captured_cv_.notify_all();
  // The read returns within a frame, so the capture thread ends
  if (capture_thread_.joinable()) {
    capture_thread_.join();
  }
  if (process_thread_.joinable()) {
    process_thread_.join();
  }
  {
    std::lock_guard<std::mutex> lock(images_to_save_mutex_);
    stop_image_writers_ = true;
  }
  // Wake every writer: each one returns only once the queue is empty, so no queued image is lost
  images_to_save_cv_.notify_all();
  for (auto & thread : image_writer_threads_) {
    thread.join();
  }
}

void UsbCameraInterface::setupCamera()
{
  bool arducam = false;
  std::string device_port;
  double framerate = 30.0;
  int image_width = 0;
  int image_height = 0;

  // "image_width"/"image_height"/"camera_name" are already declared by the
  // as2::sensors::Camera constructor; the getParameter helper only reads them.
  arducam = node_ptr_->getParameter<bool>("arducam");
  device_port = node_ptr_->getParameter<std::string>("device");
  framerate = node_ptr_->getParameter<double>("framerate", 0.0);
  framerate_ = framerate;
  // "read_freq" is "framerate" when it is not set.
  read_freq_ = node_ptr_->getParameter<double>("read_freq", framerate);
  image_height = node_ptr_->getParameter<int>("image_height");
  image_width = node_ptr_->getParameter<int>("image_width");
  camera_name_ = node_ptr_->getParameter<std::string>("camera_name");

  if (framerate <= 0.0) {
    RCLCPP_ERROR(node_ptr_->get_logger(), "framerate must be > 0: set framerate");
    return;
  }

  RCLCPP_INFO(node_ptr_->get_logger(), "Video device: %s", device_port.c_str());

  if (arducam) {
    // Jetson CSI Arducam backend via GStreamer nvarguscamerasrc.
    RCLCPP_INFO(node_ptr_->get_logger(), "Using arducam (GStreamer) backend");
    std::string image_width_str = std::to_string(image_width);
    std::string image_height_str = std::to_string(image_height);
    int framerate_int = static_cast<int>(std::round(framerate));
    std::string framerate_str = std::to_string(framerate_int);

    // Optional nvarguscamerasrc image controls, built like as2_gates_localization:
    // ranges/compensation/wbmode/saturation are only set when they differ from the
    // sensor default, so leaving them at the default keeps the auto behaviour.
    const double exposure_recompensation =
      node_ptr_->getParameter<double>("exposure_recompensation", 0.0);
    const int exposure_range = node_ptr_->getParameter<int>("exposure_range", 0);
    const int gain = node_ptr_->getParameter<int>("gain", 0);
    const bool aelock = node_ptr_->getParameter<bool>("aelock", true);
    const bool awblock = node_ptr_->getParameter<bool>("awblock", false);
    const int wbmode = node_ptr_->getParameter<int>("wbmode", 1);
    const int aeantibanding = node_ptr_->getParameter<int>("aeantibanding", 1);
    const double saturation = node_ptr_->getParameter<double>("saturation", 1.0);
    const size_t number = device_port.find_last_not_of("0123456789") + 1;
    const int sensor_id = number < device_port.size() ? std::stoi(device_port.substr(number)) : 0;

    // argus: read with Argus directly (as2_argus_capture), so each frame is stamped with its
    // sensor time: when it started coming out of the sensor, stamped by the capture hardware
    if (node_ptr_->getParameter<bool>("argus", false)) {
      // argus_fallback: when Argus does not open, read through GStreamer instead
      const bool fallback = node_ptr_->getParameter<bool>("argus_fallback", true);
#if defined(AS2_USB_CAMERA_INTERFACE_ARGUS)
      as2_argus_capture::Settings settings;
      settings.sensor_id = sensor_id;
      settings.width = image_width;
      settings.height = image_height;
      settings.framerate = framerate;
      settings.sensor_mode = node_ptr_->getParameter<int>("sensor_mode", -1);
      settings.exposure_ns = exposure_range;
      settings.gain = static_cast<float>(gain);
      settings.exposure_compensation = static_cast<float>(exposure_recompensation);
      settings.ae_lock = aelock;
      settings.awb_lock = awblock;
      settings.wb_mode = wbmode;
      settings.ae_antibanding = aeantibanding;
      settings.saturation = static_cast<float>(saturation);
      argus_ = std::make_unique<as2_argus_capture::ArgusCapture>();
      std::string text;
      if (argus_->open(settings, text)) {
        RCLCPP_INFO(
          node_ptr_->get_logger(), "argus: camera %d, %s; frames stamped with their sensor time",
          settings.sensor_id, text.c_str());
        RCLCPP_INFO(node_ptr_->get_logger(), "Camera capture setup complete");
        return;
      }
      argus_.reset();
      if (!fallback) {
        RCLCPP_ERROR(
          node_ptr_->get_logger(), "argus: %s. The camera is not opened (argus_fallback false)",
          text.c_str());
        return;
      }
      RCLCPP_ERROR(
        node_ptr_->get_logger(), "argus: %s. Reading through GStreamer instead", text.c_str());
#else
      if (!fallback) {
        RCLCPP_ERROR(
          node_ptr_->get_logger(),
          "argus: built without as2_argus_capture (Jetson only). The camera is not opened "
          "(argus_fallback false)");
        return;
      }
      RCLCPP_ERROR(
        node_ptr_->get_logger(),
        "argus: built without as2_argus_capture (Jetson only). Reading through GStreamer instead");
#endif
    }

    std::string source = "nvarguscamerasrc sensor-id=" + std::to_string(sensor_id);
    if (exposure_recompensation != 0.0) {
      source += " exposurecompensation=" + std::to_string(exposure_recompensation);
    }
    if (exposure_range != 0) {
      const std::string e = std::to_string(exposure_range);
      source += " exposuretimerange=\"" + e + " " + e + "\"";
    }
    if (gain != 0) {
      const std::string g = std::to_string(gain);
      source += " gainrange=\"" + g + " " + g + "\"";
    }
    source += " aelock=" + std::string(aelock ? "1" : "0");
    source += " awblock=" + std::string(awblock ? "1" : "0");
    if (wbmode != 1) {
      source += " wbmode=" + std::to_string(wbmode);
    }
    source += " aeantibanding=" + std::to_string(aeantibanding);
    if (saturation != 1.0) {
      source += " saturation=" + std::to_string(saturation);
    }

    auto device_full_name = source +
      " ! video/x-raw(memory:NVMM), width=(int)" + image_width_str + ", height=(int)" +
      image_height_str + ",format=(string)NV12, framerate=(fraction)" + framerate_str +
      "/1 ! nvvidconv ! video/x-raw, format=(string)BGRx " +
      "! videoconvert ! video/x-raw,format=(string)BGR ! appsink drop=1";
    RCLCPP_INFO(node_ptr_->get_logger(), "Device full name: %s", device_full_name.c_str());
    cap_ = cv::VideoCapture(device_full_name, cv::CAP_GSTREAMER);
    if (!cap_.isOpened()) {
      RCLCPP_ERROR(node_ptr_->get_logger(), "Cannot open device");
      return;
    }
  } else {
    // Generic OpenCV backend: any USB / V4L2 camera.
    // "device" may be a path ("/dev/video0") or a numeric index ("0").
    const bool numeric_device = !device_port.empty() &&
      std::all_of(device_port.begin(), device_port.end(), ::isdigit);
    if (numeric_device) {
      cap_.open(std::stoi(device_port));
    } else {
      cap_.open(device_port);
    }
    if (!cap_.isOpened()) {
      RCLCPP_ERROR(node_ptr_->get_logger(), "Cannot open device");
      return;
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, image_width);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, image_height);
    cap_.set(cv::CAP_PROP_FPS, framerate);
    // Keep a single driver buffer so reads at read_freq < framerate get the newest frame.
    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
  }

  RCLCPP_INFO(node_ptr_->get_logger(), "Camera capture setup complete");
}

void UsbCameraInterface::cameraInfoSetup()
{
  // Mirror the intrinsics read by as2::sensors::Camera so in-process consumers
  // (via getCameraInfoMessage) get the same calibration that is published.
  camera_info_.width = node_ptr_->getParameter<int>("image_width");
  camera_info_.height = node_ptr_->getParameter<int>("image_height");
  camera_info_.distortion_model =
    node_ptr_->getParameter<std::string>("distortion_model");
  convertVectorToArray(
    node_ptr_->getParameter<std::vector<double>>("camera_matrix.data"),
    camera_info_.k);
  convertVectorToArray(
    node_ptr_->getParameter<std::vector<double>>("projection_matrix.data"),
    camera_info_.p);
  convertVectorToArray(
    node_ptr_->getParameter<std::vector<double>>("rectification_matrix.data"),
    camera_info_.r);
  camera_info_.d =
    node_ptr_->getParameter<std::vector<double>>("distortion_coefficients.data");
  camera_info_.header.frame_id = as2::tf::generateTfName(
    node_ptr_->get_namespace(), camera_name_ + "/camera_link");
}

void UsbCameraInterface::setupNominalCamera()
{
  // Optional nominal camera (e.g. nominal_camera_example.yaml): when its camera matrix is given,
  // every frame is remapped from the calibrated camera (matrix and distortion) to the nominal
  // camera: the nominal matrix and size with zero distortion, in the calibration's model. That is
  // an ideal equidistant fisheye for an equidistant (fisheye) calibration and an ideal pinhole for
  // plumb_bob or rational_polynomial. camera_info then gives the nominal matrix and size, and the
  // calibrated distortion model with its coefficients set to 0.
  const auto nominal_matrix = node_ptr_->getParameter<std::vector<double>>(
    "nominal_camera.camera_matrix.data", std::vector<double>());
  if (nominal_matrix.empty()) {
    return;
  }
  sensor_msgs::msg::CameraInfo nominal_info = camera_info_;
  const int width = node_ptr_->getParameter<int>(
    "nominal_camera.image_width", static_cast<int>(camera_info_.width));
  const int height = node_ptr_->getParameter<int>(
    "nominal_camera.image_height", static_cast<int>(camera_info_.height));
  if (width <= 0 || height <= 0 || !convertVectorToArray(nominal_matrix, nominal_info.k)) {
    RCLCPP_ERROR(
      node_ptr_->get_logger(),
      "Invalid nominal camera (size %dx%d, %zu matrix values): not remapping", width, height,
      nominal_matrix.size());
    return;
  }

  // "remap_with_cuda": remap on the GPU with NPP (falls back to the CPU, with a warning, when the
  // build has no NPP or the GPU cannot run it)
  const bool use_cuda = node_ptr_->getParameter<bool>("remap_with_cuda", false);
  std::string message;
  if (!nominal_remap_.setup(
      cv::Matx33d(camera_info_.k.data()), camera_info_.d, camera_info_.distortion_model,
      cv::Matx33d(nominal_info.k.data()), cv::Size(width, height), use_cuda, message))
  {
    RCLCPP_ERROR(node_ptr_->get_logger(), "%s: not remapping", message.c_str());
    return;
  }
  if (!message.empty()) {
    RCLCPP_WARN(node_ptr_->get_logger(), "%s", message.c_str());
  }

  const auto & k = nominal_info.k;
  nominal_info.width = static_cast<uint32_t>(width);
  nominal_info.height = static_cast<uint32_t>(height);
  nominal_info.d.assign(nominal_info.d.size(), 0.0);
  nominal_info.p = {k[0], k[1], k[2], 0.0, k[3], k[4], k[5], 0.0, k[6], k[7], k[8], 0.0};
  camera_info_ = nominal_info;
  camera_->setCameraInfo(camera_info_);
  RCLCPP_INFO(
    node_ptr_->get_logger(),
    "Remapping to the nominal camera matrix: %dx%d, fx %.2f fy %.2f cx %.2f cy %.2f "
    "(%s, distortion 0), on the %s", width, height, k[0], k[4], k[2], k[5],
    nominal_info.distortion_model.c_str(),
    nominal_remap_.onGpu() ? (std::string("GPU (") + NominalRemap::gpuBackend() + ")").c_str() :
    "CPU");
}

void UsbCameraInterface::captureLoop()
{
  // Below the camera's rate, only the frames due at read_freq go on; at or above it, every one
  const bool every_frame = framerate_ <= 0.0 || read_freq_ >= framerate_;
  const double period_s = 1.0 / read_freq_;
  const double half_frame_s = framerate_ > 0.0 ? 0.5 / framerate_ : 0.0;
  double next_due_s = 0.0;
  auto replaced_since = std::chrono::steady_clock::now();
  while (!stop_capture_) {
    cv::Mat frame;
    // With argus, when the frame started coming out of the sensor (steady clock); -1 without
    int64_t sensor_ns = -1;
    std::string error;
    if (!(argus_ ? readArgus(frame, sensor_ns, error) : cap_.read(frame))) {
      if (stop_capture_) {
        break;
      }
      RCLCPP_ERROR_THROTTLE(
        node_ptr_->get_logger(), *node_ptr_->get_clock(), 1000, "Cannot read image%s%s",
        error.empty() ? "" : ": ", error.c_str());
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    // Stamped right after the read, so the stamp is not delayed by the remap or by publishing,
    // and corrected by timestamp_offset to when the image was really taken. With argus, back to
    // its sensor time (both clocks read together), so the read's delay and jitter stay out.
    CameraFrame camera_frame;
    const rclcpp::Time read_time = node_ptr_->now();
    const int64_t wait_ns = sensor_ns >= 0 ? steadyNs() - sensor_ns : 0;
    camera_frame.header.stamp =
      read_time - rclcpp::Duration::from_nanoseconds(wait_ns) + timestamp_offset_;
    camera_frame.header.frame_id = as2::tf::generateTfName(
      node_ptr_->get_namespace(), camera_name_ + "/camera_link");
    if (!every_frame) {
      const double stamp_s = rclcpp::Time(camera_frame.header.stamp).seconds();
      if (stamp_s < next_due_s - half_frame_s) {
        continue;
      }
      next_due_s = stamp_s - next_due_s > period_s ? stamp_s + period_s : next_due_s + period_s;
    }
    camera_frame.image = std::move(frame);

    {
      std::lock_guard<std::mutex> lock(captured_mutex_);
      frames_replaced_ += captured_.has_value() ? 1 : 0;
      captured_ = std::move(camera_frame);
    }
    captured_cv_.notify_one();

    const auto now = std::chrono::steady_clock::now();
    if (now - replaced_since >= std::chrono::seconds(5)) {
      uint64_t replaced = 0;
      {
        std::lock_guard<std::mutex> lock(captured_mutex_);
        std::swap(replaced, frames_replaced_);
      }
      if (replaced > 0) {
        RCLCPP_WARN(
          node_ptr_->get_logger(),
          "%" PRIu64 " frames read in the last 5 s were replaced before being remapped and "
          "handed on: that step is falling behind the camera", replaced);
      }
      if (frames_lost_ > 0) {
        RCLCPP_WARN(
          node_ptr_->get_logger(), "%" PRIu64 " frames the camera sent in the last 5 s were not "
          "read", frames_lost_);
        frames_lost_ = 0;
      }
      replaced_since = now;
    }
  }
}

bool UsbCameraInterface::readArgus(cv::Mat & frame, int64_t & sensor_ns, std::string & error)
{
#if defined(AS2_USB_CAMERA_INTERFACE_ARGUS)
  as2_argus_capture::Frame argus_frame;
  if (!argus_->read(argus_frame, kArgusTimeoutNs, error)) {
    return false;
  }
  frame = argus_frame.bgr;
  // On the camera's frame grid: Argus's own sensor times are now and then late under load
  sensor_ns = argus_frame.sensor_time_valid ? argus_frame.grid_ns : -1;
  // A gap in Argus's frame numbers is frames not read (they start again if the camera reopens)
  if (have_frame_number_ && argus_frame.number > last_frame_number_) {
    frames_lost_ += argus_frame.number - last_frame_number_ - 1;
  }
  last_frame_number_ = argus_frame.number;
  have_frame_number_ = true;
  if (sensor_ns >= 0 && argus_waits_ns_.size() < kArgusWaitsLogged) {
    argus_waits_ns_.push_back(steadyNs() - sensor_ns);
    if (argus_waits_ns_.size() == kArgusWaitsLogged) {
      std::vector<int64_t> waits = argus_waits_ns_;
      std::sort(waits.begin(), waits.end());
      RCLCPP_INFO(
        node_ptr_->get_logger(),
        "argus: sensor time %s; over the first %zu frames, read %.1f ms (median) after it, %.1f "
        "to %.1f ms", argus_->sensorClock().c_str(), waits.size(),
        waits[waits.size() / 2] * 1e-6, waits.front() * 1e-6,
        waits[waits.size() * 95 / 100] * 1e-6);
    }
  }
  return true;
#else
  static_cast<void>(frame);
  static_cast<void>(sensor_ns);
  error = "built without as2_argus_capture";
  return false;
#endif
}

void UsbCameraInterface::setRealtimePriority(
  int priority, const std::vector<pid_t> & camera_threads)
{
  sched_param param{};
  param.sched_priority = priority;
  int error = pthread_setschedparam(capture_thread_.native_handle(), SCHED_FIFO, &param);
  std::string raised = error == 0 ? "the capture thread" : "";
  for (const pid_t thread : camera_threads) {
    if (sched_setscheduler(thread, SCHED_FIFO, &param) == 0) {
      raised += (raised.empty() ? "" : ", ") + threadName(thread);
    } else if (errno != ESRCH) {  // ESRCH: the thread has ended
      error = errno;
    }
  }
  if (!raised.empty()) {
    RCLCPP_INFO(
      node_ptr_->get_logger(), "realtime_priority: SCHED_FIFO %d for %s", priority,
      raised.c_str());
  }
  if (error != 0) {
    RCLCPP_WARN(
      node_ptr_->get_logger(),
      "realtime_priority: SCHED_FIFO %d refused (%s): the user needs an rtprio limit, such as "
      "\"<user> - rtprio 60\" in /etc/security/limits.d/, and a new login", priority,
      std::strerror(error));
  }
}

void UsbCameraInterface::setCpuAffinity(
  const std::vector<int64_t> & cores, const std::vector<pid_t> & camera_threads)
{
  cpu_set_t set;
  CPU_ZERO(&set);
  std::string list;
  for (const int64_t core : cores) {
    if (core >= 0 && core < CPU_SETSIZE) {
      CPU_SET(static_cast<int>(core), &set);
    }
    list += (list.empty() ? "" : ",") + std::to_string(core);
  }
  int error = pthread_setaffinity_np(capture_thread_.native_handle(), sizeof(set), &set);
  std::string pinned = error == 0 ? "the capture thread" : "";
  for (const pid_t thread : camera_threads) {
    if (sched_setaffinity(thread, sizeof(set), &set) == 0) {
      pinned += (pinned.empty() ? "" : ", ") + threadName(thread);
    } else if (errno != ESRCH) {  // ESRCH: the thread has ended
      error = errno;
    }
  }
  if (!pinned.empty()) {
    RCLCPP_INFO(
      node_ptr_->get_logger(), "cpu_affinity: cores %s for %s", list.c_str(), pinned.c_str());
  }
  if (error != 0) {
    RCLCPP_WARN(
      node_ptr_->get_logger(),
      "cpu_affinity: cores %s refused (%s): are they cores of this machine?", list.c_str(),
      std::strerror(error));
  }
}

void UsbCameraInterface::processLoop()
{
  while (true) {
    CameraFrame camera_frame;
    {
      std::unique_lock<std::mutex> lock(captured_mutex_);
      captured_cv_.wait(lock, [this] {return stop_capture_ || captured_.has_value();});
      if (!captured_.has_value()) {
        return;  // Stopping
      }
      camera_frame = std::move(*captured_);
      captured_.reset();
    }
    processFrame(camera_frame);
  }
}

void UsbCameraInterface::processFrame(CameraFrame & camera_frame)
{
  if (nominal_remap_.enabled()) {
    const bool was_on_gpu = nominal_remap_.onGpu();
    cv::Mat remapped;
    nominal_remap_.apply(camera_frame.image, remapped);
    camera_frame.image = remapped;
    if (was_on_gpu && !nominal_remap_.onGpu()) {
      RCLCPP_ERROR(node_ptr_->get_logger(), "%s", nominal_remap_.gpuError().c_str());
    }
  }

  if (!image_folder_.empty() && save_images_) {
    size_t images_waiting = 0;
    {
      std::lock_guard<std::mutex> lock(images_to_save_mutex_);
      images_to_save_.push(camera_frame);
      images_waiting = images_to_save_.size();
    }
    images_to_save_cv_.notify_one();
    if (static_cast<double>(images_waiting) > read_freq_) {
      RCLCPP_WARN_THROTTLE(
        node_ptr_->get_logger(), *node_ptr_->get_clock(), 1000,
        "%zu images waiting to be saved: the disk is not keeping up (raise save_threads?)",
        images_waiting);
    }
  }

  if (publish_images_) {
    // Published with the frame's stamp, the same as the saved and in-process frames
    sensor_msgs::msg::Image image_msg;
    cv_bridge::CvImage(camera_frame.header, encoding_, camera_frame.image).toImageMsg(image_msg);
    camera_->updateData(image_msg);
  }

  output_queue_.push(camera_frame);
}

void UsbCameraInterface::saveImages()
{
  // Run by every writer thread. Each frame is taken from the queue under the lock, so it is saved
  // by exactly one writer; frames have unique stamps, so writers never share a file.
  std::unique_lock<std::mutex> lock(images_to_save_mutex_);
  while (true) {
    images_to_save_cv_.wait(lock, [this] {return stop_image_writers_ || !images_to_save_.empty();});
    if (images_to_save_.empty()) {
      return;  // Stopping, and every queued image is saved
    }
    const CameraFrame camera_frame = std::move(images_to_save_.front());
    images_to_save_.pop();
    lock.unlock();

    const std::string path = (std::filesystem::path(image_folder_) /
      (std::to_string(rclcpp::Time(camera_frame.header.stamp).nanoseconds()) + ".bmp")).string();
    if (!cv::imwrite(path, camera_frame.image)) {
      RCLCPP_ERROR(node_ptr_->get_logger(), "Cannot save image %s", path.c_str());
    }
    lock.lock();
  }
}

void UsbCameraInterface::setSaveImages(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  if (image_folder_.empty()) {
    response->success = false;
    response->message = "No image_folder: there is nowhere to save images";
    RCLCPP_WARN(node_ptr_->get_logger(), "save_images called: %s", response->message.c_str());
    return;
  }
  save_images_ = request->data;
  response->success = true;
  response->message = std::string(request->data ? "Saving" : "No longer saving") +
    " images to '" + image_folder_ + "'";
  RCLCPP_INFO(node_ptr_->get_logger(), "%s", response->message.c_str());
}

}  // namespace usb_camera_interface
