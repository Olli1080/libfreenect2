/*
 * This file is part of the OpenKinect Project. http://www.openkinect.org
 *
 * Copyright (c) 2014 individual OpenKinect contributors. See the CONTRIB file
 * for details.
 *
 * This code is licensed to you under the terms of the Apache License, version
 * 2.0, or, at your option, the terms of the GNU General Public License,
 * version 2.0. See the APACHE20 and GPL2 files for the text of the licenses,
 * or the following URLs:
 * http://www.apache.org/licenses/LICENSE-2.0
 * http://www.gnu.org/licenses/gpl-2.0.txt
 *
 * If you redistribute this file in source form, modified or unmodified, you
 * may:
 *   1) Leave this header intact and distribute it under the same terms,
 *      accompanying it with the APACHE20 and GPL20 files, or
 *   2) Delete the Apache 2.0 clause and accompany it with the GPL2 file, or
 *   3) Delete the GPL v2 clause and accompany it with the APACHE20 file
 * In all cases you must keep the copyright notice intact and include a copy
 * of the CONTRIB file.
 *
 * Binary distributions must follow the binary distribution requirements of
 * either License.
 */

/** @file libfreenect2.cpp Freenect2 devices and processing implementation. */

#include <string>
#include <string_view>
#include <vector>
#include <algorithm>
#include <atomic>
#include <charconv>
#include <limits>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/pipeline_factory.h>

#include <libfreenect2/context_impl.h>
#include <libfreenect2/usb/libusb_bus.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/rgb_packet_processor.h>
#include <libfreenect2/ir_camera_tables.h>
#include <libfreenect2/logging.h>
#include <libfreenect2/threading.h>
#include <libfreenect2/device_reset_coordination.h>

namespace libfreenect2
{
using namespace libfreenect2;

class Freenect2ReplayDevice : public Freenect2Device
{
public:
  Freenect2ReplayDevice(Freenect2ReplayImpl *context_, const std::vector<std::string>& frame_filenames, std::unique_ptr<const PacketPipeline> pipeline);
  ~Freenect2ReplayDevice() override;

  std::string getSerialNumber() override;
  std::string getFirmwareVersion() override;

  ColorCameraParams getColorCameraParams() override;
  IrCameraParams getIrCameraParams() override;
  void setColorCameraParams(const ColorCameraParams &params) override;
  void setIrCameraParams(const IrCameraParams &params) override;
  void setConfiguration(const Config &config) override;
  bool replaceDepthPipeline(std::unique_ptr<PacketPipeline>) override { return false; } // replay buffers belong to the initial processor
  bool setDepthBackend(std::string_view, int) override { return false; }
  void setDepthFrameStride(unsigned) override {}
  bool setColorStreamEnabled(bool) override { return false; }
  bool colorStreamEnabled() const override { return false; }

  void setColorFrameListener(FrameListener* listener) override;
  void setIrAndDepthFrameListener(FrameListener* listener) override;

  bool setColorAutoExposure(float exposure_compensation) override { return false; }
  bool setColorSemiAutoExposure(float pseudo_exposure_time_ms) override { return false; }
  bool setColorManualExposure(float integration_time_ms, float analog_gain) override { return false; }
  using Freenect2Device::setColorSetting;
  bool setColorSetting(ColorSettingCommandType cmd, uint32_t value) override { return false; }
  bool setColorSetting(ColorSettingCommandType cmd, float value) override { return false; }
  std::optional<uint32_t> tryGetColorSetting(ColorSettingCommandType) override { return std::nullopt; }
  std::optional<float> tryGetColorSettingFloat(ColorSettingCommandType) override { return std::nullopt; }
  uint32_t getColorSetting(ColorSettingCommandType cmd) override { return 0u; }
  float getColorSettingFloat(ColorSettingCommandType cmd) override { return 0.0f; }
  bool setLedStatus(LedSettings led) override { return false; }

  bool open();

  bool start() override;
  bool startStreams(bool rgb, bool depth) override;
  bool stop() override;
  bool close() override;
  bool reboot() override { return false; } // there is no Kinect to restart
  void *getUsbContext() override { return nullptr; } // no real USB device backs a replay device
  void *getUsbDeviceHandle() override { return nullptr; }

  // X, Z, LUT tables are generated in setIrCameraParams().
  void loadP0Tables(unsigned char* buffer, size_t buffer_length);

private:
  bool processRawFrame(Frame::Type type, Frame* frame);
  void processRgbFrame(Frame* frame);
  void processDepthFrame(Frame* frame);

  void run();
  static void static_execute(void* arg);

  Freenect2ReplayImpl *context_;
  std::unique_ptr<const PacketPipeline> pipeline_;
  size_t buffer_size_;
  DepthPacket packet_;

  std::vector<std::string> frame_filenames_;
  std::unique_ptr<std::thread> t_;
  std::atomic<bool> running_; ///< stop() clears it while run() reads it

  Freenect2Device::IrCameraParams ir_camera_params_{};
  Freenect2Device::ColorCameraParams rgb_camera_params_{};
};

class Freenect2ReplayImpl
{
private:
  typedef std::vector<Freenect2ReplayDevice*> DeviceVector;
  DeviceVector devices_;

public:
  ~Freenect2ReplayImpl() noexcept
  {
    clearDevices();
  }

  void addDevice(Freenect2ReplayDevice *device)
  {
    devices_.emplace_back(device);
  }

  void removeDevice(Freenect2ReplayDevice *device)
  {
    auto it = std::find(devices_.begin(), devices_.end(), device);

    if(it != devices_.end())
    {
      devices_.erase(it);
    }
    else
    {
      LOG_WARNING("tried to remove a REPLAY device, which is not in the internal device list!");
    }
  }

  void clearDevices()
  {
    DeviceVector devices(devices_.begin(), devices_.end());

    for(auto dev : devices)
    {
      delete dev;
    }

    // Should never happen
    if(!devices_.empty())
      LOG_WARNING("after deleting all REPLAY devices the internal device list should be empty!");
  }

  Freenect2Device *openDevice(const std::vector<std::string>& frame_filenames, std::unique_ptr<const PacketPipeline> pipeline);
};

std::unique_ptr<const PacketPipeline> createDefaultPacketPipeline()
{
  const char *pipeline_env = std::getenv("LIBFREENECT2_PIPELINE");
  if (pipeline_env)
  {
    // The registry accepts the same tokens as the Protonect CLI (cpu, gl, cl,
    // clkde, cuda, cudakde, vk) plus aliases (opengl, opencl, cl_kde, ...).
    std::unique_ptr<PacketPipeline> pipeline = createPacketPipeline(pipeline_env);
    if (pipeline)
      return std::unique_ptr<const PacketPipeline>(pipeline.release());
    else
      LOG_WARNING("`{}' pipeline is not available.", pipeline_env);
  }

#if defined(LIBFREENECT2_WITH_OPENGL_SUPPORT)
  return std::make_unique<OpenGLPacketPipeline>();
#elif defined(LIBFREENECT2_WITH_CUDA_SUPPORT)
  return std::make_unique<CudaPacketPipeline>();
#elif defined(LIBFREENECT2_WITH_OPENCL_SUPPORT)
  return std::make_unique<OpenCLPacketPipeline>();
#else
  return std::make_unique<CpuPacketPipeline>();
#endif
}

Freenect2::Freenect2(void *usb_context) :
    impl_(std::make_unique<Freenect2Impl>(std::make_unique<usb::LibusbBus>(usb_context),
                                          ResetCoordination{claimDeviceResetResponsibility, deviceResetComplete,
                                                            releaseDevice}))
{
}

Freenect2::~Freenect2()
{
}

int Freenect2::enumerateDevices()
{
  impl_->clearDeviceEnumeration();
  return impl_->getNumDevices();
}

std::string Freenect2::getDeviceSerialNumber(int idx)
{
  return impl_->getDeviceSerialNumber(idx);
}

std::string Freenect2::getDefaultDeviceSerialNumber()
{
  return getDeviceSerialNumber(0);
}

Freenect2Device *Freenect2::openDevice(int idx)
{
  return impl_->openDevice(idx, createDefaultPacketPipeline());
}

Freenect2Device *Freenect2::openDevice(int idx, const PacketPipeline *pipeline)
{
  return impl_->openDevice(idx, std::unique_ptr<const PacketPipeline>(pipeline));
}

Freenect2Device *Freenect2::openDevice(const std::string &serial)
{
  return impl_->openDevice(serial, createDefaultPacketPipeline());
}

Freenect2Device *Freenect2::openDevice(const std::string &serial, const PacketPipeline *pipeline)
{
  return impl_->openDevice(serial, std::unique_ptr<const PacketPipeline>(pipeline));
}

Freenect2Device *Freenect2::openDevice(int idx, std::unique_ptr<PacketPipeline> pipeline)
{
  return impl_->openDevice(idx, std::move(pipeline));
}

Freenect2Device *Freenect2::openDevice(const std::string &serial, std::unique_ptr<PacketPipeline> pipeline)
{
  return impl_->openDevice(serial, std::move(pipeline));
}

Freenect2Device *Freenect2::openDefaultDevice(std::unique_ptr<PacketPipeline> pipeline)
{
  return impl_->openDevice(0, std::move(pipeline));
}

Freenect2Device *Freenect2::openDefaultDevice()
{
  return openDevice(0);
}

Freenect2Device *Freenect2::openDefaultDevice(const PacketPipeline *pipeline)
{
  return openDevice(0, pipeline);
}

Freenect2ReplayDevice::Freenect2ReplayDevice(Freenect2ReplayImpl *context, const std::vector<std::string>& frame_filenames, std::unique_ptr<const PacketPipeline> pipeline)
  :context_(context), pipeline_(std::move(pipeline)), frame_filenames_(frame_filenames), running_(false)
{
  size_t single_image = 512*424*11/8;
  buffer_size_ = 10 * single_image;
  pipeline_->getDepthPacketProcessor()->allocateBuffer(packet_, buffer_size_);
}

Freenect2ReplayDevice::~Freenect2ReplayDevice()
{
  close();
  context_->removeDevice(this);
}

std::string Freenect2ReplayDevice::getSerialNumber()
{
  // Reasonable assumption given it is a software serial for apps that display this
  return LIBFREENECT2_VERSION;
}

std::string Freenect2ReplayDevice::getFirmwareVersion()
{
  // Reasonable assumption given it is a software serial for apps that display this
  return LIBFREENECT2_VERSION;
}

Freenect2Device::ColorCameraParams Freenect2ReplayDevice::getColorCameraParams()
{
  return rgb_camera_params_;
}

Freenect2Device::IrCameraParams Freenect2ReplayDevice::getIrCameraParams()
{
  return ir_camera_params_;
}

void Freenect2ReplayDevice::setColorCameraParams(const Freenect2Device::ColorCameraParams &params)
{
  rgb_camera_params_ = params;
}

void Freenect2ReplayDevice::setIrCameraParams(const Freenect2Device::IrCameraParams &params)
{
  ir_camera_params_ = params;
  DepthPacketProcessor *proc = pipeline_->getDepthPacketProcessor();
  if (proc != nullptr)
  {
    IrCameraTables tables(params);
    proc->loadXZTables(tables.xtable.data(), tables.ztable.data());
    proc->loadLookupTable(tables.lut.data());
  }
}

void Freenect2ReplayDevice::setConfiguration(const Freenect2Device::Config &config)
{
  DepthPacketProcessor *proc = pipeline_->getDepthPacketProcessor();
  if (proc != nullptr)
    proc->setConfiguration(config);
}

void Freenect2ReplayDevice::setColorFrameListener(FrameListener* listener)
{
  RgbPacketProcessor* proc = pipeline_->getRgbPacketProcessor();
  if (proc != nullptr)
    proc->setFrameListener(listener);
}

void Freenect2ReplayDevice::setIrAndDepthFrameListener(FrameListener* listener)
{
  DepthPacketProcessor* proc = pipeline_->getDepthPacketProcessor();
  if (proc != nullptr)
    proc->setFrameListener(listener);
}

bool Freenect2ReplayDevice::open()
{
  LOG_INFO("opening...");

  // May add file checking or params loading

  return true;
}

bool Freenect2ReplayDevice::close()
{
  LOG_INFO("closing...");

  if(running_ == false)
  {
    LOG_INFO("already closed, doing nothing");
    return true;
  }

  if(running_ == true)
  {
    stop();
  }

  if(pipeline_->getRgbPacketProcessor() != nullptr)
    pipeline_->getRgbPacketProcessor()->setFrameListener(nullptr);

  if(pipeline_->getDepthPacketProcessor() != nullptr)
    pipeline_->getDepthPacketProcessor()->setFrameListener(nullptr);

  running_ = false;
  LOG_INFO("closed");
  return true;
}

bool Freenect2ReplayDevice::processRawFrame(Frame::Type type, Frame* frame)
{
  if (frame->format != Frame::Raw)
  {
    return false;
  }
  switch (type)
  {
  case Frame::Color:
    processRgbFrame(frame);
    break;
  case Frame::Depth:
    processDepthFrame(frame);
    break;
  default:
    return false;
  }
  return true;
}

void Freenect2ReplayDevice::processRgbFrame(Frame* frame)
{
  RgbPacket packet;
  
  packet.timestamp = frame->timestamp;
  packet.sequence = frame->sequence;
  packet.jpeg_buffer = frame->data;
  packet.jpeg_buffer_length = frame->bytes_per_pixel;
  packet.exposure = frame->exposure;
  packet.gain = frame->gain;
  packet.gamma = frame->gamma;

  pipeline_->getRgbPacketProcessor()->process(packet);
}

void Freenect2ReplayDevice::processDepthFrame(Frame* frame)
{
  DepthPacket packet;

  packet.timestamp = frame->timestamp;
  packet.sequence = frame->sequence;
  packet.buffer = frame->data;
  packet.buffer_length = frame->bytes_per_pixel;
 
  pipeline_->getDepthPacketProcessor()->process(packet);
}

void Freenect2ReplayDevice::loadP0Tables(unsigned char* buffer, size_t buffer_length)
{
  pipeline_->getDepthPacketProcessor()->loadP0TablesFromCommandResponse(buffer, buffer_length);
}

void Freenect2ReplayDevice::static_execute(void* arg)
{
  static_cast<Freenect2ReplayDevice*>(arg)->run();
}

bool Freenect2ReplayDevice::start()
{
  if (t_)
  {
    LOG_WARNING("replay already started, call stop() first");
    return false;
  }

  running_ = true;
  t_ = std::make_unique<std::thread>(static_execute, this);
  LOG_INFO("replay started");
  return running_;
}

bool Freenect2ReplayDevice::startStreams(bool enable_rgb, bool enable_depth)
{
  LOG_INFO("Freenect2ReplayDevice: starting: rgb: {}, depth: {}", enable_rgb, enable_depth);
  LOG_INFO("Freenect2ReplayDevice: unimplemented");
  return false;
}

bool Freenect2ReplayDevice::stop()
{
  if (!t_)
  {
    LOG_INFO("already stopped, doing nothing");
    return false;
  }

  running_ = false;
  t_->join();
  t_.reset();
  LOG_INFO("replay stopped");
  return true;
}

bool hasSuffix(const std::string& str, const std::string& suffix)
{
  if (str.length() < suffix.length())
    return false;
  
  return str.compare(str.length() - suffix.length(), suffix.length(), suffix) == 0;
}

bool parseFrameFilename(const std::string& frame_filename, size_t timestamp_sequence[2])
{
  LOG_DEBUG("parsing: {}", frame_filename);
  
  if (!hasSuffix(frame_filename, ".depth") &&
    !hasSuffix(frame_filename, ".jpg") &&
    !hasSuffix(frame_filename, ".jpeg"))
  {
    LOG_ERROR("wrong suffix in the filename; need .depth, .jpg, or .jpeg");
    return false;
  }
  
  // <prefix>_<timestamp>_<sequence>.<suffix>, read from the end: the prefix and its path may contain '_' and '.'
  const size_t dot = frame_filename.rfind('.');
  const size_t sequence_separator = frame_filename.rfind('_', dot);
  const size_t timestamp_separator = (sequence_separator == std::string::npos || sequence_separator == 0)
      ? std::string::npos
      : frame_filename.rfind('_', sequence_separator - 1);

  // The whole field has to be a number that fits the packet's 32 bits
  auto parse_field = [&frame_filename](size_t begin, size_t end, size_t &value)
  {
    const char *first = frame_filename.data() + begin;
    const char *last = frame_filename.data() + end;
    uint32_t number = 0;
    const auto [stopped_at, error] = std::from_chars(first, last, number);
    value = number;
    return error == std::errc() && stopped_at == last;
  };

  if(timestamp_separator == std::string::npos ||
     !parse_field(timestamp_separator + 1, sequence_separator, timestamp_sequence[0]) ||
     !parse_field(sequence_separator + 1, dot, timestamp_sequence[1]))
  {
    LOG_ERROR("could not extract timestamp or sequence");
    return false;
  }

  LOG_DEBUG("ts: {}, seq: {}", timestamp_sequence[0], timestamp_sequence[1]);

  if(timestamp_sequence[0] == 0)
  {
    LOG_WARNING("invalid timestamp");
    return false;
  }
  
  return true;
}

void Freenect2ReplayDevice::run()
{
  size_t timestamp_sequence[2] = {0};
    
  for (size_t i = 0; i < frame_filenames_.size() && running_; i++)
  {
    std::string frame = frame_filenames_[i];

    if(parseFrameFilename(frame, timestamp_sequence) == false)
    {
      LOG_ERROR("could not parse replay frame filename {}, skipping...", frame);
      continue;
    }

    if (hasSuffix(frame, ".depth"))
    {
      std::ifstream fd(frame, std::ios::binary);
      
      if(!fd)
      {
        LOG_ERROR("failed to open replay frame: {}, skipping...", frame);
        continue;
      }

      fd.seekg(0, std::ifstream::end);
      size_t length = fd.tellg();
      fd.seekg(0, std::ifstream::beg);

      if(length != buffer_size_)
      {
        LOG_ERROR("file length: {}exceeds depth image buffer size: {}; skipping...", length, buffer_size_);
        continue;
      }

      fd.read(reinterpret_cast<char*>(packet_.memory->data), length);
      if(!fd || (size_t)fd.gcount() != length)
      {
        LOG_ERROR("failed to read replay frame: {}: {} vs. {} bytes", frame, fd.gcount(), length);
        continue;
      }

      if(pipeline_->getDepthPacketProcessor()->ready())
      {
        packet_.timestamp = timestamp_sequence[0];
        packet_.sequence = timestamp_sequence[1];
        packet_.buffer = packet_.memory->data;
        packet_.buffer_length = length;

        pipeline_->getDepthPacketProcessor()->process(packet_);
        // process() is synchronous here, so the buffer is free again. It has to go back: the processor's pool
        // holds two, and the pipeline's stream parser keeps the other one.
        pipeline_->getDepthPacketProcessor()->releaseBuffer(packet_);
        pipeline_->getDepthPacketProcessor()->allocateBuffer(packet_, buffer_size_);
      }
      else
      {
        LOG_DEBUG("skipping a replay depth packet for {} as depth processor is not ready", frame);
      }
    }
  }
}

Freenect2Replay::Freenect2Replay() :
    impl_(std::make_unique<Freenect2ReplayImpl>())
{
}

Freenect2Replay::~Freenect2Replay()
{
}

Freenect2Device *Freenect2Replay::openDevice(const std::vector<std::string>& frame_filenames)
{
  return impl_->openDevice(frame_filenames, createDefaultPacketPipeline());
}

Freenect2Device *Freenect2Replay::openDevice(const std::vector<std::string>& frame_filenames, const PacketPipeline *pipeline)
{
  return impl_->openDevice(frame_filenames, std::unique_ptr<const PacketPipeline>(pipeline));
}

Freenect2Device *Freenect2Replay::openDevice(const std::vector<std::string>& frame_filenames, std::unique_ptr<PacketPipeline> pipeline)
{
  return impl_->openDevice(frame_filenames, std::move(pipeline));
}

Freenect2Device *Freenect2ReplayImpl::openDevice(const std::vector<std::string>& frame_filenames, std::unique_ptr<const PacketPipeline> pipeline)
{
  if (!pipeline)
  {
    LOG_ERROR("no packet pipeline given, is the one asked for built in?");
    return nullptr;
  }

  Freenect2ReplayDevice *device = new Freenect2ReplayDevice(this, frame_filenames, std::move(pipeline));
  addDevice(device);

  if(!device->open())
  {
    delete device;
    device = nullptr;
    LOG_ERROR("failed to instantiate a replay device!");
  }

  return device;
}

} /* namespace libfreenect2 */
