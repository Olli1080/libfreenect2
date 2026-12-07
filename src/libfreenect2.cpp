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
#include <libusb.h>
#include <limits>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/pipeline_factory.h>

#include <libfreenect2/usb/event_loop.h>
#include <libfreenect2/usb/usb_device_transport.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/rgb_packet_processor.h>
#include <libfreenect2/device_impl.h>
#include <libfreenect2/ir_camera_tables.h>
#include <libfreenect2/logging.h>
#include <libfreenect2/threading.h>
#include <libfreenect2/device_reset_coordination.h>

namespace libfreenect2
{
using namespace libfreenect2;
using namespace libfreenect2::usb;

static std::string writeLibusbError(int result)
{
  return std::string(libusb_error_name(result)) + " " + libusb_strerror((libusb_error)result);
}

struct LibusbContextDeleter
{
  bool managed;

  void operator()(libusb_context *ctx) const
  {
    if (managed && ctx != nullptr)
      libusb_exit(ctx);
  }
};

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

  void setColorAutoExposure(float exposure_compensation) override {}
  void setColorSemiAutoExposure(float pseudo_exposure_time_ms) override {}
  void setColorManualExposure(float integration_time_ms, float analog_gain) override {}
  void setColorSetting(ColorSettingCommandType cmd, uint32_t value) override {}
  void setColorSetting(ColorSettingCommandType cmd, float value) override {}
  uint32_t getColorSetting(ColorSettingCommandType cmd) override { return 0u; }
  float getColorSettingFloat(ColorSettingCommandType cmd) override { return 0.0f; }
  void setLedStatus(LedSettings led) override {}

  bool open();

  bool start() override;
  bool startStreams(bool rgb, bool depth) override;
  bool stop() override;
  bool close() override;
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

  Freenect2Device::IrCameraParams ir_camera_params_;
  Freenect2Device::ColorCameraParams rgb_camera_params_;
};

static std::string printBusAndDevice(libusb_device *dev, int status = 0)
{
  std::string out = "@" + std::to_string(int(libusb_get_bus_number(dev))) + ":" + std::to_string(int(libusb_get_device_address(dev)));
  if (status)
    out += " " + writeLibusbError(status);
  return out;
}

/** Freenect2 device storage and control. */
class Freenect2Impl
{
private:
  bool managed_usb_context_;
  std::unique_ptr<libusb_context, LibusbContextDeleter> usb_context_;
  EventLoop usb_event_loop_;
public:
  struct UsbDeviceWithSerial
  {
    std::unique_ptr<libusb_device, LibusbDeviceDeleter> dev;
    std::string serial;
  };
  typedef std::vector<UsbDeviceWithSerial> UsbDeviceVector;
  typedef std::vector<Freenect2DeviceImpl *> DeviceVector;

  bool has_device_enumeration_;
  UsbDeviceVector enumerated_devices_;
  DeviceVector devices_;

  bool initialized;

  libusb_context *getUsbContext() const { return usb_context_.get(); }

  Freenect2Impl(void *usb_context) :
    managed_usb_context_(usb_context == nullptr),
    usb_context_(reinterpret_cast<libusb_context *>(usb_context), LibusbContextDeleter{usb_context == nullptr}),
    has_device_enumeration_(false),
    initialized(false)
  {
#ifdef __linux__
    if (libusb_get_version()->nano < 10952)
    {
      LOG_ERROR("Your libusb does not support large iso buffer!");
      return;
    }
#endif

    if(managed_usb_context_)
    {
      libusb_context *ctx = nullptr;
      int r = libusb_init(&ctx);
      if(r != 0)
      {
        LOG_ERROR("failed to create usb context: {}", writeLibusbError(r));
        return;
      }

      usb_context_ = std::unique_ptr<libusb_context, LibusbContextDeleter>(ctx, LibusbContextDeleter{true});

#if defined(_WIN32) || defined (__WIN32__) || defined(__WINDOWS__)
      (void)libusb_set_option(usb_context_.get(), LIBUSB_OPTION_USE_USBDK);
#endif
    }

    usb_event_loop_.start(usb_context_.get());
    initialized = true;
  }

  ~Freenect2Impl() noexcept
  {
    if (!initialized)
      return;

    clearDevices();
    clearDeviceEnumeration();

    usb_event_loop_.stop();
  }

  void addDevice(Freenect2DeviceImpl *device)
  {
    if (!initialized)
      return;

    devices_.emplace_back(device);
  }

  void removeDevice(Freenect2DeviceImpl *device)
  {
    if (!initialized)
      return;

    auto it = std::find(devices_.begin(), devices_.end(), device);

    if(it != devices_.end())
    {
      devices_.erase(it);
    }
    else
    {
      LOG_WARNING("tried to remove device, which is not in the internal device list!");
    }
  }

  bool tryGetDevice(libusb_device *usb_device, Freenect2DeviceImpl **device)
  {
    if (!initialized)
      return false;

    for(auto dev : devices_)
    {
      if(dev->isSameUsbDevice(usb_device))
      {
        *device = dev;
        return true;
      }
    }

    return false;
  }

  void clearDevices()
  {
    if (!initialized)
      return;

    DeviceVector devices(devices_.begin(), devices_.end());

    for(auto dev : devices)
    {
      delete dev;
    }

    if(!devices_.empty())
    {
            LOG_WARNING("after deleting all devices the internal device list should be empty!");
    }
  }

  void clearDeviceEnumeration()
  {
    if (!initialized)
      return;

    // enumerated device refs are released by the unique_ptr members, this should not affect opened devices
    enumerated_devices_.clear();
    has_device_enumeration_ = false;
  }

  void enumerateDevices()
  {
    if (!initialized)
      return;

    LOG_INFO("enumerating devices...");
    libusb_device **device_list;
    int num_devices = libusb_get_device_list(usb_context_.get(), &device_list);

    LOG_INFO("{} usb devices connected", num_devices);

    for(int idx = 0; idx < num_devices; ++idx)
    {
      libusb_device *dev = device_list[idx];
      libusb_device_descriptor dev_desc;

      int r = libusb_get_device_descriptor(dev, &dev_desc); // this is always successful

      if(dev_desc.idVendor == Freenect2Device::VendorId && (dev_desc.idProduct == Freenect2Device::ProductId || dev_desc.idProduct == Freenect2Device::ProductIdPreview))
      {
        Freenect2DeviceImpl *freenect2_dev;

        // prevent error if device is already open
        if(tryGetDevice(dev, &freenect2_dev))
        {
          UsbDeviceWithSerial dev_with_serial;
          dev_with_serial.dev.reset(dev);
          dev_with_serial.serial = freenect2_dev->getSerialNumber();

          enumerated_devices_.emplace_back(std::move(dev_with_serial));
          continue;
        }

        libusb_device_handle *dev_handle;
        r = libusb_open(dev, &dev_handle);

        if(r == LIBUSB_SUCCESS)
        {
          unsigned char buffer[1024];
          r = libusb_get_string_descriptor_ascii(dev_handle, dev_desc.iSerialNumber, buffer, sizeof(buffer));
          // keep the ref until determined not kinect
          std::unique_ptr<libusb_device, LibusbDeviceDeleter> dev_ref(dev);
          libusb_close(dev_handle);

          if(r > LIBUSB_SUCCESS)
          {
              UsbDeviceWithSerial dev_with_serial;
              dev_with_serial.dev = std::move(dev_ref);
              dev_with_serial.serial = std::string(reinterpret_cast<char *>(buffer), size_t(r));
              LOG_INFO("found valid Kinect v2 {} with serial {}", printBusAndDevice(dev), dev_with_serial.serial);
            // valid Kinect v2
            enumerated_devices_.push_back(std::move(dev_with_serial));
          }
          else
          {
                          LOG_ERROR("failed to get serial number of Kinect v2: {}", printBusAndDevice(dev, r));
          }
          continue;
        }
                  LOG_ERROR("failed to open Kinect v2: {}", printBusAndDevice(dev, r));
      }
      libusb_unref_device(dev);
    }

    libusb_free_device_list(device_list, 0);
    has_device_enumeration_ = true;

        LOG_INFO("found {} devices", enumerated_devices_.size());
  }

  int getNumDevices()
  {
    if (!initialized)
      return 0;

    if(!has_device_enumeration_)
      enumerateDevices();
    
    return enumerated_devices_.size();
  }

  Freenect2Device *openDevice(int idx, std::unique_ptr<const PacketPipeline> factory, bool attempting_reset);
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
    impl_(std::make_unique<Freenect2Impl>(usb_context))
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
  if (!impl_->initialized)
    return {};
  if (idx >= impl_->getNumDevices() || idx < 0)
    return {};

  return impl_->enumerated_devices_[idx].serial;
}

std::string Freenect2::getDefaultDeviceSerialNumber()
{
  return getDeviceSerialNumber(0);
}

Freenect2Device *Freenect2::openDevice(int idx)
{
  return impl_->openDevice(idx, createDefaultPacketPipeline(), true);
}

Freenect2Device *Freenect2::openDevice(int idx, const PacketPipeline *pipeline)
{
  return impl_->openDevice(idx, std::unique_ptr<const PacketPipeline>(pipeline), true);
}

Freenect2Device *Freenect2Impl::openDevice(int idx, std::unique_ptr<const PacketPipeline> pipeline, bool attempting_reset)
{
  int num_devices = getNumDevices();
  Freenect2DeviceImpl *device = nullptr;

  if(idx >= num_devices)
  {
    LOG_ERROR("requested device {} is not connected!", idx);

    return device;
  }

  Freenect2Impl::UsbDeviceWithSerial &dev = enumerated_devices_[idx];
  libusb_device_handle *dev_handle = nullptr;

  if(tryGetDevice(dev.dev.get(), &device))
  {
    LOG_WARNING("device {} is already be open!", printBusAndDevice(dev.dev.get()));

    return device;
  }

  int r = LIBUSB_ERROR_OTHER;
  for (int i = 0; i < 10; i++)
  {
    r = libusb_open(dev.dev.get(), &dev_handle);
    if(r == LIBUSB_SUCCESS)
      break;
    
    LOG_INFO("device unavailable right now, retrying");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  if(r != LIBUSB_SUCCESS)
  {
    LOG_ERROR("failed to open Kinect v2: {}", printBusAndDevice(dev.dev.get(), r));

    return device;
  }

  std::unique_ptr<libusb_device_handle, LibusbHandleDeleter> dev_handle_ptr(dev_handle);

  // LIBFREENECT2_NO_RESET=1 leaves the USB reset out, for transports that cannot carry it (USB/IP: the reset is only
  // emulated on the client side and the Kinect then no longer answers commands)
  if(attempting_reset && std::getenv("LIBFREENECT2_NO_RESET") != nullptr)
  {
    LOG_INFO("LIBFREENECT2_NO_RESET is set, not resetting the device");
    attempting_reset = false;
  }

  if(attempting_reset)
  {
    // A libusb_reset_device() call is a real USB port-level reset, affecting
    // the whole composite device -- if freenect2_audio has already opened
    // and claimed the mic array's interfaces in this process, resetting
    // again here would break that session (see device_reset_coordination.h
    // for the full story). claimDeviceResetResponsibility() ensures only
    // one of core/audio actually performs the reset per process; if audio
    // got there first, we skip our own reset and proceed straight to
    // opening, since the device has already been reset for us.
    if(claimDeviceResetResponsibility())
    {
      r = libusb_reset_device(dev_handle_ptr.get());
      deviceResetComplete();
    }
    else
    {
      r = LIBUSB_SUCCESS;
    }

    if(r == LIBUSB_ERROR_NOT_FOUND)
    {
      // From libusb documentation:
      // "If the reset fails, the descriptors change, or the previous state
      // cannot be restored, the device will appear to be disconnected and
      // reconnected. This means that the device handle is no longer valid (you
      // should close it) and rediscover the device. A return code of
      // LIBUSB_ERROR_NOT_FOUND indicates when this is the case."

      // be a good citizen
      dev_handle_ptr.reset();

      // HACK: wait for the planets to align... (When the reset fails it may
      // take a short while for the device to show up on the bus again. In the
      // absence of hotplug support, we just wait a little. If this code path
      // is followed there will already be a delay opening the device fully so
      // adding a little more is tolerable.)
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));

      // reenumerate devices
      LOG_INFO("re-enumerating devices after reset");
      clearDeviceEnumeration();
      enumerateDevices();

      // re-open without reset
      return openDevice(idx, std::move(pipeline), false);
    }
    else if(r != LIBUSB_SUCCESS)
    {
      LOG_ERROR("failed to reset Kinect v2: {}", printBusAndDevice(dev.dev.get(), r));

      return device;
    }
  }

  // the device owns its own device ref, independent of the enumeration list
  libusb_ref_device(dev.dev.get());
  auto transport = std::make_unique<UsbDeviceTransport>(usb_context_.get(), dev.dev.get(), dev_handle_ptr.release());
  device = new Freenect2DeviceImpl(std::move(transport), std::move(pipeline), dev.serial,
                                   [this](Freenect2DeviceImpl *closed) { removeDevice(closed); });
  addDevice(device);

  if(!device->open())
  {
    delete device;
    device = nullptr;

    LOG_ERROR("failed to open Kinect v2: {}", printBusAndDevice(dev.dev.get()));
  }

  return device;
}

Freenect2Device *Freenect2::openDevice(const std::string &serial)
{
  std::unique_ptr<const PacketPipeline> pipeline = createDefaultPacketPipeline();

  int num_devices = impl_->getNumDevices();
  for(int idx = 0; idx < num_devices; ++idx)
  {
    if(impl_->enumerated_devices_[idx].serial == serial)
      return impl_->openDevice(idx, std::move(pipeline), true);
  }

  return nullptr;
}

Freenect2Device *Freenect2::openDevice(const std::string &serial, const PacketPipeline *pipeline)
{
  std::unique_ptr<const PacketPipeline> p(pipeline);

  int num_devices = impl_->getNumDevices();
  for(int idx = 0; idx < num_devices; ++idx)
  {
    if(impl_->enumerated_devices_[idx].serial == serial)
      return impl_->openDevice(idx, std::move(p), true);
  }

  return nullptr;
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

Freenect2Device *Freenect2ReplayImpl::openDevice(const std::vector<std::string>& frame_filenames, std::unique_ptr<const PacketPipeline> pipeline)
{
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
