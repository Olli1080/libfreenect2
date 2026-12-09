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

/** @file device_impl.cpp Control of a real device. Reaches the hardware only through usb::DeviceTransport. */

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <thread>

#include <libfreenect2/device_impl.h>
#include <libfreenect2/ir_camera_tables.h>
#include <libfreenect2/pipeline_factory.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/rgb_packet_processor.h>
#include <libfreenect2/protocol/command.h>
#include <libfreenect2/protocol/response.h>
#include <libfreenect2/logging.h>

namespace libfreenect2
{
using namespace libfreenect2::protocol;

Freenect2DeviceImpl::Freenect2DeviceImpl(std::unique_ptr<usb::DeviceTransport> transport, std::unique_ptr<const PacketPipeline> pipeline, const std::string &serial, DestroyedCallback on_destroyed) :
  state_(Created),
  has_usb_interfaces_(false),
  on_destroyed_(std::move(on_destroyed)),
  transport_(std::move(transport)),
  command_seq_(0),
  // The pipeline was heap-allocated non-const by whoever built it; const only marks the hand-over in the public API
  pipeline_(const_cast<PacketPipeline *>(pipeline.release())),
  serial_(serial),
  firmware_("<unknown>"),
  has_ir_camera_params_(false),
  has_depth_config_(false),
  ir_and_depth_listener_(nullptr)
{
  transport_->rgbStream().setCallback(pipeline_->getRgbPacketParser());
  transport_->irStream().setCallback(pipeline_->getIrPacketParser());
}

Freenect2DeviceImpl::~Freenect2DeviceImpl()
{
  close();
  if (on_destroyed_)
    on_destroyed_(this);
}

int Freenect2DeviceImpl::nextCommandSeq()
{
  return command_seq_++;
}

bool Freenect2DeviceImpl::isAt(const usb::BusAddress &address) const
{
  return state_ != Closed && transport_->isAt(address);
}

std::string Freenect2DeviceImpl::getSerialNumber()
{
  return serial_;
}

std::string Freenect2DeviceImpl::getFirmwareVersion()
{
  return firmware_;
}

Freenect2Device::ColorCameraParams Freenect2DeviceImpl::getColorCameraParams()
{
  return rgb_camera_params_;
}


Freenect2Device::IrCameraParams Freenect2DeviceImpl::getIrCameraParams()
{
  return ir_camera_params_;
}

void Freenect2DeviceImpl::setColorCameraParams(const Freenect2Device::ColorCameraParams &params)
{
  rgb_camera_params_ = params;
  has_own_color_camera_params_ = true;
}

void Freenect2DeviceImpl::setIrCameraParams(const Freenect2Device::IrCameraParams &params)
{
  has_own_ir_camera_params_ = true;
  applyIrCameraParams(params);
}

void Freenect2DeviceImpl::applyIrCameraParams(const Freenect2Device::IrCameraParams &params)
{
  ir_camera_params_ = params;
  has_ir_camera_params_ = true;
  DepthPacketProcessor *proc = pipeline_->getDepthPacketProcessor();
  if (proc != nullptr)
  {
    IrCameraTables tables(params);
    proc->loadXZTables(tables.xtable.data(), tables.ztable.data());
    proc->loadLookupTable(tables.lut.data());
  }
}

void Freenect2DeviceImpl::setConfiguration(const Freenect2Device::Config &config)
{
  depth_config_ = config;
  has_depth_config_ = true;
  DepthPacketProcessor *proc = pipeline_->getDepthPacketProcessor();
  if (proc != nullptr)
    proc->setConfiguration(config);
}

bool Freenect2DeviceImpl::replaceDepthPipeline(std::unique_ptr<PacketPipeline> pipeline)
{
  if (!pipeline || state_ == Closed)
    return false;

  // Everything the old processor was given before, in the order start() gives it
  auto prepare = [this](DepthPacketProcessor &proc)
  {
    proc.setFrameListener(ir_and_depth_listener_);
    if (has_depth_config_)
      proc.setConfiguration(depth_config_);
    if (has_ir_camera_params_)
    {
      IrCameraTables tables(ir_camera_params_);
      proc.loadXZTables(tables.xtable.data(), tables.ztable.data());
      proc.loadLookupTable(tables.lut.data());
    }
    if (!p0_tables_.empty())
      proc.loadP0TablesFromCommandResponse(p0_tables_.data(), p0_tables_.size());
  };

  if (!pipeline_->replaceDepthProcessor(*pipeline, prepare))
  {
    LOG_WARNING("depth backend is unusable, keeping `{}'", pipeline_->getDepthPacketProcessor()->name());
    return false;
  }

  LOG_INFO("depth backend is now `{}'", pipeline_->getDepthPacketProcessor()->name());
  return true;
}

bool Freenect2DeviceImpl::setDepthBackend(std::string_view name, int gpu_device_id)
{
  std::unique_ptr<PacketPipeline> pipeline = createPacketPipeline(name, gpu_device_id);
  if (!pipeline)
  {
    LOG_WARNING("`{}' pipeline is not available.", name);
    return false;
  }
  return replaceDepthPipeline(std::move(pipeline));
}

void Freenect2DeviceImpl::setDepthFrameStride(unsigned stride)
{
  pipeline_->setDepthFrameStride(stride);
}

bool Freenect2DeviceImpl::colorStreamEnabled() const
{
  return transport_->rgbStream().enabled();
}

bool Freenect2DeviceImpl::setColorStreamEnabled(bool enabled)
{
  if (state_ != Streaming)
    return false;
  if (enabled == transport_->rgbStream().enabled())
    return true;

  if (enabled)
  {
    LOG_INFO("submitting rgb transfers...");
    transport_->rgbStream().enableSubmission();
    if (!transport_->rgbStream().submit())
    {
      transport_->rgbStream().disableSubmission();
      return false;
    }
    return true;
  }

  LOG_INFO("canceling rgb transfers...");
  transport_->rgbStream().disableSubmission();
  transport_->rgbStream().cancel();
  return true;
}

void Freenect2DeviceImpl::setColorFrameListener(libfreenect2::FrameListener* rgb_frame_listener)
{
  // TODO: should only be possible, if not started
  if(pipeline_->getRgbPacketProcessor() != nullptr)
    pipeline_->getRgbPacketProcessor()->setFrameListener(rgb_frame_listener);
}

void Freenect2DeviceImpl::setIrAndDepthFrameListener(libfreenect2::FrameListener* ir_frame_listener)
{
  // TODO: should only be possible, if not started
  ir_and_depth_listener_ = ir_frame_listener;
  if(pipeline_->getDepthPacketProcessor() != nullptr)
    pipeline_->getDepthPacketProcessor()->setFrameListener(ir_frame_listener);
}

bool Freenect2DeviceImpl::sendSetting(const CommandBase &command, CommandChannel::Result &result,
                                      uint32_t deferred_status)
{
  // close() has released the libusb handle
  if (state_ == Closed)
  {
    LOG_WARNING("the device is closed, ignoring a setting");
    return false;
  }
  // The color camera runs only while the device streams, depth alone included. At other times it leaves a command
  // unanswered, and then the device takes no further command until it is opened anew, so start() fails.
  const bool color = command.maxResponseLength() == sizeof(ColorSettingResponse);
  if (color && state_ != Streaming)
  {
    LOG_WARNING("the device is not streaming, ignoring a color setting");
    return false;
  }
  if (!transport_->commands().execute(command, result))
    return false;

  // The camera answers a color setting with two status words, both 0 if it took the command
  if (color && result.size() >= sizeof(ColorSettingResponse))
  {
    const ColorSettingResponse *reply = reinterpret_cast<const ColorSettingResponse *>(result.data());
    const uint32_t list_status = reply->CommandListStatus, status = reply->Status; // packed, cannot be referenced
    if (deferred_status != 0 && status == deferred_status)
      LOG_INFO("the camera applies this color setting when the device is opened next");
    else if (list_status != 0 || status != 0)
    {
      LOG_WARNING("the camera rejected a color setting, status {:#x}/{:#x}", list_status, status);
      return false;
    }
  }
  return true;
}

bool Freenect2DeviceImpl::setColorAutoExposure(float exposure_compensation)
{
  // every command is sent, even after one has failed
  bool ok = setColorSetting(COLOR_SETTING_SET_ACS, 0u);
  ok = setColorSetting(COLOR_SETTING_SET_EXPOSURE_MODE, 0u) && ok;  // 0 == Fully auto
  return setColorSetting(COLOR_SETTING_SET_EXPOSURE_COMPENSATION, exposure_compensation) && ok;
}

bool Freenect2DeviceImpl::setColorSemiAutoExposure(float pseudo_exposure_time_ms)
{
  bool ok = setColorSetting(COLOR_SETTING_SET_ACS, 0u);
  ok = setColorSetting(COLOR_SETTING_SET_EXPOSURE_MODE, 3u) && ok;  // 3 == Semi-auto
  return setColorSetting(COLOR_SETTING_SET_EXPOSURE_TIME_MS, pseudo_exposure_time_ms) && ok;
}

bool Freenect2DeviceImpl::setColorManualExposure(float integration_time_ms, float analog_gain)
{
  bool ok = setColorSetting(COLOR_SETTING_SET_ACS, 0u);
  ok = setColorSetting(COLOR_SETTING_SET_EXPOSURE_MODE, 4u) && ok;  // 4 == Fully manual
  ok = setColorSetting(COLOR_SETTING_SET_INTEGRATION_TIME, integration_time_ms) && ok;
  return setColorSetting(COLOR_SETTING_SET_ANALOG_GAIN, analog_gain) && ok;
}

bool Freenect2DeviceImpl::setColorSetting(ColorSettingCommandType cmd, uint32_t value)
{
  CommandChannel::Result result;
  return sendSetting(ColorSettingCommand(cmd, value), result);
}

bool Freenect2DeviceImpl::setColorSetting(ColorSettingCommandType cmd, float value)
{
  CommandChannel::Result result;
  // A frame rate the camera has is answered with 0xffa instead of 0, one it does not have with 0xefa like other bad values
  const uint32_t deferred_status = cmd == COLOR_SETTING_SET_FRAME_RATE ? 0xffa : 0;
  return sendSetting(ColorSettingCommand(cmd, value), result, deferred_status);
}

std::optional<uint32_t> Freenect2DeviceImpl::tryGetColorSetting(ColorSettingCommandType cmd)
{
  CommandChannel::Result result;
  if (!sendSetting(ColorSettingCommand(cmd), result))
    return std::nullopt;
  if (result.size() < sizeof(ColorSettingResponse))
  {
    LOG_WARNING("failed to get color setting, response size {} too small, expected {}", result.size(), sizeof(ColorSettingResponse));
    return std::nullopt;
  }
  ColorSettingResponse const* data = reinterpret_cast<ColorSettingResponse const*>(result.data());
  return uint32_t(data->Data);
}

std::optional<float> Freenect2DeviceImpl::tryGetColorSettingFloat(ColorSettingCommandType cmd)
{
  const std::optional<uint32_t> data = tryGetColorSetting(cmd);
  if (!data)
    return std::nullopt;
  float out;
  memcpy(&out, &*data, sizeof(out));
  return out;
}

uint32_t Freenect2DeviceImpl::getColorSetting(ColorSettingCommandType cmd)
{
  return tryGetColorSetting(cmd).value_or(0u);
}

float Freenect2DeviceImpl::getColorSettingFloat(ColorSettingCommandType cmd)
{
  return tryGetColorSettingFloat(cmd).value_or(0.0f);
}

bool Freenect2DeviceImpl::setLedStatus(LedSettings led)
{
  CommandChannel::Result result;
  return sendSetting(LedSettingCommand(led), result);
}

bool Freenect2DeviceImpl::open()
{
  LOG_INFO("opening...");

  if(state_ != Created) return false;

  if(transport_->control().setConfiguration() != ControlRequests::Success) return false;
  if(!has_usb_interfaces_ && transport_->control().claimInterfaces() != ControlRequests::Success) return false;
  has_usb_interfaces_ = true;

  if(transport_->control().setIsochronousDelay() != ControlRequests::Success) return false;
  // TODO: always fails right now with error 6 - TRANSFER_OVERFLOW!
  //if(transport_->control().setPowerStateLatencies() != ControlRequests::Success) return false;
  if(transport_->control().setIrInterfaceState(ControlRequests::Disabled) != ControlRequests::Success) return false;
  if(transport_->control().enablePowerStates() != ControlRequests::Success) return false;
  if(transport_->control().setVideoTransferFunctionState(ControlRequests::Disabled) != ControlRequests::Success) return false;

  int max_iso_packet_size;
  if(transport_->control().getIrMaxIsoPacketSize(max_iso_packet_size) != ControlRequests::Success) return false;

  if(max_iso_packet_size < 0x8400)
  {
    LOG_ERROR("max iso packet size for endpoint 0x84 too small! (expected: {} got: {})", 0x8400, max_iso_packet_size);
    return false;
  }

  unsigned rgb_xfer_size = 0x4000;
  unsigned rgb_num_xfers = 20;
  unsigned ir_pkts_per_xfer = 8;
  unsigned ir_num_xfers = 60;

#if defined(__APPLE__)
  ir_pkts_per_xfer = 128;
  ir_num_xfers = 4;
#elif defined(_WIN32) || defined(__WIN32__) || defined(__WINDOWS__)
  // For multi-Kinect setup, there is a 64 fd limit on poll().
  rgb_xfer_size = 1048576;
  rgb_num_xfers = 3;
  ir_pkts_per_xfer = 64;
  ir_num_xfers = 8;
#endif

  const char *xfer_str;
  xfer_str = std::getenv("LIBFREENECT2_RGB_TRANSFER_SIZE");
  if(xfer_str) rgb_xfer_size = std::atoi(xfer_str);
  xfer_str = std::getenv("LIBFREENECT2_RGB_TRANSFERS");
  if(xfer_str) rgb_num_xfers = std::atoi(xfer_str);
  xfer_str = std::getenv("LIBFREENECT2_IR_PACKETS");
  if(xfer_str) ir_pkts_per_xfer = std::atoi(xfer_str);
  xfer_str = std::getenv("LIBFREENECT2_IR_TRANSFERS");
  if(xfer_str) ir_num_xfers = std::atoi(xfer_str);

  LOG_INFO("transfer pool sizes rgb: {}*{} ir: {}*{}*{}", rgb_num_xfers, rgb_xfer_size, ir_num_xfers, ir_pkts_per_xfer, max_iso_packet_size);
  transport_->allocateTransfers({rgb_num_xfers, rgb_xfer_size, ir_num_xfers, ir_pkts_per_xfer, static_cast<unsigned>(max_iso_packet_size)});

  state_ = Open;

  LOG_INFO("opened");

  return true;
}

bool Freenect2DeviceImpl::start()
{
  return startStreams(true, true);
}

bool Freenect2DeviceImpl::startStreams(bool enable_rgb, bool enable_depth)
{
  LOG_INFO("starting...");
  if(state_ != Open) return false;

  CommandChannel::Result serial_result, firmware_result, result;

  if (transport_->control().setVideoTransferFunctionState(ControlRequests::Enabled) != ControlRequests::Success) return false;

  if (!transport_->commands().execute(ReadFirmwareVersionsCommand(nextCommandSeq()), firmware_result)) return false;
  firmware_ = FirmwareVersionResponse(firmware_result).toString();

  if (!transport_->commands().execute(ReadHardwareInfoCommand(nextCommandSeq()), result)) return false;
  //The hardware version is currently useless.  It is only used to select the
  //IR normalization table, but we don't have that.

  if (!transport_->commands().execute(ReadSerialNumberCommand(nextCommandSeq()), serial_result)) return false;
  std::string new_serial = SerialNumberResponse(serial_result).toString();

  if(serial_ != new_serial)
    LOG_WARNING("serial number reported by libusb {} differs from serial number {} in device protocol! ", serial_, new_serial);

  if (!transport_->commands().execute(ReadDepthCameraParametersCommand(nextCommandSeq()), result)) return false;
  if (!has_own_ir_camera_params_)
    applyIrCameraParams(DepthCameraParamsResponse(result).toIrCameraParams());

  if (!transport_->commands().execute(ReadP0TablesCommand(nextCommandSeq()), result)) return false;
  p0_tables_.assign(result.data(), result.data() + result.size());
  if(pipeline_->getDepthPacketProcessor() != nullptr)
    pipeline_->getDepthPacketProcessor()->loadP0TablesFromCommandResponse(result.data(), result.size());

  if (!transport_->commands().execute(ReadRgbCameraParametersCommand(nextCommandSeq()), result)) return false;
  if (!has_own_color_camera_params_)
    rgb_camera_params_ = RgbCameraParamsResponse(result).toColorCameraParams();

  if (!transport_->commands().execute(SetModeEnabledWith0x00640064Command(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(SetModeDisabledCommand(nextCommandSeq()), result)) return false;

  int timeout = 50; // about 5 seconds (100ms x 50)
  for (uint32_t status = 0, last = 0; (status & 1) == 0 && 0 < timeout; last = status, timeout--)
  {
    if (!transport_->commands().execute(ReadStatus0x090000Command(nextCommandSeq()), result)) return false;
    status = Status0x090000Response(result).toNumber();
    if (status != last)
            LOG_DEBUG("status 0x090000: {}", status);
    if ((status & 1) == 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (timeout == 0)
    LOG_DEBUG("status 0x090000: timeout");

  if (!transport_->commands().execute(InitStreamsCommand(nextCommandSeq()), result)) return false;

  if (transport_->control().setIrInterfaceState(ControlRequests::Enabled) != ControlRequests::Success) return false;

  if (!transport_->commands().execute(ReadStatus0x090000Command(nextCommandSeq()), result)) return false;
    LOG_DEBUG("status 0x090000: {}", Status0x090000Response(result).toNumber());

  if (!transport_->commands().execute(SetStreamEnabledCommand(nextCommandSeq()), result)) return false;

  //transport_->commands().execute(Unknown0x47Command(nextCommandSeq()), result);
  //transport_->commands().execute(Unknown0x46Command(nextCommandSeq()), result);
/*
  transport_->commands().execute(SetModeEnabledCommand(nextCommandSeq()), result);
  transport_->commands().execute(SetModeDisabledCommand(nextCommandSeq()), result);

  transport_->control().setIrInterfaceState(ControlRequests::Enabled);

  transport_->commands().execute(SetModeEnabledWith0x00640064Command(nextCommandSeq()), result);
  transport_->commands().execute(ReadData0x26Command(nextCommandSeq()), result);
  transport_->commands().execute(ReadStatus0x100007Command(nextCommandSeq()), result);
  transport_->commands().execute(SetModeEnabledWith0x00500050Command(nextCommandSeq()), result);
  transport_->commands().execute(ReadData0x26Command(nextCommandSeq()), result);
  transport_->commands().execute(ReadStatus0x100007Command(nextCommandSeq()), result);
  transport_->commands().execute(ReadData0x26Command(nextCommandSeq()), result);
  transport_->commands().execute(ReadData0x26Command(nextCommandSeq()), result);
*/
  if (enable_rgb)
  {
    LOG_INFO("submitting rgb transfers...");
    transport_->rgbStream().enableSubmission();
    if (!transport_->rgbStream().submit()) return false;
  }

  if (enable_depth)
  {
    LOG_INFO("submitting depth transfers...");
    transport_->irStream().enableSubmission();
    if (!transport_->irStream().submit()) return false;
  }

  state_ = Streaming;
  LOG_INFO("started");
  return true;
}

bool Freenect2DeviceImpl::stop()
{
    LOG_INFO("stopping...");

  if(state_ != Streaming)
  {
    LOG_INFO("already stopped, doing nothing");
    return false;
  }

  if (transport_->rgbStream().enabled())
  {
    LOG_INFO("canceling rgb transfers...");
    transport_->rgbStream().disableSubmission();
    transport_->rgbStream().cancel();
  }

  if (transport_->irStream().enabled())
  {
    LOG_INFO("canceling depth transfers...");
    transport_->irStream().disableSubmission();
    transport_->irStream().cancel();
  }

  if (transport_->control().setIrInterfaceState(ControlRequests::Disabled) != ControlRequests::Success) return false;

  CommandChannel::Result result;
  if (!transport_->commands().execute(SetModeEnabledWith0x00640064Command(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(SetModeDisabledCommand(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(StopCommand(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(SetStreamDisabledCommand(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(SetModeEnabledCommand(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(SetModeDisabledCommand(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(SetModeEnabledCommand(nextCommandSeq()), result)) return false;
  if (!transport_->commands().execute(SetModeDisabledCommand(nextCommandSeq()), result)) return false;

  if (transport_->control().setVideoTransferFunctionState(ControlRequests::Disabled) != ControlRequests::Success) return false;

  state_ = Open;
  LOG_INFO("stopped");
  return true;
}

bool Freenect2DeviceImpl::close()
{
  LOG_INFO("closing...");

  if(state_ == Closed)
  {
    LOG_INFO("already closed, doing nothing");
    return true;
  }

#ifdef __APPLE__
  /* Kinect will disappear on Mac OS X regardless during close().
   * Painstaking effort could not determine the root cause.
   * See https://github.com/OpenKinect/libfreenect2/issues/539
   *
   * Shut down Kinect explicitly on Mac and wait a fixed time.
   */
  closeDevice(true);
#else
  closeDevice(false); // Protonect can restart instantly without restarting the Kinect
#endif
  return true;
}

bool Freenect2DeviceImpl::reboot()
{
  LOG_INFO("rebooting...");

  if(state_ == Closed)
  {
    LOG_WARNING("the device is closed, cannot reboot it");
    return false;
  }

  if(!closeDevice(true))
    return false;

  // As after every close, the Kinect is off the bus for a moment, and an enumeration right now would not find it
  std::this_thread::sleep_for(std::chrono::seconds(1));
  return true;
}

bool Freenect2DeviceImpl::closeDevice(bool restart)
{
  if(state_ == Streaming)
    stop();

  CommandChannel::Result result;
  transport_->commands().execute(SetModeEnabledWith0x00640064Command(nextCommandSeq()), result);
  transport_->commands().execute(SetModeDisabledCommand(nextCommandSeq()), result);

  bool restarting = true;
  if(restart)
  {
    // This command actually reboots the device and makes it disappear for 3 seconds
    restarting = transport_->commands().execute(ShutdownCommand(nextCommandSeq()), result);
    if(restarting)
      std::this_thread::sleep_for(std::chrono::seconds(4));
    else
      LOG_ERROR("failed to tell the Kinect to restart");
  }

  if(pipeline_->getRgbPacketProcessor() != nullptr)
    pipeline_->getRgbPacketProcessor()->setFrameListener(nullptr);

  if(pipeline_->getDepthPacketProcessor() != nullptr)
    pipeline_->getDepthPacketProcessor()->setFrameListener(nullptr);

  if(has_usb_interfaces_)
  {
    LOG_INFO("releasing usb interfaces...");

    transport_->control().releaseInterfaces();
    has_usb_interfaces_ = false;
  }

  LOG_INFO("deallocating usb transfer pools...");
  transport_->rgbStream().deallocate();
  transport_->irStream().deallocate();

  LOG_INFO("closing usb device...");

  transport_->close();
  held_while_open_.reset();

  state_ = Closed;
  LOG_INFO("closed");
  return restarting;
}

void *Freenect2DeviceImpl::getUsbContext()
{
  return transport_->usbContext();
}

void *Freenect2DeviceImpl::getUsbDeviceHandle()
{
  return transport_->usbDeviceHandle();
}

} /* namespace libfreenect2 */
