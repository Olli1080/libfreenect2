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

/** @file device_impl.h Control of a real device: its states, command sequences and settings. */

#ifndef DEVICE_IMPL_H_
#define DEVICE_IMPL_H_

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/usb/device_transport.h>

namespace libfreenect2
{

/** Freenect2 device implementation. */
class Freenect2DeviceImpl : public Freenect2Device
{
public:
  /** Called at the end of the destructor, so that the context can forget the device. */
  using DestroyedCallback = std::function<void(Freenect2DeviceImpl *)>;

private:
  enum State
  {
    Created,
    Open,
    Streaming,
    Closed
  };

  State state_;
  bool has_usb_interfaces_;

  DestroyedCallback on_destroyed_;
  std::shared_ptr<const void> held_while_open_; // declared before transport_: released after it is closed
  std::unique_ptr<usb::DeviceTransport> transport_; // declared before pipeline_: the pipeline is destroyed first
  int command_seq_;

  std::unique_ptr<PacketPipeline> pipeline_;
  std::string serial_, firmware_;
  Freenect2Device::IrCameraParams ir_camera_params_{};
  Freenect2Device::ColorCameraParams rgb_camera_params_{};

  // Set by the application: start() does not replace these with the factory values
  bool has_own_ir_camera_params_ = false;
  bool has_own_color_camera_params_ = false;

  /** Take the IR parameters and load the tables derived from them into the depth processor. */
  void applyIrCameraParams(const Freenect2Device::IrCameraParams &params);

  // State a replacement depth processor has to be given, see replaceDepthPipeline()
  bool has_ir_camera_params_;
  bool has_depth_config_;
  Freenect2Device::Config depth_config_;
  FrameListener *ir_and_depth_listener_;
  std::vector<unsigned char> p0_tables_;

  /** Send a command that changes or reads a setting, unless the device is closed.
   * @param deferred_status Status a color setting gets that the camera takes but applies later, 0 if it has none. */
  bool sendSetting(const protocol::CommandBase &command, protocol::CommandChannel::Result &result,
                   uint32_t deferred_status = 0);

  /** Close an open device, telling the Kinect to restart if asked to.
   * @return false only if the restart could not be requested; the device is closed either way. */
  bool closeDevice(bool restart);
public:
  Freenect2DeviceImpl(std::unique_ptr<usb::DeviceTransport> transport, std::unique_ptr<const PacketPipeline> pipeline, const std::string &serial, DestroyedCallback on_destroyed = nullptr);
  ~Freenect2DeviceImpl() override;

  bool isAt(const usb::BusAddress &address) const;

  /** Keep `object` until the device is closed. */
  void holdWhileOpen(std::shared_ptr<const void> object) { held_while_open_ = std::move(object); }

  std::string getSerialNumber() override;
  std::string getFirmwareVersion() override;

  Freenect2Device::ColorCameraParams getColorCameraParams() override;
  Freenect2Device::IrCameraParams getIrCameraParams() override;
  void setColorCameraParams(const Freenect2Device::ColorCameraParams &params) override;
  void setIrCameraParams(const Freenect2Device::IrCameraParams &params) override;
  void setConfiguration(const Freenect2Device::Config &config) override;
  bool replaceDepthPipeline(std::unique_ptr<PacketPipeline> pipeline) override;
  bool setDepthBackend(std::string_view name, int gpu_device_id) override;
  void setDepthFrameStride(unsigned stride) override;
  bool setColorStreamEnabled(bool enabled) override;
  bool colorStreamEnabled() const override;

  int nextCommandSeq();

  bool open();

  void setColorFrameListener(libfreenect2::FrameListener* rgb_frame_listener) override;
  void setIrAndDepthFrameListener(libfreenect2::FrameListener* ir_frame_listener) override;
  bool setColorAutoExposure(float exposure_compensation = 0) override;
  bool setColorSemiAutoExposure(float pseudo_exposure_time_ms) override;
  bool setColorManualExposure(float integration_time_ms, float analog_gain) override;
  using Freenect2Device::setColorSetting; // keep the overloads for plain numbers visible
  bool setColorSetting(ColorSettingCommandType cmd, uint32_t value) override;
  bool setColorSetting(ColorSettingCommandType cmd, float value) override;
  std::optional<uint32_t> tryGetColorSetting(ColorSettingCommandType cmd) override;
  std::optional<float> tryGetColorSettingFloat(ColorSettingCommandType cmd) override;
  uint32_t getColorSetting(ColorSettingCommandType cmd) override;
  float getColorSettingFloat(ColorSettingCommandType cmd) override;
  bool setLedStatus(LedSettings led) override;
  bool start() override;
  bool startStreams(bool rgb, bool depth) override;
  bool stop() override;
  bool close() override;
  bool reboot() override;
  void *getUsbContext() override;
  void *getUsbDeviceHandle() override;
};

} /* namespace libfreenect2 */
#endif /* DEVICE_IMPL_H_ */
