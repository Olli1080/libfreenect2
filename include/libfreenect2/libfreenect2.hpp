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

/** @file libfreenect2.hpp Header file of the Freenect2 library. */

#ifndef LIBFREENECT2_HPP_
#define LIBFREENECT2_HPP_

#include <libfreenect2/config.h>
#include <libfreenect2/frame_listener.hpp>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/color_settings.h>
#include <libfreenect2/led_settings.h>
#include <libfreenect2/depth_processor_config.h>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include <memory>

namespace libfreenect2
{

/** @defgroup device Initialization and Device Control
 * Find, open, and control Kinect v2 devices. */
///@{

/** Device control. */
class LIBFREENECT2_API Freenect2Device
{
public:
  static const unsigned int VendorId = 0x045E;
  static const unsigned int ProductId = 0x02D8;
  static const unsigned int ProductIdPreview = 0x02C4;

  /** Color camera calibration parameters.
   * Kinect v2 includes factory preset values for these parameters. They are used in Registration.
   */
  struct ColorCameraParams
  {
    /** @name Intrinsic parameters */
    ///@{
    float fx; ///< Focal length x (pixel)
    float fy; ///< Focal length y (pixel)
    float cx; ///< Principal point x (pixel)
    float cy; ///< Principal point y (pixel)
    ///@}

    /** @name Extrinsic parameters
     * These parameters are used in [a formula](https://github.com/OpenKinect/libfreenect2/issues/41#issuecomment-72022111) to map coordinates in the
     * depth camera to the color camera.
     *
     * They cannot be used for matrix transformation.
     */
    ///@{
    float shift_d, shift_m;

    float mx_x3y0; // xxx
    float mx_x0y3; // yyy
    float mx_x2y1; // xxy
    float mx_x1y2; // yyx
    float mx_x2y0; // xx
    float mx_x0y2; // yy
    float mx_x1y1; // xy
    float mx_x1y0; // x
    float mx_x0y1; // y
    float mx_x0y0; // 1

    float my_x3y0; // xxx
    float my_x0y3; // yyy
    float my_x2y1; // xxy
    float my_x1y2; // yyx
    float my_x2y0; // xx
    float my_x0y2; // yy
    float my_x1y1; // xy
    float my_x1y0; // x
    float my_x0y1; // y
    float my_x0y0; // 1
    ///@}
  };

  /** IR camera intrinsic calibration parameters.
   * Kinect v2 includes factory preset values for these parameters. They are used in depth image decoding, and Registration.
   */
  struct IrCameraParams
  {
    float fx; ///< Focal length x (pixel)
    float fy; ///< Focal length y (pixel)
    float cx; ///< Principal point x (pixel)
    float cy; ///< Principal point y (pixel)
    float k1; ///< Radial distortion coefficient, 1st-order
    float k2; ///< Radial distortion coefficient, 2nd-order
    float k3; ///< Radial distortion coefficient, 3rd-order
    float p1; ///< Tangential distortion coefficient
    float p2; ///< Tangential distortion coefficient
  };

  /** Configuration of depth processing. */
  typedef DepthProcessorConfig Config;

  virtual ~Freenect2Device() noexcept = default;

  virtual std::string getSerialNumber() = 0;
  virtual std::string getFirmwareVersion() = 0;

  /** Get current color parameters.
   * @copydetails ColorCameraParams
   */
  virtual ColorCameraParams getColorCameraParams() = 0;

  /** Get current depth parameters.
   * @copydetails IrCameraParams
   */
  virtual IrCameraParams getIrCameraParams() = 0;

  /** Replace factory preset color camera parameters.
   * We do not have a clear understanding of the meaning of the parameters right now.
   * You probably want to leave it as it is.
   * What is set here is kept by start() and startStreams(), see start().
   */
  virtual void setColorCameraParams(const ColorCameraParams &params) = 0;

  /** Replace factory preset depth camera parameters.
   * This decides accuracy in depth images. You are recommended to provide calibrated values.
   * What is set here is kept by start() and startStreams(), see start().
   */
  virtual void setIrCameraParams(const IrCameraParams &params) = 0;

  /** Configure depth processing. */
  virtual void setConfiguration(const Config &config) = 0;

  /** Replace the depth backend (for example Vulkan by CPU) while the device stays open.
   *
   * Works while streaming: the USB transfers keep running and a frame or two may be missed. The previous
   * backend is destroyed, so a GPU backend releases its GPU resources. The listener, the configuration and
   * the calibration tables carry over to the new backend.
   *
   * Only the depth processor of `pipeline` is used, its color part is discarded. Call it from the thread that
   * controls the device, not at the same time as start(), stop() or close(). Replay devices do not support it.
   *
   * @param pipeline A new PacketPipeline, see createPacketPipeline(). It is always freed.
   * @return true if ok, false if the backend is unusable (for example no GPU); the previous backend stays active.
   */
  [[nodiscard]] virtual bool replaceDepthPipeline(std::unique_ptr<PacketPipeline> pipeline) = 0;

  /** Replace the depth backend by name, see replaceDepthPipeline() and pipeline_factory.h.
   * @param name Canonical name or alias of a registered pipeline, e.g. "cpu" or "vk".
   * @param gpu_device_id GPU for backends that use one, -1 for the default.
   */
  [[nodiscard]] virtual bool setDepthBackend(std::string_view name, int gpu_device_id = -1) = 0;

  /** Process only every n-th depth frame and drop the others before any processing. 1 processes all, 0 none.
   * IR frames come from the same data and follow. The USB stream itself stays at 30 fps.
   * May be called at any time.
   */
  virtual void setDepthFrameStride(unsigned stride) = 0;

  /** Turn the color stream on or off while the device is streaming (after startStreams()).
   * Off, no color data is read from the USB connection and nothing is decoded: the JPEG decoding of 1920x1080 frames is
   * the expensive part. Depth and IR go on undisturbed. startStreams(rgb = true) starts with it on, startStreams(false, ...)
   * leaves it off. A color frame listener must be set.
   *
   * @return true if the stream is in the requested state afterwards, false if the device is not streaming or the USB
   *         transfers cannot be started.
   */
  [[nodiscard]] virtual bool setColorStreamEnabled(bool enabled) = 0;

  /** Whether color transfers are submitted right now. */
  virtual bool colorStreamEnabled() const = 0;

  /** Provide your listener to receive color frames. */
  virtual void setColorFrameListener(FrameListener* rgb_frame_listener) = 0;

  /** Provide your listener to receive IR and depth frames. */
  virtual void setIrAndDepthFrameListener(FrameListener* ir_frame_listener) = 0;

  /** Sets the RGB camera to fully automatic exposure setting.
   * Exposure compensation: negative value gives an underexposed image,
   * positive gives an overexposed image.
   * 
   * @param exposure_compensation Exposure compensation, range [-2.0, 2.0]
   * @return false if the device could not be told, see setColorSetting().
   */
  virtual bool setColorAutoExposure(float exposure_compensation = 0) = 0;

  /** Sets a flicker-free exposure time of the RGB camera in pseudo-ms, value in range [0.0, 640] ms.
   * The actual frame integration time is set to a multiple of fluorescent light period
   * that is shorter than the requested time e.g. requesting 16 ms will set 10 ms
   * in Australia (100Hz light flicker), 8.33 ms in USA (120Hz light flicker).
   * The gain is automatically set to compensate for the reduced integration time,
   * as if the gain was set to 1.0 and the integration time was the requested value.
   *
   * Requesting less than a single fluorescent light period will set the integration time
   * to the requested value, so the image brightness will flicker.
   *
   * To set the shortest non-flickering integration period for any country, simply set
   * a pseudo-exposure time of between (10.0, 16.667) ms, which will automatically drop
   * the integration time to 10 or 8.3 ms depending on country, while setting the analog
   * gain control to a brighter value.
   * 
   * @param pseudo_exposure_time_ms Pseudo-exposure time in milliseconds, range (0.0, 66.0+]
   */
  virtual bool setColorSemiAutoExposure(float pseudo_exposure_time_ms) = 0;

  /** Manually set true exposure time and analog gain of the RGB camera.
   * The camera cuts values outside the ranges off without an error. What it uses is in Frame::exposure and
   * Frame::gamma of the color frames.
   * @param integration_time_ms True shutter time in milliseconds. At most the duration of a frame: about 33 ms while
   *        the camera runs at 30 frames per second, 66 ms at 15. This keeps the rate the camera has at that moment.
   * @param analog_gain Analog gain, range [1.0, 6.4], rounded down to the next step of 32/n with a whole number n
   */
  virtual bool setColorManualExposure(float integration_time_ms, float analog_gain) = 0;

  /** Set an individual setting value of the RGB camera.
   * The color camera can only be told while the device streams: after start() and before stop(), with or without the
   * color stream. This holds for the exposure functions above and for reading settings, too.
   * Settings stay in the camera after close(), also across the USB reset of opening it again.
   *
   * COLOR_SETTING_SET_FRAME_RATE, 15 or 30, differs: the camera runs at the new rate only from the next open on,
   * though COLOR_SETTING_GET_FRAME_RATE reports it at once. Without it, the automatic exposure goes down from 30 to 15
   * frames per second in dim light. Once a rate has been written it no longer does, until reboot() or power off.
   * @return false if the device is not streaming, the command could not be exchanged with it, or the camera rejected
   *         it. The camera does not reject everything that makes no sense, such as a value of the wrong type.
   */
  virtual bool setColorSetting(ColorSettingCommandType cmd, uint32_t value) = 0;
  virtual bool setColorSetting(ColorSettingCommandType cmd, float value) = 0;

  /** For plain numbers, as in `setColorSetting(cmd, 0)`: an integer is sent as float to the settings that take one,
   * see colorSettingTakesFloat(), and as integer to the others. */
  bool setColorSetting(ColorSettingCommandType cmd, int value)
  {
    return colorSettingTakesFloat(cmd) ? setColorSetting(cmd, static_cast<float>(value))
                                       : setColorSetting(cmd, static_cast<uint32_t>(value));
  }
  bool setColorSetting(ColorSettingCommandType cmd, double value) { return setColorSetting(cmd, static_cast<float>(value)); }

  /** Read an individual setting value of the RGB camera.
   * @return no value if the device is not streaming, does not answer, or rejects the command.
   */
  virtual std::optional<uint32_t> tryGetColorSetting(ColorSettingCommandType cmd) = 0;
  virtual std::optional<float> tryGetColorSettingFloat(ColorSettingCommandType cmd) = 0;

  /** Like tryGetColorSetting(), but 0 where that has no value. */
  virtual uint32_t getColorSetting(ColorSettingCommandType cmd) = 0;
  virtual float getColorSettingFloat(ColorSettingCommandType cmd) = 0;

  /** Set the settings of a Kinect LED.
   * @param led Settings for a single LED.
   * @return false if the device is closed or the command could not be exchanged with it.
   */
  virtual bool setLedStatus(LedSettings led) = 0;

  /** Start data processing with both RGB and depth streams.
   * Set the frame listeners before this call, not while the device is streaming.
   *
   * Starting a real device reads its factory camera parameters, for color and IR
   * each unless setColorCameraParams() or setIrCameraParams() has set them. To get
   * the factory values back, close the device and open it again. The same applies
   * to startStreams().
   *
   * FrameListener will receive frames when the device is running.
   *
   * @return true if ok, false if error.
   */
  [[nodiscard]] virtual bool start() = 0;

  /** Start data processing with or without some streams.
   * FrameListener will receive enabled frames when the device is running.
   * With both defaults this is equivalent to start().
   *
   * @param rgb Whether to enable RGB stream.
   * @param depth Whether to enable depth stream.
   * @return true if ok, false if error.
   */
  [[nodiscard]] virtual bool startStreams(bool rgb = true, bool depth = true) = 0;

  /** Stop data processing. Best-effort; the return value is informational
   * and safe to ignore.
   *
   * @return true if ok, false if error.
   */
  virtual bool stop() = 0;

  /** Shut down the device. Best-effort; the return value is informational
   * and safe to ignore.
   *
   * @return true if ok, false if error.
   */
  virtual bool close() = 0;

  /** Restart the Kinect itself, which puts the color camera's frame rate back to its behaviour after power on.
   * The device is closed afterwards. To use the Kinect again, call Freenect2::enumerateDevices() and open it anew,
   * best by its serial number. Blocks for about 5 seconds, until the Kinect is back.
   *
   * The Kinect leaves the USB bus for that time, so everything else using it loses it: stop audio capture first.
   *
   * @return false if the device was closed already, could not be told, or is a replay device.
   */
  virtual bool reboot() = 0;

  /** For use by companion libraries that need to share this device's
   * already-open USB session rather than opening their own (e.g.
   * freenect2_audio's AudioCapture(Freenect2Device*) constructor) --
   * on Windows with the UsbDk backend, only one open session per physical
   * device is permitted at all, so a second independent libusb_open() to
   * the same device fails outright. Returned as an opaque pointer so this
   * header does not need to depend on libusb.h; callers that need it cast
   * back to libusb_context*. Returns nullptr for a replay device (no real
   * USB device backs it). Not part of the stable application-facing API.
   */
  virtual void *getUsbContext() = 0;

  /** @see getUsbContext(). Opaque libusb_device_handle*; nullptr for a
   * replay device. */
  virtual void *getUsbDeviceHandle() = 0;
};

class Freenect2Impl;

/**
 * Library context to find and open devices.
 *
 * You will first find existing devices by calling enumerateDevices().
 *
 * Then you can openDevice() and control the devices with returned Freenect2Device object.
 *
 * You may open devices with custom PacketPipeline, preferably handed over as std::unique_ptr, for example
 * `openDevice(serial, createPacketPipeline("cpu"))`.
 * After passing a PacketPipeline object to libfreenect2 do not use or free the object,
 * libfreenect2 will take care. If openDevice() fails the PacketPipeline object will get
 * deleted. A new PacketPipeline object has to be created each time a device is opened.
 * Without a pipeline (`nullptr`, as createPacketPipeline() returns for an unknown name)
 * no device is opened.
 */
class LIBFREENECT2_API Freenect2
{
public:
  /**
   * @param usb_context If the libusb context is provided,
   * Freenect2 will use it instead of creating one.
   */
  Freenect2(void *usb_context = nullptr);
  virtual ~Freenect2() noexcept;

  /** Must be called before doing anything else.
   * @return Number of devices, 0 if none
   */
  [[nodiscard]] int enumerateDevices();

  /**
   * @param idx Device index
   * @return Device serial number, or empty if the index is invalid.
   */
  std::string getDeviceSerialNumber(int idx);

  /**
   * @return Device serial number, or empty if no device exists.
   */
  std::string getDefaultDeviceSerialNumber();

  /** Open device by index with default pipeline.
   * @param idx Index number. The index-to-device mapping is not stable across
   *   enumerateDevices() calls; prefer openDevice(serial) for anything that
   *   needs to reopen a specific sensor.
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDevice(int idx);

  /** Open device by index.
   * @param idx Index number. See openDevice(int) about index stability.
   * @param factory New PacketPipeline instance. This is always automatically freed.
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDevice(int idx, const PacketPipeline *factory);
  [[nodiscard]] Freenect2Device *openDevice(int idx, std::unique_ptr<PacketPipeline> pipeline);

  /** Open device by serial number with default pipeline.
   * @param serial Serial number
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDevice(const std::string &serial);

  /** Open device by serial number.
   * @param serial Serial number
   * @param factory New PacketPipeline instance. This is always automatically freed.
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDevice(const std::string &serial, const PacketPipeline *factory);
  [[nodiscard]] Freenect2Device *openDevice(const std::string &serial, std::unique_ptr<PacketPipeline> pipeline);

  /** Open the first device with default pipeline.
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDefaultDevice();

  /** Open the first device.
   * @param factory New PacketPipeline instance. This is always automatically freed.
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDefaultDevice(const PacketPipeline *factory);
  [[nodiscard]] Freenect2Device *openDefaultDevice(std::unique_ptr<PacketPipeline> pipeline);
private:
  std::unique_ptr<Freenect2Impl> impl_;

  /* Disable copy and assignment constructors */
  Freenect2(const Freenect2&);
  Freenect2& operator=(const Freenect2&);
};

class Freenect2ReplayImpl;

/**
 * Library context to create and open replay devices.
 *
 * Call openDevice() and control the device with the returned Freenect2ReplayDevice object.
 */
class LIBFREENECT2_API Freenect2Replay
{
public:
  /**
   * Creates the context.
   */
  Freenect2Replay();
  virtual ~Freenect2Replay() noexcept;

  /** Open a device by a collection of stored frame filenames with default pipeline.
   * See filename format below.
   * @param frame_filenames A list of filenames for stored frames.
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDevice(const std::vector<std::string>& frame_filenames);

  /** Open device by a collection of stored frame filenames with the specified pipeline.
   * File names non-compliant with the filename format will be skipped.
   * Filename format: <prefix>_<timestamp>_<sequence>.<suffix>
   *  <prefix> - a string of the filename, anything
   *  <timestamp> -- packet timestamp as in pipeline packets
   *  <sequence> -- frame sequence number in the packet
   *  <suffix> -- .depth, .jpg, or .jpeg (case sensitive)
   * @param frame_filenames A list of filenames for stored frames.
   * @param factory New PacketPipeline instance. This is always automatically freed.
   * @return New device object, or NULL on failure
   */
  [[nodiscard]] Freenect2Device *openDevice(const std::vector<std::string>& frame_filenames, const PacketPipeline *factory);
  [[nodiscard]] Freenect2Device *openDevice(const std::vector<std::string>& frame_filenames, std::unique_ptr<PacketPipeline> pipeline);

private:
  std::unique_ptr<Freenect2ReplayImpl> impl_;

  /* Disable copy and assignment constructors */
  Freenect2Replay(const Freenect2Replay&);
  Freenect2Replay& operator=(const Freenect2Replay&);
};

///@}
} /* namespace libfreenect2 */
#endif /* LIBFREENECT2_HPP_ */
