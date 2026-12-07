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

/** @file device_bus.h What finding and opening devices needs from USB.
 *
 * Freenect2Impl uses only these interfaces. LibusbBus implements them with libusb; tests substitute their own.
 */

#ifndef DEVICE_BUS_H_
#define DEVICE_BUS_H_

#include <memory>
#include <string>
#include <vector>

#include <libfreenect2/usb/device_transport.h>

namespace libfreenect2
{
namespace usb
{

enum class ResetResult
{
  Ok,
  Reconnected, ///< the device dropped off the bus and has to be searched again
  Failed
};

/** A device that has been opened, but not set up. Destroying it closes it, unless makeTransport() took it over. */
class BusConnection
{
public:
  virtual ~BusConnection() noexcept = default;

  /** Empty, with `error` set, if it cannot be read. */
  virtual std::string serialNumber(std::string &error) = 0;

  /** USB port reset of the whole device. */
  virtual ResetResult reset(std::string &error) = 0;

  /** Turn this connection into the transport of a device. */
  virtual std::unique_ptr<DeviceTransport> makeTransport() = 0;
};

/** A Kinect v2 found on the bus. */
class BusDevice
{
public:
  virtual ~BusDevice() noexcept = default;

  virtual BusAddress address() const = 0;

  /** nullptr, with `error` set, if it cannot be opened. */
  virtual std::unique_ptr<BusConnection> open(std::string &error) = 0;
};

class DeviceBus
{
public:
  virtual ~DeviceBus() noexcept = default;

  /** False if USB could not be initialized. */
  virtual bool good() const = 0;

  /** The Kinect v2 devices connected right now. */
  virtual std::vector<std::shared_ptr<BusDevice>> kinects() = 0;
};

} /* namespace usb */
} /* namespace libfreenect2 */
#endif /* DEVICE_BUS_H_ */
