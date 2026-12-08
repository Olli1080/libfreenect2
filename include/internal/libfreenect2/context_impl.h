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

/** @file context_impl.h Finding, opening and keeping track of devices: what is behind Freenect2. */

#ifndef CONTEXT_IMPL_H_
#define CONTEXT_IMPL_H_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/usb/device_bus.h>

namespace libfreenect2
{

class Freenect2DeviceImpl;

/** Who resets a device: the functions of device_reset_coordination.h, replaceable for tests. */
struct ResetCoordination
{
  std::function<bool(const std::string &serial)> claim;
  std::function<void(const std::string &serial)> complete;
  std::function<void(const std::string &serial)> release;
};

class Freenect2Impl
{
public:
  Freenect2Impl(std::unique_ptr<usb::DeviceBus> bus, ResetCoordination reset_coordination);
  ~Freenect2Impl() noexcept;

  /** Forget what was found; the next query searches again. */
  void clearDeviceEnumeration();

  /** Searches the bus, unless that has happened already. */
  int getNumDevices();

  std::string getDeviceSerialNumber(int idx);

  Freenect2Device *openDevice(int idx, std::unique_ptr<const PacketPipeline> pipeline);
  Freenect2Device *openDevice(const std::string &serial, std::unique_ptr<const PacketPipeline> pipeline);

private:
  struct EnumeratedDevice
  {
    std::shared_ptr<usb::BusDevice> device;
    std::string serial;
  };

  /** Marks a device as used by this context; the end of its lifetime releases it. */
  using Use = std::shared_ptr<const void>;

  /** `use` is set when the device has been claimed and reset already. */
  Freenect2Device *openDevice(int idx, std::unique_ptr<const PacketPipeline> pipeline, Use use);

  void enumerateDevices();
  Freenect2DeviceImpl *findOpenDevice(const usb::BusAddress &address) const;
  void removeDevice(Freenect2DeviceImpl *device);

  std::unique_ptr<usb::DeviceBus> bus_; // declared first: the devices need it until they are gone
  ResetCoordination reset_coordination_;
  bool has_device_enumeration_;
  std::vector<EnumeratedDevice> enumerated_devices_;
  std::vector<Freenect2DeviceImpl *> devices_;
};

} /* namespace libfreenect2 */
#endif /* CONTEXT_IMPL_H_ */
