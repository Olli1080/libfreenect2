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

/** @file context_impl.cpp Finding and opening devices. Reaches the hardware only through usb::DeviceBus. */

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <thread>

#include <libfreenect2/context_impl.h>
#include <libfreenect2/device_impl.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/logging.h>

namespace libfreenect2
{

namespace
{

std::string describe(const usb::BusAddress &address, const std::string &error = {})
{
  std::string out = "@" + std::to_string(int(address.bus)) + ":" + std::to_string(int(address.device));
  if (!error.empty())
    out += " " + error;
  return out;
}

} /* namespace */

Freenect2Impl::Freenect2Impl(std::unique_ptr<usb::DeviceBus> bus, ResetCoordination reset_coordination) :
  bus_(std::move(bus)),
  reset_coordination_(std::move(reset_coordination)),
  has_device_enumeration_(false)
{
}

Freenect2Impl::~Freenect2Impl()
{
  // every device removes itself from devices_ while it is destroyed
  const std::vector<Freenect2DeviceImpl *> devices = devices_;
  for (auto device : devices)
    delete device;

  if (!devices_.empty())
    LOG_WARNING("after deleting all devices the internal device list should be empty!");
}

void Freenect2Impl::removeDevice(Freenect2DeviceImpl *device)
{
  auto it = std::find(devices_.begin(), devices_.end(), device);

  if (it != devices_.end())
    devices_.erase(it);
  else
    LOG_WARNING("tried to remove device, which is not in the internal device list!");
}

Freenect2DeviceImpl *Freenect2Impl::findOpenDevice(const usb::BusAddress &address) const
{
  for (auto device : devices_)
  {
    if (device->isAt(address))
      return device;
  }
  return nullptr;
}

void Freenect2Impl::clearDeviceEnumeration()
{
  // this does not affect opened devices
  enumerated_devices_.clear();
  has_device_enumeration_ = false;
}

void Freenect2Impl::enumerateDevices()
{
  LOG_INFO("enumerating devices...");

  for (auto &found : bus_->kinects())
  {
    const usb::BusAddress address = found->address();

    // prevent error if device is already open
    if (Freenect2DeviceImpl *open_device = findOpenDevice(address))
    {
      enumerated_devices_.push_back({found, open_device->getSerialNumber()});
      continue;
    }

    std::string error;
    std::unique_ptr<usb::BusConnection> connection = found->open(error);
    if (!connection)
    {
      LOG_ERROR("failed to open Kinect v2: {}", describe(address, error));
      continue;
    }

    const std::string serial = connection->serialNumber(error);
    if (serial.empty())
    {
      LOG_ERROR("failed to get serial number of Kinect v2: {}", describe(address, error));
      continue;
    }

    LOG_INFO("found valid Kinect v2 {} with serial {}", describe(address), serial);
    enumerated_devices_.push_back({found, serial});
  }

  has_device_enumeration_ = true;
  LOG_INFO("found {} devices", enumerated_devices_.size());
}

int Freenect2Impl::getNumDevices()
{
  if (!bus_->good())
    return 0;

  if (!has_device_enumeration_)
    enumerateDevices();

  return static_cast<int>(enumerated_devices_.size());
}

std::string Freenect2Impl::getDeviceSerialNumber(int idx)
{
  if (idx >= getNumDevices() || idx < 0)
    return {};

  return enumerated_devices_[idx].serial;
}

Freenect2Device *Freenect2Impl::openDevice(const std::string &serial, std::unique_ptr<const PacketPipeline> pipeline)
{
  const int num_devices = getNumDevices();
  for (int idx = 0; idx < num_devices; ++idx)
  {
    if (enumerated_devices_[idx].serial == serial)
      return openDevice(idx, std::move(pipeline));
  }

  return nullptr;
}

Freenect2Device *Freenect2Impl::openDevice(int idx, std::unique_ptr<const PacketPipeline> pipeline)
{
  return openDevice(idx, std::move(pipeline), Use());
}

Freenect2Device *Freenect2Impl::openDevice(int idx, std::unique_ptr<const PacketPipeline> pipeline, Use use)
{
  if (!pipeline)
  {
    LOG_ERROR("no packet pipeline given, is the one asked for built in?");
    return nullptr;
  }

  int num_devices = getNumDevices();

  if (idx < 0 || idx >= num_devices)
  {
    LOG_ERROR("requested device {} is not connected!", idx);
    return nullptr;
  }

  const EnumeratedDevice found = enumerated_devices_[idx]; // a copy: a reset may rebuild the list
  const usb::BusAddress address = found.device->address();

  if (Freenect2DeviceImpl *open_device = findOpenDevice(address))
  {
    LOG_WARNING("device {} is already be open!", describe(address));
    return open_device;
  }

  std::unique_ptr<usb::BusConnection> connection;
  std::string error;
  for (int i = 0; i < 10; i++)
  {
    connection = found.device->open(error);
    if (connection)
      break;

    LOG_INFO("device unavailable right now, retrying");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  if (!connection)
  {
    LOG_ERROR("failed to open Kinect v2: {}", describe(address, error));
    return nullptr;
  }

  if (!use)
  {
    // A reset is a real USB port-level reset, affecting the whole composite device. If freenect2_audio is using this
    // Kinect, resetting it would break that session (see device_reset_coordination.h).
    const bool reset_is_ours = reset_coordination_.claim(found.serial);
    use = Use(new std::string(found.serial), [release = reset_coordination_.release](const std::string *serial)
    {
      release(*serial);
      delete serial;
    });

    if (reset_is_ours)
    {
      usb::ResetResult result = usb::ResetResult::Ok;
      // LIBFREENECT2_NO_RESET=1 leaves the USB reset out, for transports that cannot carry it (USB/IP: the reset is
      // only emulated on the client side and the Kinect then no longer answers commands)
      if (std::getenv("LIBFREENECT2_NO_RESET") != nullptr)
        LOG_INFO("LIBFREENECT2_NO_RESET is set, not resetting the device");
      else
        result = connection->reset(error);
      reset_coordination_.complete(found.serial);

      if (result == usb::ResetResult::Reconnected)
      {
        // be a good citizen
        connection.reset();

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

        // re-open without reset, wherever it is in the list now
        for (int i = 0; i < static_cast<int>(enumerated_devices_.size()); ++i)
        {
          if (enumerated_devices_[i].serial == found.serial)
            return openDevice(i, std::move(pipeline), std::move(use));
        }
        LOG_ERROR("Kinect v2 {} did not come back after the reset", found.serial);
        return nullptr;
      }
      else if (result != usb::ResetResult::Ok)
      {
        LOG_ERROR("failed to reset Kinect v2: {}", describe(address, error));
        return nullptr;
      }
    }
  }

  Freenect2DeviceImpl *device = new Freenect2DeviceImpl(connection->makeTransport(), std::move(pipeline), found.serial,
                                                        [this](Freenect2DeviceImpl *closed) { removeDevice(closed); });
  device->holdWhileOpen(std::move(use));
  devices_.push_back(device);

  if (!device->open())
  {
    delete device;
    device = nullptr;

    LOG_ERROR("failed to open Kinect v2: {}", describe(address));
  }

  return device;
}

} /* namespace libfreenect2 */
