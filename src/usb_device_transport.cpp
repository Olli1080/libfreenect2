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

/** @file usb_device_transport.cpp The libusb implementation of DeviceTransport. */

#include <libfreenect2/usb/usb_device_transport.h>

namespace libfreenect2
{
namespace usb
{

UsbDeviceTransport::UsbDeviceTransport(libusb_context *context, libusb_device *device, libusb_device_handle *handle) :
  context_(context),
  device_(device),
  handle_(handle),
  rgb_transfer_pool_(handle, 0x83),
  ir_transfer_pool_(handle, 0x84),
  usb_control_(handle),
  command_tx_(handle, 0x81, 0x02)
{
}

UsbDeviceTransport::~UsbDeviceTransport() = default;

protocol::ControlRequests &UsbDeviceTransport::control()
{
  return usb_control_;
}

protocol::CommandChannel &UsbDeviceTransport::commands()
{
  return command_tx_;
}

TransferStream &UsbDeviceTransport::rgbStream()
{
  return rgb_transfer_pool_;
}

TransferStream &UsbDeviceTransport::irStream()
{
  return ir_transfer_pool_;
}

void UsbDeviceTransport::allocateTransfers(const TransferSizes &sizes)
{
  rgb_transfer_pool_.allocate(sizes.rgb_num_transfers, sizes.rgb_transfer_size);
  ir_transfer_pool_.allocate(sizes.ir_num_transfers, sizes.ir_packets_per_transfer, sizes.ir_packet_size);
}

void UsbDeviceTransport::close()
{
  handle_.reset();
  device_.reset();
}

bool UsbDeviceTransport::isSameDevice(libusb_device *other) const
{
  if (device_ == nullptr)
    return false;

  return libusb_get_bus_number(device_.get()) == libusb_get_bus_number(other)
      && libusb_get_device_address(device_.get()) == libusb_get_device_address(other);
}

void *UsbDeviceTransport::usbContext() const
{
  return context_;
}

void *UsbDeviceTransport::usbDeviceHandle() const
{
  return handle_.get();
}

} /* namespace usb */
} /* namespace libfreenect2 */
