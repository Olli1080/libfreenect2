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

/** @file usb_device_transport.h The libusb implementation of DeviceTransport. */

#ifndef USB_DEVICE_TRANSPORT_H_
#define USB_DEVICE_TRANSPORT_H_

#include <memory>
#include <libusb.h>

#include <libfreenect2/protocol/command_transaction.h>
#include <libfreenect2/protocol/usb_control.h>
#include <libfreenect2/usb/device_transport.h>
#include <libfreenect2/usb/transfer_pool.h>

namespace libfreenect2
{
namespace usb
{

struct LibusbHandleDeleter
{
  void operator()(libusb_device_handle *handle) const
  {
    if (handle != nullptr)
      libusb_close(handle);
  }
};

struct LibusbDeviceDeleter
{
  void operator()(libusb_device *device) const
  {
    if (device != nullptr)
      libusb_unref_device(device);
  }
};

class UsbDeviceTransport : public DeviceTransport
{
public:
  /** Takes over one reference on `device` and the open `handle`. */
  UsbDeviceTransport(libusb_context *context, libusb_device *device, libusb_device_handle *handle);
  ~UsbDeviceTransport() noexcept override;

  protocol::ControlRequests &control() override;
  protocol::CommandChannel &commands() override;
  TransferStream &rgbStream() override;
  TransferStream &irStream() override;
  void allocateTransfers(const TransferSizes &sizes) override;
  void close() override;
  bool isSameDevice(libusb_device *other) const override;
  void *usbContext() const override;
  void *usbDeviceHandle() const override;

private:
  libusb_context *context_;
  std::unique_ptr<libusb_device, LibusbDeviceDeleter> device_;
  std::unique_ptr<libusb_device_handle, LibusbHandleDeleter> handle_;

  BulkTransferPool rgb_transfer_pool_;
  IsoTransferPool ir_transfer_pool_;

  protocol::UsbControl usb_control_;
  protocol::CommandTransaction command_tx_;
};

} /* namespace usb */
} /* namespace libfreenect2 */
#endif /* USB_DEVICE_TRANSPORT_H_ */
