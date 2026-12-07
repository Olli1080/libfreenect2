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

/** @file libusb_bus.cpp The libusb implementation of DeviceBus. */

#include <libfreenect2/usb/libusb_bus.h>

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/logging.h>
#include <libfreenect2/usb/usb_device_transport.h>

namespace libfreenect2
{
namespace usb
{

namespace
{

std::string writeLibusbError(int result)
{
  return std::string(libusb_error_name(result)) + " " + libusb_strerror((libusb_error)result);
}

class LibusbConnection : public BusConnection
{
public:
  LibusbConnection(libusb_context *context, libusb_device *device, libusb_device_handle *handle, uint8_t serial_index) :
    context_(context),
    device_(libusb_ref_device(device)),
    handle_(handle),
    serial_index_(serial_index)
  {
  }

  std::string serialNumber(std::string &error) override
  {
    unsigned char buffer[1024];
    int r = libusb_get_string_descriptor_ascii(handle_.get(), serial_index_, buffer, sizeof(buffer));
    if (r > LIBUSB_SUCCESS)
      return std::string(reinterpret_cast<char *>(buffer), size_t(r));

    error = writeLibusbError(r);
    return {};
  }

  ResetResult reset(std::string &error) override
  {
    int r = libusb_reset_device(handle_.get());
    if (r == LIBUSB_SUCCESS)
      return ResetResult::Ok;

    error = writeLibusbError(r);
    // From libusb documentation:
    // "If the reset fails, the descriptors change, or the previous state
    // cannot be restored, the device will appear to be disconnected and
    // reconnected. This means that the device handle is no longer valid (you
    // should close it) and rediscover the device. A return code of
    // LIBUSB_ERROR_NOT_FOUND indicates when this is the case."
    return r == LIBUSB_ERROR_NOT_FOUND ? ResetResult::Reconnected : ResetResult::Failed;
  }

  std::unique_ptr<DeviceTransport> makeTransport() override
  {
    // the transport owns its own device ref, independent of the enumeration list
    libusb_ref_device(device_.get());
    return std::make_unique<UsbDeviceTransport>(context_, device_.get(), handle_.release());
  }

private:
  libusb_context *context_;
  std::unique_ptr<libusb_device, LibusbDeviceDeleter> device_;
  std::unique_ptr<libusb_device_handle, LibusbHandleDeleter> handle_; // closed before the device ref is dropped
  uint8_t serial_index_;
};

class LibusbDevice : public BusDevice
{
public:
  /** Takes over one reference on `device`. */
  LibusbDevice(libusb_context *context, libusb_device *device, uint8_t serial_index) :
    context_(context),
    device_(device),
    serial_index_(serial_index)
  {
  }

  BusAddress address() const override
  {
    return {libusb_get_bus_number(device_.get()), libusb_get_device_address(device_.get())};
  }

  std::unique_ptr<BusConnection> open(std::string &error) override
  {
    libusb_device_handle *handle = nullptr;
    int r = libusb_open(device_.get(), &handle);
    if (r != LIBUSB_SUCCESS)
    {
      error = writeLibusbError(r);
      return nullptr;
    }
    return std::make_unique<LibusbConnection>(context_, device_.get(), handle, serial_index_);
  }

private:
  libusb_context *context_;
  std::unique_ptr<libusb_device, LibusbDeviceDeleter> device_;
  uint8_t serial_index_;
};

} /* namespace */

LibusbBus::LibusbBus(void *usb_context) :
  context_(reinterpret_cast<libusb_context *>(usb_context), LibusbContextDeleter{usb_context == nullptr}),
  good_(false)
{
#ifdef __linux__
  if (libusb_get_version()->nano < 10952)
  {
    LOG_ERROR("Your libusb does not support large iso buffer!");
    return;
  }
#endif

  if (usb_context == nullptr)
  {
    libusb_context *ctx = nullptr;
    int r = libusb_init(&ctx);
    if (r != 0)
    {
      LOG_ERROR("failed to create usb context: {}", writeLibusbError(r));
      return;
    }

    context_ = std::unique_ptr<libusb_context, LibusbContextDeleter>(ctx, LibusbContextDeleter{true});

#if defined(_WIN32) || defined (__WIN32__) || defined(__WINDOWS__)
    (void)libusb_set_option(context_.get(), LIBUSB_OPTION_USE_USBDK);
#endif
  }

  event_loop_.start(context_.get());
  good_ = true;
}

LibusbBus::~LibusbBus()
{
  if (good_)
    event_loop_.stop();
}

bool LibusbBus::good() const
{
  return good_;
}

std::vector<std::shared_ptr<BusDevice>> LibusbBus::kinects()
{
  std::vector<std::shared_ptr<BusDevice>> found;

  libusb_device **device_list = nullptr;
  int num_devices = static_cast<int>(libusb_get_device_list(context_.get(), &device_list));
  if (num_devices < 0)
  {
    LOG_ERROR("failed to list usb devices: {}", writeLibusbError(num_devices));
    return found;
  }

  LOG_INFO("{} usb devices connected", num_devices);

  for (int idx = 0; idx < num_devices; ++idx)
  {
    libusb_device *dev = device_list[idx];
    libusb_device_descriptor dev_desc;
    (void)libusb_get_device_descriptor(dev, &dev_desc); // this is always successful

    if (dev_desc.idVendor == Freenect2Device::VendorId && (dev_desc.idProduct == Freenect2Device::ProductId || dev_desc.idProduct == Freenect2Device::ProductIdPreview))
      found.push_back(std::make_shared<LibusbDevice>(context_.get(), dev, dev_desc.iSerialNumber));
    else
      libusb_unref_device(dev);
  }

  libusb_free_device_list(device_list, 0);
  return found;
}

} /* namespace usb */
} /* namespace libfreenect2 */
