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

/** @file device_transport.h What the device control needs from the USB connection.
 *
 * Freenect2DeviceImpl talks to the Kinect only through these interfaces. UsbDeviceTransport implements them with
 * libusb; tests substitute their own, so the device control runs without a Kinect.
 */

#ifndef DEVICE_TRANSPORT_H_
#define DEVICE_TRANSPORT_H_

#include <cstdint>
#include <vector>

#include <libfreenect2/data_callback.h>
#include <libfreenect2/protocol/command.h>

namespace libfreenect2
{
namespace protocol
{

/** Sends a command to the device and receives its response. */
class CommandChannel
{
public:
  typedef std::vector<unsigned char> Result;

  virtual ~CommandChannel() noexcept = default;

  virtual bool execute(const CommandBase& command, Result& result) = 0;
};

/** The control requests that set up the device's interfaces and power states. */
class ControlRequests
{
public:
  enum State
  {
    Enabled,
    Disabled
  };

  enum ResultCode
  {
    Success,
    Error
  };

  virtual ~ControlRequests() noexcept = default;

  virtual ResultCode getIrMaxIsoPacketSize(int &size) = 0;

  virtual ResultCode setConfiguration() = 0;
  virtual ResultCode claimInterfaces() = 0;
  virtual ResultCode releaseInterfaces() = 0;

  virtual ResultCode setIsochronousDelay() = 0;
  virtual ResultCode enablePowerStates() = 0;

  // enable/suspend 1. Interface Association
  virtual ResultCode setVideoTransferFunctionState(State state) = 0;

  // enable/disable 2. Interface using alternate setting
  virtual ResultCode setIrInterfaceState(State state) = 0;
};

} /* namespace protocol */

namespace usb
{

/** Where a device sits on the bus. */
struct BusAddress
{
  uint8_t bus;
  uint8_t device;
};

/** One incoming stream of USB transfers. */
class TransferStream
{
public:
  virtual ~TransferStream() noexcept = default;

  virtual void setCallback(DataCallback *callback) = 0;
  virtual void enableSubmission() = 0;
  virtual void disableSubmission() = 0;
  virtual bool enabled() const = 0;
  virtual bool submit() = 0;
  virtual void cancel() = 0;
  virtual void deallocate() = 0;
};

struct TransferSizes
{
  unsigned rgb_num_transfers;
  unsigned rgb_transfer_size;
  unsigned ir_num_transfers;
  unsigned ir_packets_per_transfer;
  unsigned ir_packet_size;
};

/** An open USB connection to one Kinect. */
class DeviceTransport
{
public:
  virtual ~DeviceTransport() noexcept = default;

  virtual protocol::ControlRequests &control() = 0;
  virtual protocol::CommandChannel &commands() = 0;
  virtual TransferStream &rgbStream() = 0;
  virtual TransferStream &irStream() = 0;

  virtual void allocateTransfers(const TransferSizes &sizes) = 0;

  /** Close the connection to the device. */
  virtual void close() = 0;

  /** Whether this connection goes to the device at `address`. False once closed. */
  virtual bool isAt(const BusAddress &address) const = 0;

  /** libusb_context*, see Freenect2Device::getUsbContext(). */
  virtual void *usbContext() const = 0;

  /** libusb_device_handle*, nullptr once closed. */
  virtual void *usbDeviceHandle() const = 0;
};

} /* namespace usb */
} /* namespace libfreenect2 */
#endif /* DEVICE_TRANSPORT_H_ */
