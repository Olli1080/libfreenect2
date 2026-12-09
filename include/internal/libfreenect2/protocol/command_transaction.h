/*
 * This file is part of the OpenKinect Project. http://www.openkinect.org
 *
 * Copyright (c) 2011 individual OpenKinect contributors. See the CONTRIB file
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

#ifndef COMMAND_TRANSACTION_H_
#define COMMAND_TRANSACTION_H_

#include <cstdint>
#include <cstring>
#include <vector>
#include <libusb.h>
#include <libfreenect2/protocol/command.h>
#include <libfreenect2/usb/device_transport.h>

namespace libfreenect2
{
namespace protocol
{

class CommandTransaction : public CommandChannel
{
public:
  static const int ResponseCompleteLength = 16;
  static const uint32_t ResponseCompleteMagic = 0x0A6FE000;

  CommandTransaction(libusb_device_handle *handle, int inbound_endpoint, int outbound_endpoint);
  ~CommandTransaction() noexcept override;

  bool execute(const CommandBase& command, Result& result) override;

  /** What the 16 byte "response complete" packet says. */
  struct ResponseComplete
  {
    bool valid = false;        ///< it has the right length and magic
    bool sequence_ok = false;  ///< it answers the command with this sequence number
    uint32_t status = 0;       ///< 0 if the device accepted the command
  };

  /** Reads a response complete packet: magic, sequence number, status, reserved. */
  static ResponseComplete parseResponseComplete(const Result& packet, uint32_t sequence)
  {
    ResponseComplete parsed;
    if (packet.size() != ResponseCompleteLength)
      return parsed;

    uint32_t words[4];
    std::memcpy(words, packet.data(), sizeof(words));
    if (words[0] != ResponseCompleteMagic)
      return parsed;

    parsed.valid = true;
    parsed.sequence_ok = words[1] == sequence;
    parsed.status = words[2];
    return parsed;
  }

private:
  libusb_device_handle *handle_;
  int inbound_endpoint_, outbound_endpoint_, timeout_;
  Result response_complete_result_;

  bool send(const CommandBase& command);

  bool receive(Result& result, uint32_t min_length);

};

} /* namespace protocol */
} /* namespace libfreenect2 */
#endif /* COMMAND_TRANSACTION_H_ */
