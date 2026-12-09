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

/** @file command_transaction.cpp Protocol transactions for device. */

#include <libfreenect2/protocol/command_transaction.h>
#include <libfreenect2/logging.h>

#include <cstring>
#include <string>

namespace libfreenect2
{
namespace protocol
{

static std::string writeLibusbError(int result)
{
  return std::string(libusb_error_name(result)) + " " + libusb_strerror((libusb_error)result);
}
CommandTransaction::CommandTransaction(libusb_device_handle *handle, int inbound_endpoint, int outbound_endpoint) :
  handle_(handle),
  inbound_endpoint_(inbound_endpoint),
  outbound_endpoint_(outbound_endpoint),
  timeout_(1000)
{
}

CommandTransaction::~CommandTransaction() {}

bool CommandTransaction::execute(const CommandBase& command, Result& result)
{
  result.resize(command.maxResponseLength());
  response_complete_result_.resize(ResponseCompleteLength);

  // send command
  if (!send(command))
    return false;

  // receive response data
  if(command.maxResponseLength() > 0)
  {
    if (!receive(result, command.minResponseLength()))
      return false;
    if (parseResponseComplete(result, command.sequence()).valid)
    {
      LOG_ERROR("received premature response complete!");
      return false;
    }
  }

  // receive response complete
  if (!receive(response_complete_result_, ResponseCompleteLength))
    return false;
  const ResponseComplete complete = parseResponseComplete(response_complete_result_, command.sequence());
  if (!complete.valid)
  {
    LOG_ERROR("missing response complete!");
    return false;
  }
  if (!complete.sequence_ok)
  {
    uint32_t words[4] = {};
    std::memcpy(words, response_complete_result_.data(), sizeof(words));
    LOG_ERROR("response complete with wrong sequence number! expected: {} got: {}", command.sequence(), words[1]);
  }
  if (complete.status != 0)
  {
    uint32_t id = 0;
    if (command.size() >= 4 * sizeof(uint32_t))
      std::memcpy(&id, command.data() + 3 * sizeof(uint32_t), sizeof(id));
    LOG_WARNING("command {:#x} completed with status {:#x}", id, complete.status);
  }

  return true;
}

bool CommandTransaction::send(const CommandBase& command)
{
  int transferred_bytes = 0;
  int r = libusb_bulk_transfer(handle_, outbound_endpoint_, const_cast<uint8_t *>(command.data()), command.size(), &transferred_bytes, timeout_);

  if(r != LIBUSB_SUCCESS)
  {
        LOG_ERROR("bulk transfer failed: {}", writeLibusbError(r));
    return false;
  }

  if((size_t)transferred_bytes != command.size())
  {
        LOG_ERROR("sent number of bytes differs from expected number! expected: {} got: {}", command.size(), transferred_bytes);
    return false;
  }

  return true;
}

bool CommandTransaction::receive(CommandTransaction::Result& result, uint32_t min_length)
{
  int length = 0;

  int r = libusb_bulk_transfer(handle_, inbound_endpoint_, result.data(), result.size(), &length, timeout_);
  result.resize(length);

  if(r != LIBUSB_SUCCESS)
  {
        LOG_ERROR("bulk transfer failed: {}", writeLibusbError(r));
    return false;
  }

  if ((uint32_t)length < min_length)
  {
        LOG_ERROR("bulk transfer too short! expected at least: {} got : {}", min_length, length);
    return false;
  }

  return true;
}

} /* namespace protocol */
} /* namespace libfreenect2 */
