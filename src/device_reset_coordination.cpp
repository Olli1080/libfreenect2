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

#include <internal/libfreenect2/device_reset_coordination.h>

#include <condition_variable>
#include <map>
#include <mutex>

namespace libfreenect2
{

namespace
{
struct DeviceUse
{
  int users = 0;
  bool resetting = false;
};

std::mutex g_mutex;
std::condition_variable g_reset_done;
std::map<std::string, DeviceUse> g_devices; // by serial number, only those in use
} // namespace

bool claimDeviceResetResponsibility(const std::string &serial)
{
  std::unique_lock<std::mutex> lock(g_mutex);
  DeviceUse &use = g_devices[serial]; // stays put as long as this caller counts as a user
  if (use.users++ == 0)
  {
    use.resetting = true;
    return true;
  }

  g_reset_done.wait(lock, [&use] { return !use.resetting; });
  return false;
}

void deviceResetComplete(const std::string &serial)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  const auto it = g_devices.find(serial);
  if (it != g_devices.end())
    it->second.resetting = false;
  g_reset_done.notify_all();
}

void releaseDevice(const std::string &serial)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  const auto it = g_devices.find(serial);
  if (it != g_devices.end() && --it->second.users == 0)
    g_devices.erase(it);
}

} /* namespace libfreenect2 */
