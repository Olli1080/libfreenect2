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

/** @file device_reset_coordination.h Coordinates the USB reset of a Kinect
 * between core libfreenect2 (video/depth) and freenect2_audio (mic array).
 *
 * A libusb_reset_device() call is a real USB *port-level* reset -- it
 * affects the whole composite device, not just the interfaces the caller
 * claims. A reset while the other part is using the same Kinect breaks its
 * session. Confirmed empirically in both directions: video opening after
 * audio was already streaming broke audio's WASAPI session in earlier
 * iterations of this backend, and (with the current libusb-based backend)
 * core's reset collided with audio's already-active session and made core's
 * open fail.
 *
 * So a Kinect is reset by whoever opens it while nobody in this process is
 * using it, and by nobody else. Devices are told apart by serial number:
 * other Kinects are not affected, and once a Kinect has been closed by all,
 * opening it resets it again.
 *
 * This is a same-process-only coordination primitive (std::mutex +
 * std::condition_variable) living in freenect2_logging, the one shared
 * zero-dependency library both core freenect2 and freenect2_audio already
 * link -- it does not coordinate across separate processes (e.g. a
 * standalone AudioCapture.exe and a separately-launched Protonect.exe each
 * opening the device independently are not covered; that combination keeps
 * the older "whoever opens second may fail" behavior).
 */

#ifndef DEVICE_RESET_COORDINATION_H_
#define DEVICE_RESET_COORDINATION_H_

#include <string>

#include <freenect2_logging/export.h>

namespace libfreenect2
{

/**
 * Call after opening a Kinect and before using it, and releaseDevice() when
 * done with it, once per call.
 *
 * `true`: nobody else in this process uses the device. The caller resets it
 * and then MUST call deviceResetComplete(), whether or not that worked.
 *
 * `false`: somebody else does, do not reset. If they are still resetting it,
 * this blocks until they are finished.
 */
FREENECT2_LOGGING_EXPORT bool claimDeviceResetResponsibility(const std::string &serial);

/** Call once after claimDeviceResetResponsibility() returned true. */
FREENECT2_LOGGING_EXPORT void deviceResetComplete(const std::string &serial);

/** The caller has closed the device, or given up on opening it. */
FREENECT2_LOGGING_EXPORT void releaseDevice(const std::string &serial);

} /* namespace libfreenect2 */
#endif /* DEVICE_RESET_COORDINATION_H_ */
