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

/** @file audio_capture.cpp libusb-backed Kinect v2 mic array capture.
 *
 * Reads the mic array directly via libusb isochronous transfers on the
 * USB Audio Class 1.0 streaming interface (interface 3, alt-setting 1,
 * endpoint 0x85), the same way core libfreenect2 reads video/depth --
 * instead of going through the OS audio stack (WASAPI on Windows).
 *
 * This isn't a style preference: it's a hard requirement. libfreenect2's own
 * Freenect2Impl::openDevice() unconditionally calls libusb_reset_device()
 * before opening the video device (src/libfreenect2.cpp). That's a real
 * USB *port-level* reset -- it briefly drops and re-enumerates the whole
 * physical composite device, including the mic array's child interface.
 * A WASAPI/RtAudio-based capture session never recovers from that (confirmed
 * empirically: PnP status on the affected sub-devices flips OK -> Unknown
 * within under a second of the reset and does not self-heal on any
 * reasonable timeline). Reading the mic array the same way core does --
 * raw libusb isochronous transfers, through UsbDk so this doesn't fight the
 * Kinect SDK's own driver binding either -- sidesteps the problem entirely:
 * both the video and audio interfaces are claimed in the same libusb
 * session, after the same one-time reset, and neither depends on an OS
 * audio driver that reset can knock out from under it.
 *
 * Neither core (video) nor this backend (audio) may reset a Kinect the
 * other one is using -- that would break the session that is already active,
 * the same failure mode as the WASAPI case above. Order does NOT matter:
 * this backend coordinates with core via device_reset_coordination.h
 * (same-process only -- a std::mutex/condition_variable in the shared
 * freenect2_logging library both link), so whoever opens a Kinect that
 * nobody uses resets it and the other one does not. See that header for
 * what this does and does not cover.
 */

#include <internal/audio/audio_capture_impl.h>
#include "internal/libfreenect2/logging.h"
#include "internal/libfreenect2/device_reset_coordination.h"

#include <libfreenect2/libfreenect2.hpp>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <string>

#if defined(_WIN32)
#include <winsock.h> /* struct timeval -- deliberately NOT windows.h/winsock2.h, see below */
#else
#include <sys/time.h>
#endif

namespace libfreenect2
{

namespace
{
// USB Audio Class 1.0 streaming interface, confirmed via descriptor probe
// against real hardware this session (not assumed): interface 2 is
// AudioControl, interface 3 is AudioStreaming with two alt-settings (0 =
// zero-bandwidth idle, 1 = active isochronous streaming).
const int kAudioControlInterface = 2;
const int kAudioStreamingInterface = 3;
const int kAudioStreamingAltSetting = 1;
const unsigned char kIsoEndpoint = 0x85;

// From the device's own USB Audio Class Type I FORMAT_TYPE descriptor
// (bDescriptorSubtype 0x02) on interface 3/alt 1, read directly via
// libusb_get_config_descriptor's interface_descriptor.extra bytes:
//   nrChannels=4, subframeSize=4 bytes, bitResolution=32, tSamFreq=16000.
// Standard UAC1 PCM Type I framing: signed integer samples, little-endian,
// interleaved per channel (ch0,ch1,ch2,ch3, ch0,ch1,...).
const int kChannels = 4;
const int kSampleRate = 16000;
const int kBytesPerSample = 4;
const int kMaxPacketSize = 256; // wMaxPacketSize on endpoint 0x85, confirmed via descriptor probe.

const int kPacketsPerTransfer = 8;
const int kNumTransfers = 8;
const unsigned int kEventLoopTimeoutMs = 100; // matches core libfreenect2's own usb::EventLoop.
const std::chrono::seconds kStopTimeout(3);    // transfers time out after 1 s

// A Kinect leaves the bus for a moment when it is closed, so looking for one
// takes a few attempts, as in core's openDevice()
const int kDeviceAttempts = 10;
const std::chrono::milliseconds kDeviceRetryDelay(100);
} // namespace

uint64_t nowMicroseconds()
{
  using namespace std::chrono;
  return static_cast<uint64_t>(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

AudioFrame::AudioFrame() :
  frame_count(0),
  channels(0),
  sample_rate(0),
  timestamp_us(0)
{
}

AudioCaptureImpl::AudioCaptureImpl() :
  owns_usb_session_(true),
  ctx_(nullptr),
  handle_(nullptr),
  shutdown_(false),
  transfers_in_flight_(0),
  listener_(nullptr),
  packets_ok_(0),
  packets_failed_(0),
  packets_empty_(0),
  bytes_received_(0),
  first_failure_status_(0),
  channels_(kChannels),
  sample_rate_(kSampleRate)
{
  if (libusb_init(&ctx_) != LIBUSB_SUCCESS)
    ctx_ = nullptr;
}

AudioCaptureImpl::AudioCaptureImpl(Freenect2Device *device) :
  owns_usb_session_(false),
  ctx_(nullptr),
  handle_(nullptr),
  shutdown_(false),
  transfers_in_flight_(0),
  listener_(nullptr),
  packets_ok_(0),
  packets_failed_(0),
  packets_empty_(0),
  bytes_received_(0),
  first_failure_status_(0),
  channels_(kChannels),
  sample_rate_(kSampleRate)
{
  ctx_ = static_cast<libusb_context *>(device->getUsbContext());
  handle_ = static_cast<libusb_device_handle *>(device->getUsbDeviceHandle());
}

AudioCaptureImpl::~AudioCaptureImpl()
{
  stop();
  if (owns_usb_session_ && ctx_ != nullptr)
    libusb_exit(ctx_);
}

bool AudioCaptureImpl::findDevice(libusb_device **out_device) const
{
  *out_device = nullptr;

  libusb_device **list;
  ssize_t count = libusb_get_device_list(ctx_, &list);
  if (count < 0)
    return false;

  bool found = false;
  for (ssize_t i = 0; i < count; i++)
  {
    struct libusb_device_descriptor desc;
    if (libusb_get_device_descriptor(list[i], &desc) != LIBUSB_SUCCESS)
      continue;

    if (desc.idVendor == Freenect2Device::VendorId &&
        (desc.idProduct == Freenect2Device::ProductId || desc.idProduct == Freenect2Device::ProductIdPreview))
    {
      *out_device = list[i];
      libusb_ref_device(*out_device);
      found = true;
      break;
    }
  }

  libusb_free_device_list(list, 1);
  return found;
}

bool AudioCaptureImpl::isAvailable() const
{
  if (!owns_usb_session_)
    return ctx_ != nullptr && handle_ != nullptr;
  if (ctx_ == nullptr)
    return false;

  for (int attempt = 0; attempt < kDeviceAttempts; attempt++)
  {
    if (attempt > 0)
      std::this_thread::sleep_for(kDeviceRetryDelay);

    libusb_device *device = nullptr;
    if (findDevice(&device))
    {
      libusb_unref_device(device);
      return true;
    }
  }
  return false;
}

bool AudioCaptureImpl::start(AudioFrameListener *listener)
{
  if (ctx_ == nullptr || (!owns_usb_session_ && handle_ == nullptr))
  {
    LOG_ERROR("no USB session for audio capture");
    return false;
  }

  if (!transfers_.empty())
  {
    LOG_ERROR("audio capture already started");
    return false;
  }

  std::shared_ptr<const void> use; // releases the device again if starting fails

  if (owns_usb_session_)
  {
    // Same option core libfreenect2 sets for the video device
    // (libfreenect2.cpp) -- without it, libusb_open() fails outright
    // against the Kinect SDK's own driver binding on this interface.
    (void)libusb_set_option(ctx_, LIBUSB_OPTION_USE_USBDK);

    int r = LIBUSB_ERROR_NO_DEVICE;
    for (int attempt = 0; attempt < kDeviceAttempts && r != LIBUSB_SUCCESS; attempt++)
    {
      if (attempt > 0)
        std::this_thread::sleep_for(kDeviceRetryDelay);

      libusb_device *device = nullptr;
      if (!findDevice(&device))
        continue;
      r = libusb_open(device, &handle_);
      libusb_unref_device(device);
    }
    if (r != LIBUSB_SUCCESS)
    {
      LOG_ERROR("failed to open Kinect v2 audio interface: {}", libusb_error_name(r));
      handle_ = nullptr;
      return false;
    }

    // The device-wide USB reset, unless core libfreenect2 is using this
    // Kinect -- see device_reset_coordination.h. Without the serial number
    // there is no telling, so better not reset: capture works without it.
    libusb_device_descriptor descriptor;
    unsigned char text[256];
    int length = libusb_get_device_descriptor(libusb_get_device(handle_), &descriptor);
    if (length == LIBUSB_SUCCESS)
      length = libusb_get_string_descriptor_ascii(handle_, descriptor.iSerialNumber, text, sizeof(text));
    if (length <= 0)
    {
      LOG_WARNING("cannot read the serial number, not resetting the Kinect v2");
    }
    else
    {
      const std::string serial(reinterpret_cast<char *>(text), static_cast<size_t>(length));
      const bool reset_is_ours = claimDeviceResetResponsibility(serial);
      use = std::shared_ptr<const std::string>(new std::string(serial), [](const std::string *held)
      {
        releaseDevice(*held);
        delete held;
      });

      if (reset_is_ours)
      {
        r = std::getenv("LIBFREENECT2_NO_RESET") != nullptr ? LIBUSB_SUCCESS : libusb_reset_device(handle_);
        deviceResetComplete(serial);
        if (r != LIBUSB_SUCCESS)
        {
          LOG_ERROR("failed to reset Kinect v2 for audio capture: {}", libusb_error_name(r));
          libusb_close(handle_);
          handle_ = nullptr;
          return false;
        }
      }
    }
  }
  // else: handle_/ctx_ were borrowed from an already-open Freenect2Device
  // (constructed via AudioCaptureImpl(Freenect2Device*)) -- already open,
  // already reset, never reset again here (see device_reset_coordination.h
  // and the class-level comment on the AudioCapture(Freenect2Device*)
  // constructor for why a second reset would break the active video
  // session).

#if !defined(_WIN32)
  // Linux: the kernel's snd-usb-audio normally binds the mic array's audio
  // interfaces (again after every device reset), and libusb_claim_interface()
  // then fails with LIBUSB_ERROR_BUSY. Let libusb detach that driver while we
  // hold the interfaces and give them back on release. Not supported on every
  // platform; the result is deliberately ignored, a refusal shows as a failed
  // claim below. Not yet tried against a kernel that has snd-usb-audio (the
  // WSL 2 kernel does not).
  (void)libusb_set_auto_detach_kernel_driver(handle_, 1);
#endif

  int r = libusb_claim_interface(handle_, kAudioControlInterface);
  if (r != LIBUSB_SUCCESS)
  {
    LOG_ERROR("failed to claim audio control interface: {} (is the video device already open? "
              "this backend relies on the one-time reset that Freenect2::openDevice() performs)",
              libusb_error_name(r));
    if (owns_usb_session_)
    {
      libusb_close(handle_);
      handle_ = nullptr;
    }
    return false;
  }

  r = libusb_claim_interface(handle_, kAudioStreamingInterface);
  if (r != LIBUSB_SUCCESS)
  {
    LOG_ERROR("failed to claim audio streaming interface: {}", libusb_error_name(r));
    libusb_release_interface(handle_, kAudioControlInterface);
    if (owns_usb_session_)
    {
      libusb_close(handle_);
      handle_ = nullptr;
    }
    return false;
  }

  r = libusb_set_interface_alt_setting(handle_, kAudioStreamingInterface, kAudioStreamingAltSetting);
  if (r != LIBUSB_SUCCESS)
  {
    LOG_ERROR("failed to switch audio streaming interface to isochronous alt-setting: {}", libusb_error_name(r));
    libusb_release_interface(handle_, kAudioStreamingInterface);
    libusb_release_interface(handle_, kAudioControlInterface);
    if (owns_usb_session_)
    {
      libusb_close(handle_);
      handle_ = nullptr;
    }
    return false;
  }

  use_ = std::move(use);
  listener_ = listener;
  channels_ = kChannels;
  sample_rate_ = kSampleRate;
  partial_frame_.clear();
  shutdown_ = false;
  transfers_in_flight_ = 0;
  // The numbers logged by stop() belong to this capture, not to all earlier ones
  packets_ok_ = 0;
  packets_failed_ = 0;
  packets_empty_ = 0;
  bytes_received_ = 0;
  first_failure_status_ = 0;

  int buf_len = kMaxPacketSize * kPacketsPerTransfer;
  transfers_.reserve(kNumTransfers);
  transfer_buffers_.reserve(kNumTransfers);
  for (int i = 0; i < kNumTransfers; i++)
  {
    unsigned char *buffer = new unsigned char[buf_len];
    struct libusb_transfer *transfer = libusb_alloc_transfer(kPacketsPerTransfer);
    libusb_fill_iso_transfer(transfer, handle_, kIsoEndpoint, buffer, buf_len,
                              kPacketsPerTransfer, &AudioCaptureImpl::transferCallback, this, 1000);
    libusb_set_iso_packet_lengths(transfer, kMaxPacketSize);

    transfer_buffers_.push_back(buffer);
    transfers_.push_back(transfer);

    transfers_in_flight_++; // before submitting: on a shared session it may return right away
    r = libusb_submit_transfer(transfer);
    if (r != LIBUSB_SUCCESS)
    {
      transfers_in_flight_--;
      LOG_ERROR("failed to submit audio isochronous transfer {}: {}", i, libusb_error_name(r));
    }
  }

  event_thread_ = std::thread(&AudioCaptureImpl::eventLoopMain, this);

  LOG_INFO("started audio capture: {} channels @ {} Hz (libusb isochronous)", channels_, sample_rate_);
  return true;
}

void AudioCaptureImpl::stop()
{
  if (transfers_.empty())
    return;

  shutdown_ = true;

  // The result does not matter: a transfer that cannot be cancelled any more
  // is on its way back, and eventLoopMain() waits for every one of them.
  for (auto *transfer : transfers_)
    (void)libusb_cancel_transfer(transfer);

  if (event_thread_.joinable())
    event_thread_.join();

  LOG_INFO("audio isochronous packets: {} with data ({} bytes), {} empty, {} failed (first failure status {})",
           packets_ok_.load(), bytes_received_.load(), packets_empty_.load(), packets_failed_.load(),
           first_failure_status_.load() - 1);

  const bool all_returned = transfers_in_flight_ == 0;
  if (!all_returned)
    LOG_ERROR("{} audio transfers did not return, leaking them", transfers_in_flight_.load());
  for (size_t i = 0; i < transfers_.size(); i++)
  {
    if (all_returned)
    {
      libusb_free_transfer(transfers_[i]);
      delete[] transfer_buffers_[i];
    }
    else
    {
      transfers_[i]->user_data = nullptr; // may still call back
    }
  }
  transfers_.clear();
  transfer_buffers_.clear();

  libusb_release_interface(handle_, kAudioStreamingInterface);
  libusb_release_interface(handle_, kAudioControlInterface);

  if (owns_usb_session_)
  {
    libusb_close(handle_);
    handle_ = nullptr;
    use_.reset();
  }
  // else: handle_/ctx_ belong to the Freenect2Device we borrowed them from
  // -- only release the interfaces we claimed, never close/exit someone
  // else's still-in-use USB session.

  listener_ = nullptr;
}

void AudioCaptureImpl::eventLoopMain()
{
  // Bounded timeout throughout -- an unbounded libusb_handle_events() call
  // can block forever if UsbDk never delivers a completion/cancellation
  // event for a given transfer, which happened during development and
  // required a hard process kill to recover from (see
  // feedback_clean_kinect_shutdown memory: that itself risked wedging
  // UsbDk's redirector session until a full reboot). Never remove this
  // timeout in favor of a blocking wait.
  using clock = std::chrono::steady_clock;
  clock::time_point give_up = (clock::time_point::max)();
  while ((!shutdown_ || transfers_in_flight_.load() > 0) && clock::now() < give_up)
  {
    struct timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = kEventLoopTimeoutMs * 1000;
    libusb_handle_events_timeout(ctx_, &tv);

    if (shutdown_ && give_up == (clock::time_point::max)())
      give_up = clock::now() + kStopTimeout;
  }
}

void LIBUSB_CALL AudioCaptureImpl::transferCallback(struct libusb_transfer *transfer)
{
  if (transfer->user_data != nullptr)
    static_cast<AudioCaptureImpl *>(transfer->user_data)->handleCompletedTransfer(transfer);
}

void AudioCaptureImpl::handleCompletedTransfer(struct libusb_transfer *transfer)
{
  // Once shutdown_ is set, whatever status the transfer arrives with, it is
  // done: it is not submitted again and will not call back again.
  if (shutdown_)
  {
    transfers_in_flight_--;
    return;
  }

  for (int p = 0; p < transfer->num_iso_packets; p++)
  {
    const struct libusb_iso_packet_descriptor *pkt = &transfer->iso_packet_desc[p];
    if (pkt->status == LIBUSB_TRANSFER_COMPLETED && pkt->actual_length > 0)
    {
      packets_ok_++;
      bytes_received_ += pkt->actual_length;
      unsigned char *data = libusb_get_iso_packet_buffer_simple(transfer, p);
      deliverSamples(data, pkt->actual_length);
    }
    else if (pkt->status == LIBUSB_TRANSFER_COMPLETED)
      packets_empty_++;
    else
    {
      packets_failed_++;
      int none = 0;
      first_failure_status_.compare_exchange_strong(none, static_cast<int>(pkt->status) + 1);
    }
  }

  int r = libusb_submit_transfer(transfer);
  if (r != LIBUSB_SUCCESS)
  {
    transfers_in_flight_--;
    LOG_WARNING("failed to resubmit audio isochronous transfer: {}", libusb_error_name(r));
  }
}

void AudioCaptureImpl::deliverSamples(const unsigned char *data, int length)
{
  if (listener_ == nullptr)
    return;

  // Raw payload is signed 32-bit little-endian PCM, interleaved per channel
  // (ch0,ch1,ch2,ch3, ch0,ch1,...) -- confirmed via the device's own USB
  // Audio Class Type I FORMAT_TYPE descriptor (nrChannels=4, subframeSize=4,
  // bitResolution=32), not assumed from byte-volume math alone.
  int num_samples = length / kBytesPerSample;
  partial_frame_.reserve(partial_frame_.size() + num_samples);

  for (int i = 0; i < num_samples; i++)
  {
    int32_t raw;
    std::memcpy(&raw, data + i * kBytesPerSample, sizeof(raw));
    partial_frame_.push_back(static_cast<float>(raw) / 2147483648.0f);
  }

  // Only deliver on whole multi-channel sample-frame boundaries -- isochronous
  // packets don't align to channel-group boundaries in general.
  size_t whole_frames = partial_frame_.size() / channels_;
  if (whole_frames == 0)
    return;

  size_t whole_samples = whole_frames * channels_;

  auto *frame = new AudioFrame();
  frame->channels = channels_;
  frame->sample_rate = sample_rate_;
  frame->frame_count = whole_frames;
  frame->timestamp_us = nowMicroseconds();
  frame->samples.assign(partial_frame_.begin(), partial_frame_.begin() + static_cast<long>(whole_samples));

  partial_frame_.erase(partial_frame_.begin(), partial_frame_.begin() + static_cast<long>(whole_samples));

  if (!listener_->onNewAudioFrame(frame))
    delete frame;
}

AudioCapture::AudioCapture() : impl_(std::make_unique<AudioCaptureImpl>())
{
}

AudioCapture::AudioCapture(Freenect2Device *device) : impl_(std::make_unique<AudioCaptureImpl>(device))
{
}

AudioCapture::~AudioCapture() noexcept = default;

bool AudioCapture::isAvailable() const
{
  return impl_->isAvailable();
}

bool AudioCapture::start(AudioFrameListener *listener)
{
  return impl_->start(listener);
}

void AudioCapture::stop()
{
  impl_->stop();
}

} /* namespace libfreenect2 */
