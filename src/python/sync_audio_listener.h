#pragma once

// src/python/sync_audio_listener.h — polling bridge for AudioFrameListener.
//
// freenect2_audio has no built-in sync/queue helper (unlike video's
// SyncMultiFrameListener), so this small bridge lives entirely in the
// Python binding rather than in freenect2_audio itself.
//
// Capture delivers buffers of about a millisecond, several at once, so
// keeping only the newest would lose most of the audio. They are queued, and
// the oldest are dropped if nobody collects them.

#include <libfreenect2/audio_capture.hpp>

#include <deque>
#include <iterator>
#include <mutex>
#include <optional>
#include <vector>

namespace pyfreenect2
{

class SyncAudioListener : public libfreenect2::AudioFrameListener
{
public:
  explicit SyncAudioListener(double buffer_seconds = 5.0) : buffer_seconds_(buffer_seconds) {}

  bool onNewAudioFrame(libfreenect2::AudioFrame *frame) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    frames_.push_back(*frame);
    samples_ += frame->frame_count;
    const double limit = buffer_seconds_ * frame->sample_rate;
    while (frames_.size() > 1 && samples_ > limit)
    {
      samples_ -= frames_.front().frame_count;
      frames_.pop_front();
    }
    return false; // AudioCapture deletes frame; we've already copied what we need.
  }

  /** Everything since the last call, oldest first. */
  std::vector<libfreenect2::AudioFrame> getNewFrames()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<libfreenect2::AudioFrame> frames(std::make_move_iterator(frames_.begin()),
                                                 std::make_move_iterator(frames_.end()));
    clear();
    return frames;
  }

  /** Only the newest one since the last call; the others are discarded. */
  std::optional<libfreenect2::AudioFrame> getLatestFrame()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (frames_.empty())
      return std::nullopt;
    std::optional<libfreenect2::AudioFrame> latest = std::move(frames_.back());
    clear();
    return latest;
  }

private:
  void clear()
  {
    frames_.clear();
    samples_ = 0;
  }

  const double buffer_seconds_;
  std::mutex mutex_;
  std::deque<libfreenect2::AudioFrame> frames_;
  size_t samples_ = 0;
};

} // namespace pyfreenect2
