/** Tests for the listener the Python bindings collect audio with. It is a header of theirs and needs no Python. */

#include "../src/python/sync_audio_listener.h"

#include "check.h"

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

using libfreenect2::AudioFrame;
using pyfreenect2::SyncAudioListener;

namespace
{

/** `samples` per channel, as capture delivers them: 16 make a millisecond. */
void deliver(SyncAudioListener& listener, uint64_t timestamp_us, size_t samples = 16)
{
	AudioFrame frame;
	frame.channels = 4;
	frame.sample_rate = 16000;
	frame.frame_count = samples;
	frame.samples.assign(samples * 4, 0.0f);
	frame.timestamp_us = timestamp_us;
	CHECK(!listener.onNewAudioFrame(&frame)); // the listener copies, the caller keeps the frame
}

std::vector<uint64_t> times(const std::vector<AudioFrame>& frames)
{
	std::vector<uint64_t> out;
	for (const AudioFrame& frame : frames)
		out.push_back(frame.timestamp_us);
	return out;
}

using Times = std::vector<uint64_t>;

void test_nothing_is_lost_between_calls()
{
	SyncAudioListener listener;
	CHECK(listener.getNewFrames().empty());
	for (uint64_t t = 1; t <= 8; ++t)
		deliver(listener, t);

	CHECK(times(listener.getNewFrames()) == Times({1, 2, 3, 4, 5, 6, 7, 8}));
	CHECK(listener.getNewFrames().empty());
	deliver(listener, 9);
	CHECK(times(listener.getNewFrames()) == Times({9}));
}

void test_latest_frame()
{
	SyncAudioListener listener;
	CHECK(!listener.getLatestFrame());
	deliver(listener, 1);
	deliver(listener, 2);

	const auto latest = listener.getLatestFrame();
	CHECK(latest && latest->timestamp_us == 2);
	CHECK(!listener.getLatestFrame()); // nothing new since
	CHECK(listener.getNewFrames().empty());
}

void test_limit()
{
	SyncAudioListener listener(1.0); // second
	for (uint64_t t = 1; t <= 250; ++t)
		deliver(listener, t, 160); // 10 ms each

	const auto frames = listener.getNewFrames();
	CHECK(frames.size() == 100);
	CHECK(!frames.empty() && frames.front().timestamp_us == 151 && frames.back().timestamp_us == 250);
}

void test_two_threads()
{
	SyncAudioListener listener(3600.0);
	std::atomic<bool> done{false};
	std::thread capture([&] {
		for (uint64_t t = 1; t <= 5000; ++t)
			deliver(listener, t);
		done = true;
	});
	Times seen;
	bool finished = false;
	while (!finished)
	{
		finished = done;
		for (uint64_t t : times(listener.getNewFrames()))
			seen.push_back(t);
	}
	capture.join();

	bool in_order = seen.size() == 5000;
	for (size_t i = 0; in_order && i < seen.size(); ++i)
		in_order = seen[i] == i + 1;
	CHECK(in_order);
}

} // namespace

int main()
{
	test_nothing_is_lost_between_calls();
	test_latest_frame();
	test_limit();
	test_two_threads();
	return report("audio_listener_test");
}
