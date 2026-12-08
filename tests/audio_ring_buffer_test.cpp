/** Tests for the rolling window of audio that can be asked for the sound around a point in time. */

#include <libfreenect2/audio_ring_buffer.hpp>

#include "check.h"

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

using namespace libfreenect2;

namespace
{

AudioFrame frame_at(uint64_t timestamp_us)
{
	AudioFrame frame;
	frame.channels = 4;
	frame.sample_rate = 16000;
	frame.frame_count = 1;
	frame.samples.assign(4, static_cast<float>(timestamp_us));
	frame.timestamp_us = timestamp_us;
	return frame;
}

std::vector<uint64_t> times(const std::vector<AudioFrame>& frames)
{
	std::vector<uint64_t> out;
	for (const AudioFrame& frame : frames)
		out.push_back(frame.timestamp_us);
	return out;
}

using Times = std::vector<uint64_t>;

void test_window()
{
	AudioRingBuffer ring(1000000);
	CHECK(ring.query(5000, 1000).empty());
	for (uint64_t t = 1000; t <= 9000; t += 1000)
		ring.push(frame_at(t));

	CHECK(times(ring.query(5000, 4000)) == Times({3000, 4000, 5000, 6000, 7000})); // both ends belong to it
	CHECK(times(ring.query(5500, 400)).empty());
	CHECK(times(ring.query(500, 2000)) == Times({1000})); // reaches back beyond the start of time
	CHECK(ring.query(5000, 4000).front().samples.front() == 3000.0f);
}

void test_old_frames_are_dropped()
{
	AudioRingBuffer ring(2000);
	for (uint64_t t = 1000; t <= 6000; t += 1000)
		ring.push(frame_at(t));

	CHECK(times(ring.query(5000, 100000)) == Times({4000, 5000, 6000}));
}

void test_late_frame()
{
	AudioRingBuffer ring(2000);
	ring.push(frame_at(6000));
	ring.push(frame_at(5900)); // stamped a little earlier than everything held

	CHECK(times(ring.query(5500, 100000)) == Times({5900, 6000}));
}

void test_two_threads()
{
	AudioRingBuffer ring(500);
	std::atomic<bool> done{false};
	std::thread feeder([&] {
		for (uint64_t t = 1; t <= 5000; ++t)
			ring.push(frame_at(t));
		done = true;
	});
	bool consistent = true;
	while (!done)
	{
		for (const AudioFrame& frame : ring.query(2500, 10000))
			consistent = consistent && frame.samples.front() == static_cast<float>(frame.timestamp_us);
	}
	feeder.join();
	CHECK(consistent);
	CHECK(ring.query(5000, 100000).size() == 501);
}

} // namespace

int main()
{
	test_window();
	test_old_frames_are_dropped();
	test_late_frame();
	test_two_threads();
	return report("audio_ring_buffer_test");
}
