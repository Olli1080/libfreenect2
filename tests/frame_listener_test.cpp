/** Tests for SyncMultiFrameListener: who owns a frame after onNewFrame(), and what is kept when the queue is full.
 *
 * onNewFrame() returning true means the listener takes the frame over. The caller then lets go of it, so a listener
 * that returns true without keeping the frame leaks it.
 */

#include <libfreenect2/frame_listener_impl.h>

#include "check.h"

#include <memory>

using namespace libfreenect2;

namespace
{

/** Delivers a frame the way a packet processor does. Returns whether the listener took it over. */
bool deliver(SyncMultiFrameListener& listener, Frame::Type type, uint32_t sequence)
{
	auto frame = std::make_unique<Frame>(2, 2, Frame::Float);
	frame->sequence = sequence;
	if (!listener.onNewFrame(type, frame.get()))
		return false;
	frame.release();
	return true;
}

/** The sequence number of the next buffered set, 0 if there is none. */
uint32_t take(SyncMultiFrameListener& listener)
{
	FrameMap frames;
	if (!listener.waitForNewFrame(frames, 0))
		return 0;
	const uint32_t sequence = getFrame(frames, Frame::Depth)->sequence;
	listener.release(frames);
	return sequence;
}

void test_queue_drops_new()
{
	SyncMultiFrameListener listener(Frame::Depth, 2, FrameQueueMode::DropNew);
	CHECK(!deliver(listener, Frame::Depth, 1)); // a queueing listener copies and never takes over
	CHECK(!deliver(listener, Frame::Depth, 2));
	CHECK(!deliver(listener, Frame::Depth, 3)); // full: dropped, so certainly not taken over
	CHECK(take(listener) == 1);
	CHECK(take(listener) == 2);
	CHECK(take(listener) == 0);
}

void test_queue_drops_new_set()
{
	SyncMultiFrameListener listener(Frame::Ir | Frame::Depth, 2);
	for (uint32_t i = 1; i <= 3; ++i)
	{
		CHECK(!deliver(listener, Frame::Ir, i));
		CHECK(!deliver(listener, Frame::Depth, i));
	}
	CHECK(take(listener) == 1);
	CHECK(take(listener) == 2);
	CHECK(take(listener) == 0);
}

void test_queue_drops_oldest()
{
	SyncMultiFrameListener listener(Frame::Depth, 2, FrameQueueMode::DropOldest);
	for (uint32_t i = 1; i <= 3; ++i)
		CHECK(!deliver(listener, Frame::Depth, i));
	CHECK(take(listener) == 2);
	CHECK(take(listener) == 3);
}

void test_single_set_takes_over()
{
	SyncMultiFrameListener listener(Frame::Depth);
	CHECK(deliver(listener, Frame::Depth, 1));
	CHECK(!deliver(listener, Frame::Depth, 2)); // one is waiting already
	CHECK(!deliver(listener, Frame::Ir, 2));    // not subscribed

	FrameMap frames;
	CHECK(listener.waitForNewFrame(frames, 0));
	CHECK(!deliver(listener, Frame::Depth, 3)); // the application still holds the set
	listener.release(frames);
	CHECK(deliver(listener, Frame::Depth, 4));
	CHECK(take(listener) == 4);
}

} // namespace

int main()
{
	test_queue_drops_new();
	test_queue_drops_new_set();
	test_queue_drops_oldest();
	test_single_set_takes_over();
	return report("frame_listener_test");
}
