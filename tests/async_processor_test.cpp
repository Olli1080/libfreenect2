/** Tests for AsyncPacketProcessor, which hands every packet over to the processing thread.
 *
 * The stream parsers rely on this: while ready() is false they keep their buffer, once it is true they hand over the
 * next one, and each buffer handed over comes back through releaseBuffer(). The buffer pool holds two.
 */

#ifdef _WIN32
#define NOMINMAX
#endif
#include <cstdlib> // threading.h uses them without including them
#include <cstring>

#include <libfreenect2/async_packet_processor.h>

#include "check.h"

#include <atomic>
#include <chrono>
#include <thread>

using namespace libfreenect2;

namespace
{

struct TestPacket
{
	Buffer* memory = nullptr;
};

class Recorder : public PacketProcessor<TestPacket>
{
public:
	std::atomic<int> processed{0};
	std::atomic<int> released{0};
	std::chrono::milliseconds duration{0};

	void process(const TestPacket&) override
	{
		std::this_thread::sleep_for(duration);
		++processed;
	}
	void allocateBuffer(TestPacket&, size_t) override {}
	void releaseBuffer(TestPacket&) override { ++released; }
};

bool wait_for(const std::atomic<int>& value, int wanted)
{
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
	while (value < wanted && std::chrono::steady_clock::now() < deadline)
		std::this_thread::yield();
	return value >= wanted;
}

/** As when the depth backend is replaced while streaming: a packet may come before the thread is up. */
void test_packet_right_after_construction()
{
	constexpr int runs = 200;
	int lost = 0;
	for (int i = 0; i < runs && lost < 5; ++i)
	{
		Recorder recorder;
		AsyncPacketProcessor<TestPacket> async(&recorder);
		async.process(TestPacket());
		if (!wait_for(recorder.released, 1))
			++lost;
	}
	if (lost != 0)
		std::fprintf(stderr, "%d packet(s) handed over to a new processor were never processed\n", lost);
	CHECK(lost == 0);
}

/** ready() must not be true as long as the packet handed over is still waiting. */
void test_ready_means_done()
{
	Recorder recorder;
	AsyncPacketProcessor<TestPacket> async(&recorder);
	std::this_thread::sleep_for(std::chrono::milliseconds(20)); // let the thread start

	constexpr int packets = 20000;
	int early = 0;
	for (int sent = 1; sent <= packets; ++sent)
	{
		async.process(TestPacket());
		while (!async.ready())
			std::this_thread::yield();
		// ready() said so before this is read: a processed count that lags behind was lagging back then, too
		if (recorder.released < sent)
		{
			++early;
			if (!wait_for(recorder.released, sent))
				break;
		}
	}
	if (early != 0)
		std::fprintf(stderr, "ready() was true %d time(s) with the packet still waiting\n", early);
	CHECK(early == 0);
}

void test_destruction_with_a_waiting_packet()
{
	for (int i = 0; i < 100; ++i)
	{
		Recorder recorder;
		{
			AsyncPacketProcessor<TestPacket> async(&recorder);
			async.process(TestPacket());
		}
		CHECK(recorder.released == 1); // processed or not, the buffer comes back
		if (recorder.released != 1)
			break;
	}
}

void test_not_ready_while_processing()
{
	Recorder recorder;
	recorder.duration = std::chrono::milliseconds(100);
	AsyncPacketProcessor<TestPacket> async(&recorder);
	std::this_thread::sleep_for(std::chrono::milliseconds(20));

	CHECK(async.ready());
	async.process(TestPacket());
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	CHECK(!async.ready());
	CHECK(wait_for(recorder.released, 1));
}

} // namespace

int main()
{
	test_packet_right_after_construction();
	test_ready_means_done();
	test_destruction_with_a_waiting_packet();
	test_not_ready_while_processing();
	return report("async_processor_test");
}
