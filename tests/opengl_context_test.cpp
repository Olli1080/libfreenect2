/** Tests that the OpenGL depth processor's tables can be loaded again after, and while, it processes packets.
 *
 * Needs a GPU with OpenGL 3.1, but no Kinect. That is what start() after stop() does, and what setIrCameraParams()
 * on a streaming device does: the tables come from the application's thread, the packets from the processor's.
 */

#include <libfreenect2/data_callback.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/frame_listener.hpp>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/protocol/response.h>

#include "check.h"

#include <atomic>
#include <chrono>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace libfreenect2;

namespace
{

std::atomic<int> errors{0};

class CountingListener : public FrameListener
{
public:
	std::atomic<int> depth_frames{0};
	bool onNewFrame(Frame::Type type, Frame*) override
	{
		if (type == Frame::Depth)
			++depth_frames;
		return false;
	}
};

void load_tables(DepthPacketProcessor& processor)
{
	static std::vector<unsigned char> p0(sizeof(protocol::P0TablesResponse));
	static const std::vector<float> xz(DepthPacketProcessor::TABLE_SIZE, 1.0f);
	static const std::vector<short> lut(DepthPacketProcessor::LUT_SIZE);
	processor.loadXZTables(xz.data(), xz.data());
	processor.loadLookupTable(lut.data());
	processor.loadP0TablesFromCommandResponse(p0.data(), p0.size());
}

/** One depth packet is ten subpackets; it is handed on when the next sequence starts. */
void feed(DataCallback& parser, uint32_t sequence)
{
	constexpr size_t single_image = 512 * 424 * 11 / 8;
	std::vector<unsigned char> chunk(single_image + sizeof(DepthSubPacketFooter));
	for (uint32_t sub = 0; sub < 10; ++sub)
	{
		DepthSubPacketFooter footer{};
		footer.sequence = sequence;
		footer.subsequence = sub;
		footer.length = single_image;
		std::memcpy(chunk.data() + single_image, &footer, sizeof(footer));
		parser.onDataReceived(chunk.data(), chunk.size());
	}
}

/** Feeds packets until the listener has `wanted` more depth frames, or five seconds have passed. */
bool process_frames(DataCallback& parser, CountingListener& listener, uint32_t& sequence, int wanted)
{
	const int target = listener.depth_frames + wanted;
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
	while (listener.depth_frames < target && std::chrono::steady_clock::now() < deadline)
	{
		feed(parser, ++sequence);
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return listener.depth_frames >= target;
}

} // namespace

int main()
{
	setLogSink([](LogLevel level, std::string_view message) {
		if (level == LogLevel::Error && ++errors <= 5) // a failing context floods the log
			std::fprintf(stderr, "error: %.*s\n", static_cast<int>(message.size()), message.data());
	});

	CountingListener listener;
	OpenGLPacketPipeline pipeline;
	DepthPacketProcessor& processor = *pipeline.getDepthPacketProcessor();
	processor.setFrameListener(&listener);
	DataCallback& parser = *pipeline.getIrPacketParser();
	uint32_t sequence = 0;

	load_tables(processor);
	CHECK(process_frames(parser, listener, sequence, 3));
	CHECK(errors == 0);

	// as start() does after stop(): the processor's thread is idle, but it has processed before
	load_tables(processor);
	CHECK(errors == 0);
	CHECK(process_frames(parser, listener, sequence, 3));
	CHECK(errors == 0);

	// while packets keep coming, with a configuration change thrown in
	std::atomic<bool> stop{false};
	std::thread producer([&] {
		while (!stop)
		{
			feed(parser, ++sequence);
			std::this_thread::sleep_for(std::chrono::milliseconds(2));
		}
	});
	const int before = listener.depth_frames;
	for (int i = 0; i < 50; ++i)
	{
		load_tables(processor);
		processor.setConfiguration(DepthProcessorConfig());
		std::this_thread::sleep_for(std::chrono::milliseconds(3));
	}
	stop = true;
	producer.join();
	CHECK(listener.depth_frames > before);
	CHECK(errors == 0);

	setLogSink(nullptr);
	return report("opengl_context_test");
}
