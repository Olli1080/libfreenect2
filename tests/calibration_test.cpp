/** Tests that a depth backend copes with missing calibration tables, and with tables replaced while it processes.
 *
 * Needs no Kinect. Run as `calibration_test <pipeline name>`, one backend per process; GPU backends need a GPU.
 */

#include <libfreenect2/data_callback.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/frame_listener.hpp>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/pipeline_factory.h>
#include <libfreenect2/protocol/response.h>

#include "check.h"

#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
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

const std::vector<float>& xz_table()
{
	static const std::vector<float> table(DepthPacketProcessor::TABLE_SIZE, 1.0f);
	return table;
}

void load_xz(DepthPacketProcessor& processor)
{
	processor.loadXZTables(xz_table().data(), xz_table().data());
}

void load_all(DepthPacketProcessor& processor)
{
	static std::vector<unsigned char> p0(sizeof(protocol::P0TablesResponse));
	static const std::vector<short> lut(DepthPacketProcessor::LUT_SIZE);
	load_xz(processor);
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

/** Feeds packets for a while, or until `wanted` more depth frames have arrived. */
void feed_for(DataCallback& parser, CountingListener& listener, uint32_t& sequence, int milliseconds, int wanted = 1000000)
{
	const int target = listener.depth_frames + wanted;
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
	while (listener.depth_frames < target && std::chrono::steady_clock::now() < deadline)
	{
		feed(parser, ++sequence);
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	std::this_thread::sleep_for(std::chrono::milliseconds(300)); // let the last one finish
}

} // namespace

int main(int argc, char** argv)
{
	if (argc != 2)
	{
		std::fprintf(stderr, "usage: calibration_test <pipeline name>\n");
		return EXIT_FAILURE;
	}
	const std::string name = argv[1];
	const bool cpu = name == "cpu";

	setLogSink([](LogLevel level, std::string_view message) {
		if (level == LogLevel::Error && ++errors <= 5)
			std::fprintf(stderr, "error: %.*s\n", static_cast<int>(message.size()), message.data());
	});

	std::unique_ptr<PacketPipeline> pipeline = createPacketPipeline(name);
	CHECK(pipeline != nullptr);
	if (!pipeline)
		return report("calibration_test");

	CountingListener listener;
	DepthPacketProcessor& processor = *pipeline->getDepthPacketProcessor();
	if (!processor.good())
	{
		std::fprintf(stderr, "%s cannot be used on this machine, skipped\n", name.c_str());
		return 77; // SKIP_RETURN_CODE, see CMakeLists.txt
	}
	processor.setFrameListener(&listener);
	DataCallback& parser = *pipeline->getIrPacketParser();
	uint32_t sequence = 0;

	std::fprintf(stderr, "[ RUN ] without any table\n");
	feed_for(parser, listener, sequence, 600); // must not crash
	if (cpu)
	{
		CHECK(listener.depth_frames == 0);
		CHECK(errors == 1); // said once, not for every packet

		std::fprintf(stderr, "[ RUN ] with some tables only\n");
		load_xz(processor);
		feed_for(parser, listener, sequence, 600);
		CHECK(listener.depth_frames == 0);
	}

	std::fprintf(stderr, "[ RUN ] with all tables\n");
	load_all(processor);
	errors = 0;
	feed_for(parser, listener, sequence, 10000, 3);
	CHECK(listener.depth_frames >= 3);

	std::fprintf(stderr, "[ RUN ] tables replaced while processing\n");
	std::atomic<bool> stop{false};
	std::thread producer([&] {
		while (!stop)
		{
			feed(parser, ++sequence);
			std::this_thread::sleep_for(std::chrono::milliseconds(2));
		}
	});
	const int before = listener.depth_frames;

	// Each change on its own: mixed together, the ones that wait for the processor would shield one that does not
	static std::vector<unsigned char> p0(sizeof(protocol::P0TablesResponse));
	static const std::vector<short> lut(DepthPacketProcessor::LUT_SIZE);
	const std::function<void()> changes[] = {
		[&] { load_xz(processor); },
		[&] { processor.loadLookupTable(lut.data()); },
		[&] { processor.loadP0TablesFromCommandResponse(p0.data(), p0.size()); },
		[&] { processor.setConfiguration(DepthProcessorConfig()); },
	};
	for (const auto& change : changes)
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
		while (std::chrono::steady_clock::now() < deadline)
		{
			change();
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	}
	stop = true;
	producer.join();
	CHECK(listener.depth_frames > before);
	CHECK(errors == 0);

	pipeline.reset();
	setLogSink(nullptr);
	return report("calibration_test");
}
