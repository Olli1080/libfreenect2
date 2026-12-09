/** Tests that a depth backend uses the x/z tables for the image row they were made for.
 *
 * Needs no Kinect. Every pixel of the synthetic packet holds the same measurement of one distance, and the z table
 * grows from row to row and column to column, so each output pixel shows which table entry it was made with. The
 * camera's principal point is not in the middle of the image: a mirrored table is up to 2 % off on a real Kinect.
 *
 * Run as `depth_orientation_test <pipeline name>`, one backend per process; GPU backends need a GPU.
 */

#include <libfreenect2/data_callback.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/frame_listener.hpp>
#include <libfreenect2/ir_camera_tables.h>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/pipeline_factory.h>
#include <libfreenect2/protocol/response.h>

#include "check.h"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using namespace libfreenect2;

namespace
{

constexpr size_t subpacket_size = 512 * 424 * 11 / 8;
constexpr size_t pixels = 512 * 424;
constexpr double pi = 3.14159265358979323846;

/** The depth a backend makes of the synthetic measurement is this times the z table entry. */
constexpr float depth_per_z = 0.3f;

float z_entry(int row, int column)
{
	return 2000.0f + 10.0f * static_cast<float>(row) + static_cast<float>(column);
}

/** The 11 bit code whose lookup table entry is closest to `value`. */
uint16_t code_for(double value, const std::vector<short>& lut)
{
	int best = 0;
	for (int code = 0; code < 2048; ++code)
		if (code != 1024 && std::fabs(lut[code] - value) < std::fabs(lut[best] - value)) // 1024 means saturated
			best = code;
	return static_cast<uint16_t>(best);
}

/** One sub image in which every pixel holds `code`: rows of 512 packed 11 bit values. */
std::vector<unsigned char> sub_image(uint16_t code)
{
	std::vector<uint16_t> row(352, 0);
	for (size_t k = 0; k < 512; ++k)
	{
		const size_t bit = k * 11, word = bit / 16, shift = bit % 16;
		row[word] |= static_cast<uint16_t>(code << shift);
		if (shift > 5)
			row[word + 1] |= static_cast<uint16_t>(code >> (16 - shift));
	}
	std::vector<unsigned char> image(subpacket_size);
	for (size_t y = 0; y < 424; ++y)
		std::memcpy(image.data() + y * 704, row.data(), 704);
	return image;
}

/** Nine sub images (three phase steps for each of three frequencies) of one distance, and an unused tenth. */
std::vector<std::vector<unsigned char>> synthetic_packet(const std::vector<short>& lut)
{
	// Phases of the three frequencies that agree on the same distance, see processPixelStage2()
	const double phase[3] = {2 * pi / 3, 2 * pi / 15, pi};
	std::vector<std::vector<unsigned char>> images;
	for (double frequency : phase)
		for (int step = 0; step < 3; ++step)
			images.push_back(sub_image(code_for(1000.0 * std::cos(frequency + step * 2 * pi / 3), lut)));
	images.push_back(sub_image(0));
	return images;
}

class DepthListener : public FrameListener
{
public:
	bool onNewFrame(Frame::Type type, Frame* frame) override
	{
		if (type == Frame::Depth)
		{
			std::lock_guard<std::mutex> lock(mutex_);
			if (depth.empty())
				depth.assign(reinterpret_cast<const float*>(frame->data), reinterpret_cast<const float*>(frame->data) + pixels);
			ready_.notify_all();
		}
		return false;
	}

	bool wait()
	{
		std::unique_lock<std::mutex> lock(mutex_);
		return ready_.wait_for(lock, std::chrono::seconds(30), [this] { return !depth.empty(); });
	}

	std::vector<float> depth;

private:
	std::mutex mutex_;
	std::condition_variable ready_;
};

} // namespace

int main(int argc, char** argv)
{
	if (argc != 2)
	{
		std::fprintf(stderr, "usage: depth_orientation_test <pipeline name>\n");
		return EXIT_FAILURE;
	}
	const std::string name = argv[1];
	setLogLevel(LogLevel::Error);

	std::unique_ptr<PacketPipeline> pipeline = createPacketPipeline(name);
	CHECK(pipeline != nullptr);
	if (!pipeline)
		return report("depth_orientation_test");
	DepthPacketProcessor& processor = *pipeline->getDepthPacketProcessor();
	if (!processor.good())
	{
		std::fprintf(stderr, "%s cannot be used on this machine, skipped\n", name.c_str());
		return 77; // SKIP_RETURN_CODE, see CMakeLists.txt
	}

	Freenect2Device::IrCameraParams camera{};
	camera.fx = camera.fy = 365.0f;
	camera.cx = 256.0f;
	camera.cy = 212.0f;
	const std::vector<short> lut = IrCameraTables(camera).lut;

	std::vector<float> x(pixels, 0.0f), z(pixels);
	for (int row = 0; row < 424; ++row)
		for (int column = 0; column < 512; ++column)
			z[static_cast<size_t>(row) * 512 + column] = z_entry(row, column);

	DepthListener listener;
	processor.setFrameListener(&listener);
	DepthProcessorConfig config;
	config.EnableBilateralFilter = false;
	config.EnableEdgeAwareFilter = false;
	processor.setConfiguration(config);
	processor.loadXZTables(x.data(), z.data());
	processor.loadLookupTable(lut.data());
	std::vector<unsigned char> p0(sizeof(protocol::P0TablesResponse));
	processor.loadP0TablesFromCommandResponse(p0.data(), p0.size());

	// A packet is handed on when the next one starts, so send two
	const auto images = synthetic_packet(lut);
	DataCallback& parser = *pipeline->getIrPacketParser();
	for (uint32_t sequence = 1; sequence <= 2; ++sequence)
		for (uint32_t sub = 0; sub < 10; ++sub)
		{
			std::vector<unsigned char> chunk = images[sub];
			DepthSubPacketFooter footer{};
			footer.sequence = sequence;
			footer.subsequence = sub;
			footer.length = subpacket_size;
			chunk.resize(subpacket_size + sizeof(footer));
			std::memcpy(chunk.data() + subpacket_size, &footer, sizeof(footer));
			parser.onDataReceived(chunk.data(), chunk.size());
		}

	CHECK(listener.wait());
	pipeline.reset(); // before the listener goes
	if (listener.depth.size() != pixels)
		return report("depth_orientation_test");

	size_t wrong = 0;
	for (int row = 0; row < 424; ++row)
		for (int column = 1; column < 511; ++column) // the outermost columns carry no measurement
		{
			const float expected = depth_per_z * z_entry(row, column);
			wrong += !(std::fabs(listener.depth[static_cast<size_t>(row) * 512 + column] - expected) < 0.01f * expected);
		}
	if (wrong != 0)
		for (int row : {0, 212, 423})
			std::fprintf(stderr, "row %3d column 256: depth %.1f, expected %.1f\n", row,
				listener.depth[static_cast<size_t>(row) * 512 + 256], depth_per_z * z_entry(row, 256));
	CHECK(wrong == 0);

	return report("depth_orientation_test");
}
