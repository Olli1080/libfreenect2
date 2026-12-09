/** Tests that a depth backend computes what the CPU backend computes.
 *
 * Needs a recorded sample (one raw depth packet and the calibration tables of one Kinect, about 6 MB), which is too
 * big for the repository: its directory is passed as the second argument or in LIBFREENECT2_DEPTH_SAMPLE, without one
 * the test is skipped. Run as `depth_equivalence_test <pipeline name> [sample directory]`; GPU backends need a GPU.
 *
 * Record a sample with a Kinect connected: `depth_equivalence_test --capture <directory>`.
 */

#include <libfreenect2/data_callback.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/frame_listener.hpp>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/pipeline_factory.h>

#include "check.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using namespace libfreenect2;

namespace
{

constexpr size_t subpacket_size = 512 * 424 * 11 / 8;
constexpr size_t pixels = 512 * 424;

struct Sample
{
	std::vector<unsigned char> packet; ///< ten subpackets, without footers
	std::vector<unsigned char> p0;
	std::vector<float> x, z;
	std::vector<short> lut;
};

template<typename T>
bool write_file(const std::string& path, const std::vector<T>& data)
{
	std::ofstream file(path, std::ios::binary);
	file.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size() * sizeof(T)));
	return static_cast<bool>(file);
}

template<typename T>
bool read_file(const std::string& path, std::vector<T>& data)
{
	std::ifstream file(path, std::ios::binary | std::ios::ate);
	if (!file)
		return false;
	const auto bytes = static_cast<size_t>(file.tellg());
	data.resize(bytes / sizeof(T));
	file.seekg(0);
	file.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(data.size() * sizeof(T)));
	return static_cast<bool>(file);
}

bool read_sample(const std::string& directory, Sample& sample)
{
	return read_file(directory + "/packet.bin", sample.packet) && read_file(directory + "/p0.bin", sample.p0)
		&& read_file(directory + "/x.bin", sample.x) && read_file(directory + "/z.bin", sample.z)
		&& read_file(directory + "/lut.bin", sample.lut) && sample.packet.size() == 10 * subpacket_size
		&& sample.x.size() == DepthPacketProcessor::TABLE_SIZE && sample.z.size() == DepthPacketProcessor::TABLE_SIZE
		&& sample.lut.size() == DepthPacketProcessor::LUT_SIZE;
}

int capture(const std::string& directory)
{
	Freenect2 context;
	if (context.enumerateDevices() == 0)
	{
		std::fprintf(stderr, "no Kinect found\n");
		return EXIT_FAILURE;
	}

	auto* pipeline = new DumpPacketPipeline();
	Freenect2Device* device = context.openDevice(context.getDefaultDeviceSerialNumber(), pipeline);
	if (!device)
	{
		std::fprintf(stderr, "could not open the Kinect\n");
		return EXIT_FAILURE;
	}

	SyncMultiFrameListener listener(Frame::Depth);
	device->setIrAndDepthFrameListener(&listener);
	if (!device->start())
	{
		std::fprintf(stderr, "could not start the Kinect\n");
		static_cast<void>(device->close());
		return EXIT_FAILURE;
	}

	FrameMap frames;
	if (!listener.waitForNewFrame(frames, 10000))
	{
		std::fprintf(stderr, "no depth packet arrived\n");
		static_cast<void>(device->stop());
		static_cast<void>(device->close());
		return EXIT_FAILURE;
	}

	// The dump pipeline forwards the raw packet as a "frame" whose bytes_per_pixel is its length
	const Frame* raw = frames[Frame::Depth];
	Sample sample;
	sample.packet.assign(raw->data, raw->data + raw->bytes_per_pixel);

	size_t p0_length = 0, x_length = 0, z_length = 0, lut_length = 0;
	const unsigned char* p0 = pipeline->getDepthP0Tables(&p0_length);
	const float* x = pipeline->getDepthXTable(&x_length);
	const float* z = pipeline->getDepthZTable(&z_length);
	const short* lut = pipeline->getDepthLookupTable(&lut_length);
	sample.p0.assign(p0, p0 + p0_length);
	sample.x.assign(x, x + x_length);
	sample.z.assign(z, z + z_length);
	sample.lut.assign(lut, lut + lut_length);

	listener.release(frames);
	static_cast<void>(device->stop());
	static_cast<void>(device->close());

	const bool ok = sample.packet.size() == 10 * subpacket_size && write_file(directory + "/packet.bin", sample.packet)
		&& write_file(directory + "/p0.bin", sample.p0) && write_file(directory + "/x.bin", sample.x)
		&& write_file(directory + "/z.bin", sample.z) && write_file(directory + "/lut.bin", sample.lut);
	std::fprintf(stderr, "packet %zu bytes, p0 %zu, x %zu, z %zu, lut %zu: %s\n", sample.packet.size(), sample.p0.size(),
		sample.x.size(), sample.z.size(), sample.lut.size(), ok ? "written" : "NOT WRITTEN");
	return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}

/** Keeps the first depth and infrared image. */
class ImageListener : public FrameListener
{
public:
	bool onNewFrame(Frame::Type type, Frame* frame) override
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (type == Frame::Depth && depth.empty())
			depth.assign(reinterpret_cast<const float*>(frame->data), reinterpret_cast<const float*>(frame->data) + pixels);
		if (type == Frame::Ir && ir.empty())
			ir.assign(reinterpret_cast<const float*>(frame->data), reinterpret_cast<const float*>(frame->data) + pixels);
		ready_.notify_all();
		return false;
	}

	bool wait()
	{
		std::unique_lock<std::mutex> lock(mutex_);
		return ready_.wait_for(lock, std::chrono::seconds(30), [this] { return !depth.empty() && !ir.empty(); });
	}

	std::vector<float> depth, ir;

private:
	std::mutex mutex_;
	std::condition_variable ready_;
};

/** The first depth and infrared image the named backend makes of the sample. False if it cannot be used here. */
bool process(const std::string& name, const Sample& sample, ImageListener& images)
{
	std::unique_ptr<PacketPipeline> pipeline = createPacketPipeline(name);
	if (!pipeline)
		return false;
	DepthPacketProcessor& processor = *pipeline->getDepthPacketProcessor();
	if (!processor.good())
		return false;

	processor.setFrameListener(&images);
	processor.loadXZTables(sample.x.data(), sample.z.data());
	processor.loadLookupTable(sample.lut.data());
	std::vector<unsigned char> p0 = sample.p0;
	processor.loadP0TablesFromCommandResponse(p0.data(), p0.size());

	// A packet is handed on when the next one starts, so send two
	DataCallback& parser = *pipeline->getIrPacketParser();
	for (uint32_t sequence = 1; sequence <= 2; ++sequence)
	{
		for (uint32_t sub = 0; sub < 10; ++sub)
		{
			std::vector<unsigned char> chunk(subpacket_size + sizeof(DepthSubPacketFooter));
			std::memcpy(chunk.data(), sample.packet.data() + sub * subpacket_size, subpacket_size);
			DepthSubPacketFooter footer{};
			footer.sequence = sequence;
			footer.subsequence = sub;
			footer.length = subpacket_size;
			std::memcpy(chunk.data() + subpacket_size, &footer, sizeof(footer));
			parser.onDataReceived(chunk.data(), chunk.size());
		}
	}

	const bool arrived = images.wait();
	pipeline.reset(); // before the listener goes
	return arrived;
}

struct Difference
{
	size_t valid_both = 0, valid_only_reference = 0, valid_only_candidate = 0, exceeding = 0;
	double max_diff = 0, mean_signed = 0, median = 0, p99 = 0; ///< of the backend minus the cpu
};

Difference compare(const std::vector<float>& reference, const std::vector<float>& candidate, float tolerance)
{
	Difference d;
	std::vector<double> apart;
	const auto valid = [](float v) { return std::isfinite(v) && v > 0; };
	for (size_t i = 0; i < pixels; ++i)
	{
		const bool a = valid(reference[i]), b = valid(candidate[i]);
		d.valid_only_reference += a && !b;
		d.valid_only_candidate += !a && b;
		if (a && b)
		{
			++d.valid_both;
			const double signed_diff = static_cast<double>(candidate[i]) - reference[i];
			const double diff = std::fabs(signed_diff);
			d.max_diff = std::max(d.max_diff, diff);
			d.mean_signed += signed_diff;
			d.exceeding += diff > tolerance;
			apart.push_back(diff);
		}
	}
	if (!apart.empty())
	{
		d.mean_signed /= static_cast<double>(apart.size());
		std::sort(apart.begin(), apart.end());
		d.median = apart[apart.size() / 2];
		d.p99 = apart[apart.size() * 99 / 100];
	}
	return d;
}

void report_difference(const char* what, const Difference& d, float tolerance)
{
	std::fprintf(stderr,
		"  %-5s valid in both %zu, only in cpu %zu, only in backend %zu, > %.2f apart %zu; "
		"apart: median %.4f, 99%% %.4f, max %.4f, mean signed %+.4f\n",
		what, d.valid_both, d.valid_only_reference, d.valid_only_candidate, tolerance, d.exceeding, d.median, d.p99,
		d.max_diff, d.mean_signed);
}

} // namespace

int main(int argc, char** argv)
{
	if (argc == 3 && std::string(argv[1]) == "--capture")
		return capture(argv[2]);

	if (argc < 2)
	{
		std::fprintf(stderr, "usage: depth_equivalence_test <pipeline name> [sample directory]\n"
		                     "       depth_equivalence_test --capture <directory>\n");
		return EXIT_FAILURE;
	}
	const std::string name = argv[1];
	const char* directory = argc >= 3 ? argv[2] : std::getenv("LIBFREENECT2_DEPTH_SAMPLE");
	if (!directory)
	{
		std::fprintf(stderr, "no sample directory given, skipped\n");
		return 77; // SKIP_RETURN_CODE, see CMakeLists.txt
	}

	Sample sample;
	if (!read_sample(directory, sample))
	{
		std::fprintf(stderr, "cannot read a complete sample from %s\n", directory);
		return EXIT_FAILURE;
	}

	setLogLevel(LogLevel::Error);
	ImageListener reference, candidate;
	if (!process("cpu", sample, reference))
	{
		std::fprintf(stderr, "the cpu backend made no image\n");
		return EXIT_FAILURE;
	}
	if (!process(name, sample, candidate))
	{
		std::fprintf(stderr, "%s cannot be used on this machine, skipped\n", name.c_str());
		return 77;
	}

	const size_t cpu_valid = static_cast<size_t>(std::count_if(reference.depth.begin(), reference.depth.end(),
		[](float v) { return std::isfinite(v) && v > 0; }));
	std::fprintf(stderr, "cpu makes %zu valid depth pixels of %zu\n", cpu_valid, pixels);

	const Difference depth = compare(reference.depth, candidate.depth, 1.0f);
	const Difference ir = compare(reference.ir, candidate.ir, 1.0f);
	report_difference("depth", depth, 1.0f);
	report_difference("ir", ir, 1.0f);

	CHECK(cpu_valid > pixels / 10); // the sample shows something, or this test proves nothing

	// The backends round differently and a few pixels on edges fall on the other side of a filter threshold
	CHECK(depth.valid_only_reference + depth.valid_only_candidate < depth.valid_both / 100);
	CHECK(depth.median < 0.01);
	CHECK(depth.exceeding < depth.valid_both / 1000);
	CHECK(ir.exceeding < pixels / 1000);
	return report("depth_equivalence_test");
}
