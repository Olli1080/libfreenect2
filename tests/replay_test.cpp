/** Tests for the replay device: start/stop, frame file names and frame delivery.
 *
 * Needs no Kinect: depth frame files are synthesized in a temporary directory, and DumpPacketPipeline hands
 * every packet to the listener unchanged.
 *
 * Run one case per process, `replay_test <case>`: a broken replay device crashes or hangs rather than fails.
 */

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/pipeline_factory.h>
#include <libfreenect2/frame_listener.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace libfreenect2;
namespace fs = std::filesystem;

namespace
{

int failures = 0;

#define CHECK(cond)                                                              \
	do                                                                           \
	{                                                                            \
		if (!(cond))                                                             \
		{                                                                        \
			std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
			++failures;                                                          \
		}                                                                        \
	} while (false)

constexpr size_t depth_packet_size = 10 * (512 * 424 * 11 / 8);

struct Received
{
	uint32_t timestamp;
	uint32_t sequence;
	std::vector<unsigned char> data;
};

class RecordingListener : public FrameListener
{
public:
	bool onNewFrame(Frame::Type type, Frame* frame) override
	{
		if (type == Frame::Depth)
		{
			std::lock_guard lock(mutex_);
			// For raw frames bytes_per_pixel is the buffer size
			frames_.push_back({frame->timestamp, frame->sequence, {frame->data, frame->data + frame->bytes_per_pixel}});
		}
		return false;
	}

	/** Waits until `count` depth frames arrived, or two seconds have passed. */
	std::vector<Received> wait_for(size_t count)
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
		while (std::chrono::steady_clock::now() < deadline)
		{
			{
				std::lock_guard lock(mutex_);
				if (frames_.size() >= count)
					return frames_;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		std::lock_guard lock(mutex_);
		return frames_;
	}

private:
	std::mutex mutex_;
	std::vector<Received> frames_;
};

class TempDir
{
public:
	explicit TempDir(const std::string& name) : path_(fs::temp_directory_path() / ("freenect2-replay-" + name))
	{
		fs::remove_all(path_);
		fs::create_directories(path_);
	}
	~TempDir()
	{
		std::error_code ignored;
		fs::remove_all(path_, ignored);
	}

	std::string write(const std::string& relative, const std::vector<unsigned char>& data) const
	{
		const fs::path file = path_ / relative;
		fs::create_directories(file.parent_path());
		std::ofstream(file, std::ios::binary).write(reinterpret_cast<const char*>(data.data()), data.size());
		return file.string();
	}

private:
	fs::path path_;
};

std::vector<unsigned char> packet_of(unsigned char value)
{
	return std::vector<unsigned char>(depth_packet_size, value);
}

/** Replays `files` and returns the depth frames, after waiting for `expected` of them. */
std::vector<Received> replay(const std::vector<std::string>& files, size_t expected)
{
	RecordingListener listener;
	Freenect2Replay context;
	Freenect2Device* device = context.openDevice(files, new DumpPacketPipeline());
	device->setIrAndDepthFrameListener(&listener);

	CHECK(device->start());
	std::vector<Received> frames = listener.wait_for(expected);
	CHECK(device->stop());
	device->close();
	return frames;
}

void test_stop_without_start()
{
	Freenect2Replay context;
	Freenect2Device* device = context.openDevice({}, new DumpPacketPipeline());
	CHECK(!device->stop());
	CHECK(!device->reboot()); // there is no Kinect behind it
	CHECK(device->close());
}

void test_stop_twice()
{
	Freenect2Replay context;
	Freenect2Device* device = context.openDevice({}, new DumpPacketPipeline());
	CHECK(device->start());
	CHECK(device->stop());
	CHECK(!device->stop());
}

void test_start_twice()
{
	Freenect2Replay context;
	Freenect2Device* device = context.openDevice({}, new DumpPacketPipeline());
	CHECK(device->start());
	CHECK(!device->start());
	CHECK(device->stop());
	CHECK(device->start()); // usable again after stop()
	CHECK(device->stop());
}

void test_documented_file_name()
{
	TempDir dir("documented");
	const auto frames = replay({dir.write("frame_1000_7.depth", packet_of(1))}, 1);
	CHECK(frames.size() == 1);
	if (frames.size() == 1)
	{
		CHECK(frames[0].timestamp == 1000);
		CHECK(frames[0].sequence == 7);
	}
}

void test_underscores_in_path_and_prefix()
{
	TempDir dir("underscores");
	const auto frames = replay({dir.write("take_1.2/my_rec_2000_3.depth", packet_of(1))}, 1);
	CHECK(frames.size() == 1);
	if (frames.size() == 1)
	{
		CHECK(frames[0].timestamp == 2000);
		CHECK(frames[0].sequence == 3);
	}
}

void test_malformed_names_are_skipped()
{
	TempDir dir("malformed");
	const auto data = packet_of(1);
	const auto frames = replay({
		dir.write("00001.depth", data),
		dir.write("frame_1000.depth", data),
		dir.write("frame_abc_1.depth", data),
		dir.write("frame_1000_1x.depth", data),
		dir.write("frame__1.depth", data),
		dir.write("frame_3000_4.depth", data),
	}, 1);
	CHECK(frames.size() == 1);
	if (!frames.empty())
		CHECK(frames[0].timestamp == 3000);
}

void test_all_frames_are_delivered()
{
	TempDir dir("all");
	std::vector<std::string> files;
	for (int i = 1; i <= 5; ++i)
		files.push_back(dir.write("f_" + std::to_string(100 * i) + "_" + std::to_string(i) + ".depth",
		                          packet_of(static_cast<unsigned char>(i))));

	const auto frames = replay(files, files.size());
	CHECK(frames.size() == files.size());
	for (size_t i = 0; i < frames.size(); ++i)
	{
		CHECK(frames[i].sequence == i + 1);
		CHECK(frames[i].data == packet_of(static_cast<unsigned char>(i + 1)));
	}
}

void test_binary_content()
{
	// Ctrl-Z and CR LF are what a file opened in text mode mangles on Windows
	std::vector<unsigned char> data = packet_of(0);
	data[0] = '\r';
	data[1] = '\n';
	data[2] = 0x1a;
	data.back() = 0x1a;

	TempDir dir("binary");
	const auto frames = replay({dir.write("frame_1000_1.depth", data)}, 1);
	CHECK(frames.size() == 1);
	if (frames.size() == 1)
		CHECK(frames[0].data == data);
}

void test_cpu_decoding_without_calibration()
{
	// A replay device has no calibration unless the application provides it: no depth, but no crash either
	TempDir dir("uncalibrated");
	RecordingListener listener;
	Freenect2Replay context;
	Freenect2Device* device = context.openDevice({dir.write("frame_1000_1.depth", packet_of(1))}, new CpuPacketPipeline());
	device->setIrAndDepthFrameListener(&listener);

	CHECK(device->start());
	std::this_thread::sleep_for(std::chrono::milliseconds(1000));
	CHECK(device->stop());
	CHECK(listener.wait_for(0).empty());
}

void test_pipeline_ownership()
{
	Freenect2Replay context;
	// handed over as unique_ptr, no release() needed
	CHECK(context.openDevice({}, std::make_unique<DumpPacketPipeline>()) != nullptr);
	CHECK(context.openDevice({}, createPacketPipeline("cpu")) != nullptr);
	// an unknown name gives no pipeline: no device, and no crash
	CHECK(context.openDevice({}, createPacketPipeline("no such backend")) == nullptr);
	CHECK(context.openDevice({}, static_cast<const PacketPipeline*>(nullptr)) == nullptr);
}

} // namespace

int main(int argc, char** argv)
{
	const struct
	{
		const char* name;
		void (*run)();
	} tests[] = {
		{"stop_without_start", test_stop_without_start},
		{"stop_twice", test_stop_twice},
		{"start_twice", test_start_twice},
		{"documented_file_name", test_documented_file_name},
		{"underscores_in_path_and_prefix", test_underscores_in_path_and_prefix},
		{"malformed_names_are_skipped", test_malformed_names_are_skipped},
		{"all_frames_are_delivered", test_all_frames_are_delivered},
		{"binary_content", test_binary_content},
		{"cpu_decoding_without_calibration", test_cpu_decoding_without_calibration},
		{"pipeline_ownership", test_pipeline_ownership},
	};

	for (const auto& test : tests)
	{
		if (argc == 2 && test.name == std::string(argv[1]))
		{
			test.run();
			return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
		}
	}
	std::fprintf(stderr, "usage: replay_test <case>\n");
	return EXIT_FAILURE;
}
