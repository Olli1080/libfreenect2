/** libFuzzer target for the CPU depth decoding: packet data and calibration as the device might deliver them.
 *
 * One input is one 512x424 frame, so a run tries few inputs but many pixel values. The input does not hold the data
 * itself, it says how to fill the packet and the tables.
 */

#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/ir_camera_tables.h>
#include <libfreenect2/logger.h>
#include <libfreenect2/protocol/response.h>

#include <fuzzer/FuzzedDataProvider.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

using namespace libfreenect2;

namespace
{

constexpr size_t packet_size = 10 * (512 * 424 * 11 / 8);

class Listener : public FrameListener
{
public:
	bool take_over = false;

	bool onNewFrame(Frame::Type, Frame* frame) override
	{
		const float* pixels = reinterpret_cast<const float*>(frame->data);
		volatile float sink = pixels[0];
		sink = pixels[frame->width * frame->height - 1];
		(void)sink;
		if (take_over)
			delete frame;
		return take_over;
	}
};

/** Random bytes, one repeated word, or the repeated bytes of the input. */
void fill(FuzzedDataProvider& input, unsigned char* out, size_t size)
{
	switch (input.ConsumeIntegralInRange(0, 2))
	{
	case 0:
	{
		uint64_t state = input.ConsumeIntegral<uint64_t>() | 1;
		for (size_t i = 0; i + 8 <= size; i += 8)
		{
			state ^= state << 13;
			state ^= state >> 7;
			state ^= state << 17;
			std::memcpy(out + i, &state, 8);
		}
		break;
	}
	case 1:
	{
		const uint16_t word = input.ConsumeIntegral<uint16_t>();
		for (size_t i = 0; i + 2 <= size; i += 2)
			std::memcpy(out + i, &word, 2);
		break;
	}
	default:
	{
		std::vector<unsigned char> pattern = input.ConsumeBytes<unsigned char>(input.ConsumeIntegralInRange(1, 96));
		if (pattern.empty())
			pattern.push_back(0);
		for (size_t i = 0; i < size; ++i)
			out[i] = pattern[i % pattern.size()];
		break;
	}
	}
}

float any_float(FuzzedDataProvider& input)
{
	const float special[] = {0.0f, -0.0f, 1.0f, -1.0f, 1e-30f, 1e30f, std::numeric_limits<float>::infinity(),
	                         -std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()};
	return input.ConsumeBool() ? input.PickValueInArray(special) : input.ConsumeFloatingPoint<float>();
}

/** A table made of a few values, in an order that puts them next to each other in many ways. */
void fill_table(FuzzedDataProvider& input, std::vector<float>& table)
{
	float values[5];
	for (float& value : values)
		value = any_float(input);
	const size_t step = input.ConsumeIntegralInRange<size_t>(1, 600);
	for (size_t i = 0; i < table.size(); ++i)
		table[i] = values[(i / step + i % 7) % 5];
}

} // namespace

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
	setLogLevel(LogLevel::None);
	return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
	// what the library derives from plausible camera parameters; its lookup table is the same for all of them
	static const Freenect2Device::IrCameraParams plausible = {365.0f, 365.0f, 256.0f, 212.0f, 0.09f, -0.27f, 0.09f, 0, 0};
	static const IrCameraTables defaults(plausible);
	static CpuDepthPacketProcessor processor;
	static std::unique_ptr<unsigned char[]> packet_data(new unsigned char[packet_size]);
	static std::unique_ptr<unsigned char[]> p0(new unsigned char[sizeof(protocol::P0TablesResponse)]);
	static std::vector<float> x_table(DepthPacketProcessor::TABLE_SIZE), z_table(DepthPacketProcessor::TABLE_SIZE);

	FuzzedDataProvider input(data, size);
	Listener listener;
	listener.take_over = input.ConsumeBool();

	DepthPacketProcessor::Config config;
	config.EnableBilateralFilter = input.ConsumeBool();
	config.EnableEdgeAwareFilter = input.ConsumeBool();
	if (input.ConsumeBool())
	{
		config.MinDepth = any_float(input);
		config.MaxDepth = any_float(input);
	}
	processor.setConfiguration(config);

	switch (input.ConsumeIntegralInRange(0, 15))
	{
	case 0: // tables computed from any camera parameters, as setIrCameraParams() does
	{
		Freenect2Device::IrCameraParams params;
		params.fx = any_float(input);
		params.fy = any_float(input);
		params.cx = any_float(input);
		params.cy = any_float(input);
		params.k1 = any_float(input);
		params.k2 = any_float(input);
		params.k3 = any_float(input);
		params.p1 = any_float(input);
		params.p2 = any_float(input);
		const IrCameraTables tables(params);
		processor.loadXZTables(tables.xtable.data(), tables.ztable.data());
		break;
	}
	case 1:
	case 2:
	case 3:
		fill_table(input, x_table);
		fill_table(input, z_table);
		processor.loadXZTables(x_table.data(), z_table.data());
		break;
	default:
		processor.loadXZTables(defaults.xtable.data(), defaults.ztable.data());
		break;
	}
	processor.loadLookupTable(defaults.lut.data());

	fill(input, p0.get(), sizeof(protocol::P0TablesResponse));
	processor.loadP0TablesFromCommandResponse(p0.get(), sizeof(protocol::P0TablesResponse));

	fill(input, packet_data.get(), packet_size);
	DepthPacket packet{};
	packet.buffer = packet_data.get();
	packet.buffer_length = packet_size;
	processor.setFrameListener(&listener);
	processor.process(packet);
	return 0;
}
