/** libFuzzer target for the color stream parser: whatever the device sends, in whatever pieces.
 *
 * Besides raw bytes the input builds packets that are almost right, since only those get past the magic numbers.
 */

#include <libfreenect2/logger.h>
#include <libfreenect2/rgb_packet_processor.h>
#include <libfreenect2/rgb_packet_stream_parser.h>

#include <fuzzer/FuzzedDataProvider.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

using namespace libfreenect2;

namespace
{

/** The layout in rgb_packet_stream_parser.cpp */
struct Footer
{
	uint32_t magic_header, sequence, filler_length, unknown1, unknown2, timestamp;
	float exposure, gain;
	uint32_t magic_footer, packet_size;
	float gamma;
	uint32_t unknown4[3];
};
static_assert(sizeof(Footer) == 56, "footer layout");

unsigned long long processed = 0;

class Processor : public BaseRgbPacketProcessor
{
public:
	bool is_ready = true;

	bool ready() const override { return is_ready; }

	void process(const RgbPacket& packet) override
	{
		volatile unsigned char sink = packet.jpeg_buffer[0];
		sink = packet.jpeg_buffer[packet.jpeg_buffer_length - 1];
		(void)sink;
		++processed;
	}

	void allocateBuffer(RgbPacket& packet, size_t size) override
	{
		static std::unique_ptr<unsigned char[]> memory(new unsigned char[size]); // exactly as large as asked for
		buffer_.data = memory.get();
		buffer_.capacity = size;
		buffer_.length = 0;
		packet.memory = &buffer_;
	}

	void releaseBuffer(RgbPacket& packet) override { packet.memory = nullptr; }

private:
	Buffer buffer_{};
};

void feed(RgbPacketStreamParser& parser, const unsigned char* data, size_t length)
{
	std::unique_ptr<unsigned char[]> block(new unsigned char[length]);
	if (length > 0) // an empty vector has no data pointer
		std::memcpy(block.get(), data, length);
	parser.onDataReceived(block.get(), length);
}

/** Sequence and magic, "JPEG" data, filler and footer, with some fields off now and then. */
std::vector<unsigned char> make_packet(FuzzedDataProvider& input)
{
	auto value = [&input](uint32_t right) { return input.ConsumeIntegralInRange(0, 7) ? right : input.ConsumeIntegral<uint32_t>(); };

	const uint32_t sequence = input.ConsumeIntegralInRange<uint32_t>(0, 3);
	std::vector<unsigned char> packet(8, 0x42);
	std::memcpy(packet.data(), &sequence, sizeof(sequence));

	const std::vector<unsigned char> jpeg = input.ConsumeBytes<unsigned char>(input.ConsumeIntegralInRange(0, 64));
	packet.insert(packet.end(), jpeg.begin(), jpeg.end());
	if (input.ConsumeIntegralInRange(0, 3))
		packet.insert(packet.end(), {0xff, 0xd9});
	packet.insert(packet.end(), input.ConsumeIntegralInRange(0, 5), 0xa5);
	const uint32_t filler = input.ConsumeIntegralInRange<uint32_t>(0, 32);
	packet.insert(packet.end(), filler, 'Z');

	Footer footer{};
	footer.magic_header = value(0x39393939);
	footer.sequence = value(sequence);
	footer.filler_length = value(filler);
	footer.magic_footer = value(0x42424242);
	footer.packet_size = value(static_cast<uint32_t>(packet.size() + sizeof(footer)));
	const auto* bytes = reinterpret_cast<const unsigned char*>(&footer);
	packet.insert(packet.end(), bytes, bytes + sizeof(footer));
	return packet;
}

void report()
{
	std::fprintf(stderr, "rgb_parser_fuzz: %llu packets reached the processor\n", processed);
}

} // namespace

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
	setLogLevel(LogLevel::None);
	std::atexit(report);
	return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
	FuzzedDataProvider input(data, size);
	Processor processor;
	RgbPacketStreamParser parser;
	parser.setPacketProcessor(&processor);

	for (int operation = 0; operation < 48 && input.remaining_bytes() > 0; ++operation)
	{
		switch (input.ConsumeIntegralInRange<int>(0, 9))
		{
		case 0:
		{
			const auto raw = input.ConsumeBytes<unsigned char>(input.ConsumeIntegralInRange(0, 256));
			feed(parser, raw.data(), raw.size());
			break;
		}
		case 1: // more than the parser's two megabytes, in one or several blocks
		{
			static const std::vector<unsigned char> large(1100 * 1024, 0x5a);
			if (input.ConsumeIntegralInRange(0, 15) == 0)
				feed(parser, large.data(), large.size());
			break;
		}
		case 2:
			processor.is_ready = input.ConsumeBool();
			break;
		case 3:
			parser.setPacketProcessor(input.ConsumeBool() ? &processor : nullptr);
			parser.setPacketProcessor(&processor);
			break;
		default:
		{
			const auto packet = make_packet(input);
			const size_t split = input.ConsumeIntegralInRange<size_t>(0, packet.size());
			feed(parser, packet.data(), split);
			feed(parser, packet.data() + split, packet.size() - split);
			break;
		}
		}
	}
	return 0;
}
