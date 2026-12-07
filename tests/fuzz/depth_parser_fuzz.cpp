/** libFuzzer target for the depth stream parser: whatever the device sends, in whatever pieces.
 *
 * Plain random bytes would get nowhere, the parser only looks at a footer when a block completes a subpacket of
 * 300 KB exactly. So the input chooses footer fields, block lengths and what happens between blocks.
 */

#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/logger.h>

#include <fuzzer/FuzzedDataProvider.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>

using namespace libfreenect2;

namespace
{

constexpr size_t subpacket_size = 512 * 424 * 11 / 8;
constexpr size_t block_size = subpacket_size + sizeof(DepthSubPacketFooter);

unsigned long long processed = 0; // how deep the runs get, printed at the end

class Processor : public BaseDepthPacketProcessor
{
public:
	bool is_ready = true;

	bool ready() const override { return is_ready; }

	void process(const DepthPacket& packet) override
	{
		// both ends of what the parser claims to hand over
		volatile unsigned char sink = packet.buffer[0];
		sink = packet.buffer[packet.buffer_length - 1];
		(void)sink;
		++processed;
	}

	void allocateBuffer(DepthPacket& packet, size_t size) override
	{
		static std::unique_ptr<unsigned char[]> memory(new unsigned char[size]); // exactly as large as asked for
		buffer_.data = memory.get();
		buffer_.capacity = size;
		buffer_.length = 0;
		packet.memory = &buffer_;
	}

	void releaseBuffer(DepthPacket& packet) override { packet.memory = nullptr; }

private:
	Buffer buffer_{};
};

/** A block of `length` bytes that ends in `footer`, handed over in one or two pieces of exactly their size. */
void feed(DepthPacketStreamParser& parser, const DepthSubPacketFooter& footer, size_t length, size_t split)
{
	std::unique_ptr<unsigned char[]> block(new unsigned char[length]);
	if (length >= sizeof(footer))
		std::memcpy(block.get() + length - sizeof(footer), &footer, sizeof(footer));

	if (split == 0 || split >= length)
	{
		parser.onDataReceived(block.get(), length);
		return;
	}
	std::unique_ptr<unsigned char[]> head(new unsigned char[split]);
	std::unique_ptr<unsigned char[]> tail(new unsigned char[length - split]);
	std::memcpy(head.get(), block.get(), split);
	std::memcpy(tail.get(), block.get() + split, length - split);
	parser.onDataReceived(head.get(), split);
	parser.onDataReceived(tail.get(), length - split);
}

void report()
{
	std::fprintf(stderr, "depth_parser_fuzz: %llu packets reached the processor\n", processed);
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
	DepthPacketStreamParser parser;
	parser.setPacketProcessor(&processor);

	for (int operation = 0; operation < 48 && input.remaining_bytes() > 0; ++operation)
	{
		DepthSubPacketFooter footer{};
		footer.sequence = input.ConsumeBool() ? input.ConsumeIntegralInRange<uint32_t>(0, 3) : input.ConsumeIntegral<uint32_t>();
		footer.length = subpacket_size;

		switch (input.ConsumeIntegralInRange<int>(0, 6))
		{
		case 0: // all ten subpackets of a packet, so that complete packets are common
			for (uint32_t sub = 0; sub < 10; ++sub)
			{
				footer.subsequence = sub;
				feed(parser, footer, block_size, 0);
			}
			break;
		case 1: // one subpacket with any number
			footer.subsequence = input.ConsumeBool() ? input.ConsumeIntegralInRange<uint32_t>(0, 12) : input.ConsumeIntegral<uint32_t>();
			feed(parser, footer, block_size, input.ConsumeIntegralInRange<size_t>(0, block_size));
			break;
		case 2: // a footer whose fields or block length do not fit
			footer.subsequence = input.ConsumeIntegral<uint32_t>();
			footer.length = input.ConsumeBool() ? input.ConsumeIntegralInRange<uint32_t>(0, block_size)
			                                    : input.ConsumeIntegral<uint32_t>();
			feed(parser, footer, input.ConsumeIntegralInRange<size_t>(1, block_size + 64),
			     input.ConsumeIntegralInRange<size_t>(0, block_size));
			break;
		case 3:
			parser.onDataReceived(nullptr, 0); // resynchronize
			break;
		case 4:
			parser.setFrameStride(input.ConsumeIntegralInRange<unsigned>(0, 4));
			break;
		case 5:
			processor.is_ready = input.ConsumeBool();
			break;
		default:
			parser.setPacketProcessor(input.ConsumeBool() ? &processor : nullptr);
			break;
		}
	}

	parser.setPacketProcessor(nullptr); // hand the shared noop buffer handling back as the library does
	return 0;
}
