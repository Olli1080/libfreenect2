/*
 * This file is part of the OpenKinect Project. http://www.openkinect.org
 *
 * This code is licensed to you under the terms of the Apache License, version
 * 2.0, or, at your option, the terms of the GNU General Public License,
 * version 2.0. See the APACHE20 and GPL2 files for the text of the licenses,
 * or the following URLs:
 * http://www.apache.org/licenses/LICENSE-2.0
 * http://www.gnu.org/licenses/gpl-2.0.txt
 */

/** @file command_transaction_test.cpp What the device's "response complete" packet is read as. */

#include <libfreenect2/protocol/command_transaction.h>

#include <cstdio>
#include <cstring>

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

using libfreenect2::protocol::CommandTransaction;

CommandTransaction::Result packet(uint32_t magic, uint32_t sequence, uint32_t status)
{
	const uint32_t words[4] = {magic, sequence, status, 0};
	CommandTransaction::Result bytes(sizeof(words));
	std::memcpy(bytes.data(), words, sizeof(words));
	return bytes;
}

void test_accepted()
{
	const auto parsed = CommandTransaction::parseResponseComplete(packet(CommandTransaction::ResponseCompleteMagic, 7, 0), 7);
	CHECK(parsed.valid);
	CHECK(parsed.sequence_ok);
	CHECK(parsed.status == 0);
}

void test_status_is_reported()
{
	const auto parsed = CommandTransaction::parseResponseComplete(packet(CommandTransaction::ResponseCompleteMagic, 7, 0x63), 7);
	CHECK(parsed.valid);
	CHECK(parsed.sequence_ok);
	CHECK(parsed.status == 0x63);
}

void test_wrong_sequence()
{
	const auto parsed = CommandTransaction::parseResponseComplete(packet(CommandTransaction::ResponseCompleteMagic, 8, 0), 7);
	CHECK(parsed.valid); // still a response complete, the caller decides what to do
	CHECK(!parsed.sequence_ok);
}

void test_not_a_response_complete()
{
	// wrong magic, e.g. response data
	CHECK(!CommandTransaction::parseResponseComplete(packet(0x06022009, 7, 0), 7).valid);

	// right magic, wrong length
	auto longer = packet(CommandTransaction::ResponseCompleteMagic, 7, 0);
	longer.push_back(0);
	CHECK(!CommandTransaction::parseResponseComplete(longer, 7).valid);
	CHECK(!CommandTransaction::parseResponseComplete(CommandTransaction::Result(), 7).valid);
}

} // namespace

int main()
{
	test_accepted();
	test_status_is_reported();
	test_wrong_sequence();
	test_not_a_response_complete();

	if (failures != 0)
	{
		std::fprintf(stderr, "%d check(s) failed\n", failures);
		return 1;
	}
	std::printf("command_transaction_test passed\n");
	return 0;
}
