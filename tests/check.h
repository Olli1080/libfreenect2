/** The few things a test executable needs. Include it in one translation unit per executable. */

#ifndef TESTS_CHECK_H_
#define TESTS_CHECK_H_

#include <cstdio>
#include <cstdlib>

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

/** The return value of main(). */
inline int report(const char* name)
{
	if (failures != 0)
	{
		std::fprintf(stderr, "%d check(s) failed\n", failures);
		return EXIT_FAILURE;
	}
	std::printf("%s: ok\n", name);
	return EXIT_SUCCESS;
}

} // namespace

#endif // TESTS_CHECK_H_
