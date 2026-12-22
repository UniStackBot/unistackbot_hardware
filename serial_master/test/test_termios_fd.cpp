#include "unistackbot_serial/termios_transport.hpp"

#include <cerrno>
#include <cstdio>
#include <string>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace
{
int observed_fd = -1;
int reused_fd = -1;
unsigned close_count = 0;
}

extern "C" int __real_close(int fd);
extern "C" int __wrap_ioctl(int fd, unsigned long request, ...)
{
	if (request == TIOCEXCL)
	{
		// 允许普通文件越过独占握手，随后真实 tcgetattr 会拒绝。
		observed_fd = fd;
		return 0;
	}
	errno = ENOTTY;
	return -1;
}

extern "C" int __wrap_close(int fd)
{
	if (fd != observed_fd)
	{
		return __real_close(fd);
	}
	++close_count;
	const int result = __real_close(fd);
	if (close_count == 1)
	{
		reused_fd = open("/dev/null", O_RDONLY | O_CLOEXEC);
	}
	return result;
}

int main()
{
	std::string error;
	const auto transport = unistackbot_serial::TermiosTransport::open("/dev/null", 115200, error);
	const bool same_fd_live = reused_fd >= 0 && reused_fd == observed_fd && fcntl(reused_fd, F_GETFD) >= 0;
	if (reused_fd >= 0)
	{
		(void)__real_close(reused_fd);
	}
	if (transport || error.find("tcgetattr") == std::string::npos || !same_fd_live || close_count != 1)
	{
		std::printf("FAIL P0-1: reused fd=%d original=%d closes=%u error=%s\n", reused_fd, observed_fd, close_count, error.c_str());
		return 1;
	}
	std::puts("PASS P0-1: configuration failure closes once, a reused descriptor remains open");
	return 0;
}
