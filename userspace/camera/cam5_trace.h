/* Temporary cam=5 startup diagnostics. Keep the caller's errno intact. */
#pragma once
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <unistd.h>

static void cam5_trace(const char *, ...) __attribute__((format(printf, 1, 2)));
static void
cam5_trace(const char *format, ...)
{
	int saved = errno;
	char line[240];
	va_list ap;
	int n = snprintf(line, sizeof(line), "cam5trace: ");
	va_start(ap, format);
	n += vsnprintf(line + n, sizeof(line) - n, format, ap);
	va_end(ap);
	if (n > 0) {
		if (n > (int)sizeof(line) - 2) { n = sizeof(line) - 2; }
		line[n++] = '\n';
		int fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
		if (fd < 0 || write(fd, line, n) < 0) { (void)write(2, line, n); }
		if (fd >= 0) { close(fd); }
	}
	errno = saved;
}
