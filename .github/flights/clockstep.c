// Shifts the real-time clock of one process by the nanoseconds in /tmp/clock_offset (LD_PRELOAD). The steady clock and all other processes stay as they are.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdint.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
static volatile int64_t *offset;
static int64_t shift(void) {
  if (!offset) { int fd = open("/tmp/clock_offset", O_RDONLY); if (fd < 0) return 0; void *p = mmap(0, 8, PROT_READ, MAP_SHARED, fd, 0); close(fd); if (p == MAP_FAILED) return 0; offset = p; }
  return *offset;
}
int clock_gettime(clockid_t c, struct timespec *t) {
  static int (*real)(clockid_t, struct timespec *); if (!real) real = dlsym(RTLD_NEXT, "clock_gettime");
  int r = real(c, t); if (r == 0 && (c == CLOCK_REALTIME || c == CLOCK_REALTIME_COARSE)) { int64_t n = t->tv_sec * 1000000000LL + t->tv_nsec + shift(); t->tv_sec = n / 1000000000LL; t->tv_nsec = n % 1000000000LL; }
  return r;
}
int gettimeofday(struct timeval *restrict t, void *restrict z) { (void)z; struct timespec s; int r = clock_gettime(CLOCK_REALTIME, &s); t->tv_sec = s.tv_sec; t->tv_usec = s.tv_nsec / 1000; return r; }
time_t time(time_t *t) { struct timespec s; clock_gettime(CLOCK_REALTIME, &s); if (t) *t = s.tv_sec; return s.tv_sec; }
