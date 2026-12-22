#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <drivers/drv_hrt.h>
#include <errno.h>
#include <fcntl.h>
#include <malloc.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

extern "C" __EXPORT int sd_region_main(int argc, char *argv[]);

static constexpr size_t LEN = 4096;
static const struct { const char *name; uintptr_t lo, hi; } regions[] = {
	{"AXI", 0x24000000, 0x24080000}, {"SRAM123", 0x30000000, 0x30048000},
	{"SRAM4", 0x38000000, 0x38010000}, {"DTCM", 0x20000000, 0x20020000},
};

static uint8_t *get(uintptr_t lo, uintptr_t hi)
{
	/* hold on to blocks elsewhere until the allocator hands out one in the wanted region */
	static uint8_t *held[200];
	int n = 0;
	uint8_t *found = nullptr;

	while (n < 200) {
		uint8_t *p = (uint8_t *)memalign(32, LEN);

		if (!p) { break; }

		if ((uintptr_t)p >= lo && (uintptr_t)p + LEN <= hi) { found = p; break; }

		held[n++] = p;
	}

	while (n > 0) { free(held[--n]); }

	return found;
}

static void run(const char *name, uint8_t *b)
{
	const char *f = "/fs/microsd/bt_region";
	int fd = open(f, O_CREAT | O_RDWR | O_TRUNC, 0666);

	if (fd < 0) { PX4_ERR("REGION %s open errno %d", name, errno); return; }

	memset(b, 0xa5, LEN);
	hrt_abstime t = hrt_absolute_time(), worst = 0;
	int w = 0, r = 0, bad = 0, ew = 0, er = 0;

	for (; w < 128; w++) {
		b[0] = w;
		hrt_abstime s = hrt_absolute_time();
		ssize_t k = write(fd, b, LEN);
		worst = hrt_elapsed_time(&s) > worst ? hrt_elapsed_time(&s) : worst;

		if (k != (ssize_t)LEN) { ew = errno; break; }
	}

	fsync(fd);
	uint32_t tw = hrt_elapsed_time(&t);
	lseek(fd, 0, SEEK_SET);
	t = hrt_absolute_time();

	for (; r < w; r++) {
		memset(b, 0, LEN);
		ssize_t k = read(fd, b, LEN);

		if (k != (ssize_t)LEN) { er = errno; break; }

		if (b[0] != (uint8_t)r || b[LEN - 1] != 0xa5) { bad++; }
	}

	uint32_t tr = hrt_elapsed_time(&t);
	close(fd);
	PX4_INFO("REGION %s buf %p write %d/128 errno %d %u KB/s worst %u us, read %d errno %d %u KB/s, mismatches %d", name, b,
		 w, ew, (unsigned)(w * 4000000ull / (tw + 1)), (unsigned)worst, r, er, (unsigned)(r * 4000000ull / (tr + 1)), bad);
	fd = open("/fs/microsd/bt_probe", O_CREAT | O_WRONLY | O_TRUNC, 0666);
	PX4_INFO("REGION %s afterwards: create file %s errno %d", name, fd >= 0 ? "ok" : "FAILED", fd >= 0 ? 0 : errno);

	if (fd >= 0) { close(fd); unlink("/fs/microsd/bt_probe"); unlink(f); }
}

int sd_region_main(int argc, char *argv[])
{
	for (auto &g : regions) {
		uint8_t *b = get(g.lo, g.hi);

		if (!b) { PX4_INFO("REGION %s not available in the heap", g.name); continue; }

		run(g.name, b);
		free(b);
	}

	PX4_INFO("REGION done");
	return 0;
}
