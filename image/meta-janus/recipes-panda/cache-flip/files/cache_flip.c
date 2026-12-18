// cache_flip.c — bench-flip negative control for the LQR cacheability gate.
//
// Maps the SAME physical window twice: once like the bridge (cacheable,
// no O_SYNC) and once with O_SYNC (forces a non-cacheable device mapping),
// then times 4096 volatile word reads of each against a cacheable heap word
// — mirroring lqr_bridge.cpp window_ratio_once(). Same code path, the only
// difference is the O_SYNC flag, so the ratio must flip from ~1 to >>4.
//
//   cacheable ratio ~= 1   -> matches the 0.9x the bridge logged at boot
//   O_SYNC ratio    >> 4   -> proves the 4.0 gate would SCREAM on a
//                             non-cacheable window (i.e. the gate has teeth)
//
// Usage: ./cache_flip [phys_base_hex] [word_offset]
//   defaults: 0x3fff0000  0   (the lqr-state reserved-memory window, stamp word)

#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

enum { KITERS = 4096, KREPS = 5, MAP_LEN = 4096 };

static double ns_now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e9 + (double)ts.tv_nsec;
}

// One batch: (window read time) / (heap read time), mirroring the bridge.
static double ratio_once(const volatile uint32_t *win) {
    volatile uint32_t sink = 0;
    uint32_t heap = 0;
    volatile uint32_t *hp = &heap;

    sink = *hp; // warm
    double t0 = ns_now();
    for (int i = 0; i < KITERS; ++i) sink = *hp;
    double t1 = ns_now();

    sink = *win; // warm
    double t2 = ns_now();
    for (int i = 0; i < KITERS; ++i) sink = *win;
    double t3 = ns_now();
    (void)sink;

    double heap_ns = t1 - t0, win_ns = t3 - t2;
    return heap_ns > 0.0 ? win_ns / heap_ns : 0.0;
}

// Best (least-perturbed) of KREPS batches — same as window_ratio().
static double best_ratio(const volatile uint32_t *win) {
    double best = 1e300;
    for (int r = 0; r < KREPS; ++r) {
        double x = ratio_once(win);
        if (x < best) best = x;
    }
    return best;
}

static volatile uint32_t *map_window(uintptr_t phys, int extra_flags) {
    int fd = open("/dev/mem", O_RDWR | O_CLOEXEC | extra_flags);
    if (fd < 0) { perror("open /dev/mem"); return NULL; }
    void *b = mmap(NULL, MAP_LEN, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                   (off_t)phys);
    close(fd);
    if (b == MAP_FAILED) { perror("mmap"); return NULL; }
    return (volatile uint32_t *)b;
}

int main(int argc, char **argv) {
    uintptr_t phys = (argc > 1) ? strtoull(argv[1], NULL, 0) : 0x3fff0000ULL;
    size_t off = (argc > 2) ? strtoull(argv[2], NULL, 0) : 0;

    const volatile uint32_t *cached = map_window(phys, 0);        // like the bridge
    const volatile uint32_t *uncached = map_window(phys, O_SYNC); // the flip
    if (!cached || !uncached) return 1;

    double rc = best_ratio(cached + off);
    double ru = best_ratio(uncached + off);

    printf("phys=%#lx word=%zu\n", (unsigned long)phys, off);
    printf("  cacheable (no O_SYNC): %6.2fx heap   %s\n", rc,
           rc > 4.0 ? "(SUSPECT)" : "(ok, cacheable)");
    printf("  O_SYNC    (flipped)  : %6.2fx heap   %s\n", ru,
           ru > 4.0 ? "(SCREAMS - gate has teeth)" : "(did not flip?!)");
    printf("  flip factor          : %6.2fx\n", rc > 0.0 ? ru / rc : 0.0);
    return 0;
}
