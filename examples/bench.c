/*
 * Cost per frame, which is the number that decides whether motion can be
 * the gate in front of everything else.
 *
 * Two questions:
 *   - what does detect_height buy?  It is the largest lever in the module.
 *   - does improve_contrast earn its cost?  It is the most expensive
 *     stage after the dilate, and it is on by default.
 *
 * Reported per camera and per seven cameras at 10 fps, because "0.8 ms a
 * frame" means nothing until it is "5% of a core for the fleet".
 */

#include "kilix_motion_detect.h"

#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

enum { W = 640, H = 360, FRAMES = 300, WARMUP = 30 };

#define FNV_OFFSET UINT64_C(1469598103934665603)
#define FNV_PRIME UINT64_C(1099511628211)

/* Fold `value` in at a fixed width, least significant byte first, so the
 * checksum does not depend on the host's integer sizes or byte order. */
static uint64_t hash_uint(uint64_t hash, uint64_t value, unsigned width)
{
    for (unsigned i = 0u; i < width; i++) {
        hash ^= (uint8_t)(value >> (8u * i));
        hash *= FNV_PRIME;
    }
    return hash;
}

static unsigned seed = 1u;

static unsigned next_random(void)
{
    seed = seed * 1103515245u + 12345u;
    return seed >> 16;
}

/* Structured background plus noise, so contrast normalisation sees the
 * dynamic range a real camera has rather than a flat field. */
static void scene(uint8_t *frame, int offset)
{
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            int value = 60 + (x * 120) / W + (y * 50) / H;

            if (((x / 64) + (y / 48)) % 3 == 0) {
                value -= 40;
            }
            value += (int)(next_random() & 7u);
            if (value < 0) { value = 0; }
            if (value > 255) { value = 255; }
            frame[(size_t)y * W + (size_t)x] = (uint8_t)value;
        }
    }
    for (int y = 150; y < 220; y++) {
        for (int x = offset; x < offset + 50 && x < W; x++) {
            if (x < 0) { continue; }
            frame[(size_t)y * W + (size_t)x] = 230u;
        }
    }
}

static double now_ms(void)
{
    struct timespec now;

    (void)clock_gettime(CLOCK_MONOTONIC, &now);
    return (double)now.tv_sec * 1000.0 + (double)now.tv_nsec / 1e6;
}

typedef struct bench_result {
    double milliseconds;
    uint64_t checksum;
} bench_result;

static bench_result run(int detect_height, bool contrast, bool average,
                        int blur_radius, uint8_t *frame)
{
    kmd_config config;
    kmd_detector *detector = NULL;
    kmd_box boxes[64];
    double elapsed = 0.0;
    uint64_t checksum = FNV_OFFSET;

    kmd_config_init(&config);
    config.width = W;
    config.height = H;
    config.detect_height = detect_height;
    config.improve_contrast = contrast;
    config.area_average = average;
    config.blur_radius = blur_radius;
#ifdef KMD_BENCH_PERTURB_DEFAULT
    /* Built only by `make bench` to prove the checksum sees a decision
     * change confined to the default configuration, which runs twice. */
    if (detect_height == 100 && contrast && average && blur_radius == 1) {
        config.threshold = 255;
    }
#endif
    if (!kmd_detector_create(&detector, &config)) {
        return (bench_result){-1.0, 0u};
    }
    seed = 1u;
    for (int i = 0; i < WARMUP; i++) {
        scene(frame, 100);
        (void)kmd_detect(detector, frame, boxes, 64u, NULL);
    }
    for (int i = 0; i < FRAMES; i++) {
        kmd_result result;
        uint32_t fraction_bits;
        size_t count;
        double start;

        scene(frame, 100 + (i % 40));
        start = now_ms();
        count = kmd_detect(detector, frame, boxes, 64u, &result);
        elapsed += now_ms() - start;
        memcpy(&fraction_bits, &result.motion_fraction, sizeof(fraction_bits));
        checksum = hash_uint(checksum, count, 8u);
        checksum = hash_uint(checksum, result.found, 8u);
        checksum = hash_uint(checksum, fraction_bits, 4u);
        checksum = hash_uint(checksum, result.calibrating, 1u);
        checksum = hash_uint(checksum, result.scene_changed, 1u);
        checksum = hash_uint(checksum, result.skipped, 1u);
        for (size_t b = 0u; b < count; b++) {
            checksum = hash_uint(checksum, (uint32_t)boxes[b].x0, 4u);
            checksum = hash_uint(checksum, (uint32_t)boxes[b].y0, 4u);
            checksum = hash_uint(checksum, (uint32_t)boxes[b].x1, 4u);
            checksum = hash_uint(checksum, (uint32_t)boxes[b].y1, 4u);
        }
    }
    kmd_detector_free(detector);
    return (bench_result){elapsed / (double)FRAMES, checksum};
}

int
main(void)
{
    static const int heights[] = {360, 180, 100, 64};
    uint8_t *frame = malloc((size_t)W * H);
    double baseline = 0.0;
    /* Each configuration's checksum goes in with the configuration, in run
     * order.  An order-free combination such as XOR cancels the default
     * configuration, which both sweeps run. */
    uint64_t checksum = FNV_OFFSET;

    if (frame == NULL) {
        return 1;
    }
    (void)printf("source %dx%d, %d frames after %d warm-up\n\n",
                 W, H, FRAMES, WARMUP);
    (void)printf("%-8s %-9s %-8s %10s %9s %16s\n", "height",
                 "contrast", "scaling", "ms/frame", "vs 360p",
                 "seven cams @10fps");
    for (size_t i = 0u; i < sizeof(heights) / sizeof(heights[0]); i++) {
        for (int pass = 0; pass < 3; pass++) {
            const bool contrast = pass != 1;
            const bool average = pass != 2;
            const bench_result result =
                run(heights[i], contrast, average, 1, frame);
            const double ms = result.milliseconds;
            char label[32];

            if (ms < 0.0) {
                (void)fprintf(stderr, "configuration %d/%d/%d failed\n",
                              heights[i], contrast, average);
                free(frame);
                return 1;
            }
            if (i == 0u && pass == 0) {
                baseline = ms;
            }
            checksum = hash_uint(checksum, (uint32_t)heights[i], 4u);
            checksum = hash_uint(checksum, contrast, 1u);
            checksum = hash_uint(checksum, average, 1u);
            checksum = hash_uint(checksum, 1u, 4u);
            checksum = hash_uint(checksum, result.checksum, 8u);
            (void)snprintf(label, sizeof(label), "%d", heights[i]);
            (void)printf("%-8s %-9s %-8s %10.3f %8.1fx %15.1f%%\n",
                         pass == 0 ? label : "", contrast ? "on" : "off",
                         average ? "area" : "point",
                         ms, baseline / ms, ms * 7.0);
        }
    }
    (void)printf("\ndefault-height blur-radius sweep\n");
    for (int radius = 0; radius <= 16; radius = radius == 0 ? 1 : radius * 4) {
        const bench_result result = run(100, true, true, radius, frame);

        if (result.milliseconds < 0.0) {
            (void)fprintf(stderr, "blur radius %d failed\n", radius);
            free(frame);
            return 1;
        }
        (void)printf("radius %-2d %10.3f ms/frame\n",
                     radius, result.milliseconds);
        checksum = hash_uint(checksum, 100u, 4u);
        checksum = hash_uint(checksum, 1u, 1u);
        checksum = hash_uint(checksum, 1u, 1u);
        checksum = hash_uint(checksum, (uint32_t)radius, 4u);
        checksum = hash_uint(checksum, result.checksum, 8u);
    }
    (void)printf("\nPercentages are of one core: ms/frame x fps / 10.\n");
    (void)printf("checksum=%016" PRIx64 "\n", checksum);
    free(frame);
    return 0;
}
