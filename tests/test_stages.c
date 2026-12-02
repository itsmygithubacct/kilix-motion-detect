/*
 * White-box checks on which pipeline stages a frame runs and what a detector
 * allocates.
 *
 * The public API cannot see work that was done and then thrown away, so
 * this file includes the implementation with a counting stage hook and a
 * counting calloc.  The object in the static library is never pulled in:
 * every symbol it would provide is already defined here.
 */

#include <stdio.h>
#include <stdlib.h>   /* before the calloc macro, so the real one is declared */

static size_t calloc_bytes;

static void *counting_calloc(size_t count, size_t size)
{
    calloc_bytes += count * size;
    return calloc(count, size);
}

static struct stage_counts {
    unsigned long point;
    unsigned long average;
    unsigned long dilate;
    unsigned long label;
} stage_counts;

#define KMD_STAGE_HOOK(stage) (stage_counts.stage++)
#define calloc counting_calloc
#include "../src/kilix_motion_detect.c"
#undef calloc

#define CHECK(condition)                                                      \
    do {                                                                      \
        if (!(condition)) {                                                   \
            (void)fprintf(stderr, "%s:%d: check failed: %s\n",                \
                          __FILE__, __LINE__, #condition);                    \
            return false;                                                     \
        }                                                                     \
    } while (false)

enum { W = 96, H = 54 };

static unsigned seed = 1u;

static unsigned next_random(void)
{
    seed = seed * 1103515245u + 12345u;
    return seed >> 16;
}

/* Structured background with mild noise and an optional bright subject. */
static void scene(uint8_t *frame, int bx, int by, int bw, int bh)
{
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            int value = 60 + (x * 90) / W + (y * 40) / H;

            if (((x / 12) + (y / 9)) % 3 == 0) {
                value -= 45;
            }
            value += (int)(next_random() & 7u);
            if (x >= bx && x < bx + bw && y >= by && y < by + bh) {
                value = 230;
            }
            frame[(size_t)y * W + (size_t)x] = (uint8_t)value;
        }
    }
}

static bool same_result(const kmd_result *a, const kmd_result *b)
{
    return a->count == b->count && a->found == b->found &&
           memcmp(&a->motion_fraction, &b->motion_fraction,
                  sizeof(a->motion_fraction)) == 0 &&
           a->calibrating == b->calibrating &&
           a->scene_changed == b->scene_changed && a->skipped == b->skipped;
}

/*
 * At working size equal to source size every cell is one source pixel, so
 * grayscale needs neither averaging nor sampling: the frame is the working
 * image.  The answer must stay bit for bit what the packed-colour path,
 * which still converts every pixel, produces from the same neutral grey.
 */
static bool
test_full_resolution_gray_is_copied_bit_for_bit(void)
{
    kmd_config config;
    kmd_detector *gray_detector = NULL;
    kmd_detector *rgba_detector = NULL;
    uint8_t *gray = malloc((size_t)W * H);
    uint8_t *rgba = malloc((size_t)W * H * 4u);
    kmd_box gray_boxes[16];
    kmd_box rgba_boxes[16];
    bool saw_motion = false;

    CHECK(gray != NULL && rgba != NULL);
    for (int detect_height = 0; detect_height <= H * 2; detect_height += H) {
        kmd_config_init(&config);
        config.width = W;
        config.height = H;
        config.detect_height = detect_height;   /* 0, H and above H */
        config.pixfmt = KMD_PIXFMT_GRAY;
        CHECK(kmd_detector_create(&gray_detector, &config));
        config.pixfmt = KMD_PIXFMT_RGBA;
        CHECK(kmd_detector_create(&rgba_detector, &config));
        CHECK(kmd_detector_scaled_width(gray_detector) == W);
        CHECK(kmd_detector_scaled_height(gray_detector) == H);

        for (int i = 0; i < 80; i++) {
            kmd_result gray_result;
            kmd_result rgba_result;
            size_t gray_count;
            size_t rgba_count;

            memset(&stage_counts, 0, sizeof(stage_counts));
            scene(gray, i >= 70 ? 20 + i : 0, 10, i >= 70 ? 12 : 0, 20);
            for (size_t p = 0u; p < (size_t)W * H; p++) {
                rgba[p * 4u + 0u] = gray[p];
                rgba[p * 4u + 1u] = gray[p];
                rgba[p * 4u + 2u] = gray[p];
                rgba[p * 4u + 3u] = 255u;
            }
            gray_count = kmd_detect(gray_detector, gray, gray_boxes, 16u,
                                    &gray_result);
            /* The grey detector ran no resampling stage at all. */
            CHECK(stage_counts.point == 0u && stage_counts.average == 0u);
            rgba_count = kmd_detect(rgba_detector, rgba, rgba_boxes, 16u,
                                    &rgba_result);
            CHECK(gray_count == rgba_count);
            CHECK(same_result(&gray_result, &rgba_result));
            CHECK(memcmp(gray_boxes, rgba_boxes,
                         gray_count * sizeof(gray_boxes[0])) == 0);
            CHECK(memcmp(gray_detector->gray, rgba_detector->gray,
                         (size_t)W * H) == 0);
            CHECK(memcmp(gray_detector->model, rgba_detector->model,
                         (size_t)W * H * sizeof(float)) == 0);
            if (gray_result.found > 0u && !gray_result.calibrating) {
                saw_motion = true;
            }
        }
        kmd_detector_free(gray_detector);
        kmd_detector_free(rgba_detector);
    }
    CHECK(saw_motion);   /* the comparison covered boxes, not only quiet */
    free(gray);
    free(rgba);
    return true;
}

/*
 * A frame with no changed pixel has no component to find.  Dilation and both
 * labeling passes have a known empty result and must not run, while a frame
 * with changes still runs them.
 */
static bool
test_unchanged_frames_skip_component_passes(void)
{
    kmd_config config;
    kmd_detector *detector = NULL;
    uint8_t *frame = malloc((size_t)W * H);
    kmd_result result;
    int quiet_frames = 0;

    CHECK(frame != NULL);
    kmd_config_init(&config);
    config.width = W;
    config.height = H;
    CHECK(kmd_detector_create(&detector, &config));

    for (int i = 0; i < 120; i++) {
        seed = 11u;   /* the identical frame every time */
        scene(frame, 0, 0, 0, 0);
        memset(&stage_counts, 0, sizeof(stage_counts));
        (void)kmd_detect(detector, frame, NULL, 0u, &result);
        if (result.motion_fraction == 0.0f) {
            CHECK(stage_counts.dilate == 0u);
            CHECK(stage_counts.label == 0u);
            CHECK(result.found == 0u && result.count == 0u);
            quiet_frames++;
        } else {
            CHECK(stage_counts.dilate == 1u);
            CHECK(stage_counts.label == 1u);
        }
    }
    CHECK(quiet_frames > 0);
    CHECK(!result.calibrating);

    /* Positive control: a subject runs both passes and is found. */
    seed = 11u;
    scene(frame, 30, 10, 12, 20);
    memset(&stage_counts, 0, sizeof(stage_counts));
    (void)kmd_detect(detector, frame, NULL, 0u, &result);
    CHECK(stage_counts.dilate == 1u && stage_counts.label == 1u);
    CHECK(result.found >= 1u);

    kmd_detector_free(detector);
    free(frame);
    return true;
}

/*
 * Recalibration exists to converge fast, so the background must start
 * following a scene change on the frame that reports it.  Persistence, which
 * keeps a single frame of movement out of the model, applies only once the
 * detector has converged.
 */
static bool
test_recalibration_updates_the_background_at_once(void)
{
    kmd_config config;
    kmd_detector *detector = NULL;
    uint8_t *frame = malloc((size_t)W * H);
    kmd_result result;
    int calibrating_frames = 0;

    CHECK(frame != NULL);
    kmd_config_init(&config);
    config.width = W;
    config.height = H;
    config.detect_height = 0;
    CHECK(kmd_detector_create(&detector, &config));
    memset(frame, 0, (size_t)W * H);
    for (int i = 0; i < 20; i++) {
        (void)kmd_detect(detector, frame, NULL, 0u, &result);
    }
    CHECK(!result.calibrating);

    /* Positive control: converged, a subject's first frame is not folded. */
    memset(frame + (size_t)20 * W + 20, 255, 10u);
    (void)kmd_detect(detector, frame, NULL, 0u, &result);
    CHECK(result.found == 1u && !result.calibrating);
    CHECK(detector->model[(size_t)20 * W + 25] == 0.0f);
    memset(frame, 0, (size_t)W * H);
    for (int i = 0; i < 20; i++) {
        (void)kmd_detect(detector, frame, NULL, 0u, &result);
    }
    CHECK(!result.calibrating);

    /* The lights come on. */
    memset(frame, 255, (size_t)W * H);
    (void)kmd_detect(detector, frame, NULL, 0u, &result);
    CHECK(result.scene_changed && result.calibrating);
    CHECK(detector->model[0] > 0.0f);
    calibrating_frames = 1;
    for (int i = 0; i < 40 && result.calibrating; i++) {
        (void)kmd_detect(detector, frame, NULL, 0u, &result);
        if (result.calibrating) {
            calibrating_frames++;
        }
    }
    CHECK(!result.calibrating);
    /* 0.8^n * 255 must fall within the threshold of 30: ten frames. */
    CHECK(calibrating_frames <= 10);
    kmd_detector_free(detector);
    free(frame);
    return true;
}

/*
 * A label starts only where the left and upper neighbours are both empty, so
 * no two adjacent pixels both start one and a grid of n pixels has at most
 * ceil(n / 2) starts.  A checkerboard reaches that bound, every square its
 * own component; the per-label arrays are sized to it and no larger.
 */
static bool
test_label_arrays_fit_the_component_bound(void)
{
    static const int grids[][2] = {
        {1, 1}, {2, 1}, {1, 9}, {3, 3}, {4, 4}, {5, 4}, {7, 5}, {64, 37}
    };

    for (size_t g = 0u; g < sizeof(grids) / sizeof(grids[0]); g++) {
        const int width = grids[g][0];
        const int height = grids[g][1];
        const size_t pixels = (size_t)width * (size_t)height;
        const size_t starts = (pixels + 1u) / 2u;
        kmd_config config;
        kmd_detector *detector = NULL;
        kmd_box *boxes = malloc(pixels * sizeof(*boxes));
        size_t found = 0u;
        size_t written;

        CHECK(boxes != NULL);
        kmd_config_init(&config);
        config.width = width;
        config.height = height;
        config.detect_height = 0;
        config.contour_area = 1;
        calloc_bytes = 0u;
        CHECK(kmd_detector_create(&detector, &config));
        /* Working images, a float model and a label per pixel, then
         * parent, area and extents per possible label plus slot zero. */
        CHECK(calloc_bytes ==
              sizeof(*detector) + pixels * 4u + pixels * sizeof(float) +
                  pixels * sizeof(int) +
                  (starts + 1u) * (2u * sizeof(int) + sizeof(kmd_box)));

        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                detector->dilated[(size_t)y * (size_t)width + (size_t)x] =
                    (uint8_t)((x + y) % 2 == 0);
            }
        }
        written = label_components(detector, boxes, pixels, &found);
        CHECK(found == starts && written == starts);
        for (size_t i = 0u; i < written; i++) {
            CHECK(boxes[i].x1 - boxes[i].x0 == 1);
            CHECK(boxes[i].y1 - boxes[i].y0 == 1);
            CHECK((boxes[i].x0 + boxes[i].y0) % 2 == 0);
        }
        kmd_detector_free(detector);
        free(boxes);
    }
    return true;
}

typedef bool (*test_function)(void);

typedef struct test_case {
    const char *name;
    test_function function;
} test_case;

int
main(void)
{
    static const test_case tests[] = {
        {"full-resolution gray is copied bit for bit",
         test_full_resolution_gray_is_copied_bit_for_bit},
        {"unchanged frames skip component passes",
         test_unchanged_frames_skip_component_passes},
        {"recalibration updates the background at once",
         test_recalibration_updates_the_background_at_once},
        {"label arrays fit the component bound",
         test_label_arrays_fit_the_component_bound}
    };
    size_t passed = 0u;

    for (size_t index = 0u; index < sizeof(tests) / sizeof(tests[0]); ++index) {
        const bool ok = tests[index].function();

        (void)printf("%s %s\n", ok ? "ok" : "not ok", tests[index].name);
        if (!ok) {
            return 1;
        }
        ++passed;
    }
    (void)printf("%zu tests passed\n", passed);
    return 0;
}
