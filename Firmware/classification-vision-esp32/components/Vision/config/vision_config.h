
#pragma once

#define PIXEL_THRESHOLD       25
#define OCCUPANCY_THRESHOLD   20.0f
#define UNCERTAINTY_MARGIN     5.0f

#define VISION_PERIOD_MS            200
#define VISION_CONFIRMATION_COUNT     3
#define VISION_RESULT_TIMEOUT_MS   1000

#ifndef VISION_GAUSSIAN_BLUR_ENABLED
#define VISION_GAUSSIAN_BLUR_ENABLED 1
#endif

// Define VISION_LOG_GAUSSIAN_BLUR_TIME to log the first blur duration at runtime.

#ifndef VISION_ILLUMINATION_NORMALIZATION_ENABLED
#define VISION_ILLUMINATION_NORMALIZATION_ENABLED 1
#endif

// Provisional limits. Stride and ROI margin are pixels, offset, clip and stddev are intensity levels.
#define VISION_ILLUMINATION_SAMPLE_STRIDE 4
#define VISION_ILLUMINATION_ROI_MARGIN    4
#define VISION_ILLUMINATION_MIN_SAMPLES   128
#define VISION_ILLUMINATION_CLIP_MARGIN   12
#define VISION_ILLUMINATION_MIN_STDDEV    4.0f
#define VISION_ILLUMINATION_GAIN_MIN      0.5f
#define VISION_ILLUMINATION_GAIN_MAX      2.0f
#define VISION_ILLUMINATION_OFFSET_MAX    80.0f

// Define VISION_LOG_ILLUMINATION to log one normalization attempt at runtime.

#ifndef VISION_MORPHOLOGY_ENABLED
#define VISION_MORPHOLOGY_ENABLED 1
#endif

#ifndef VISION_MORPHOLOGY_OPENING_ITERATIONS
#define VISION_MORPHOLOGY_OPENING_ITERATIONS 1
#endif

#ifndef VISION_MORPHOLOGY_CLOSING_ITERATIONS
#define VISION_MORPHOLOGY_CLOSING_ITERATIONS 1
#endif

// Define VISION_LOG_MORPHOLOGY to log one detection frame after normalization.

#ifndef VISION_SOBEL_ENABLED
#define VISION_SOBEL_ENABLED 1
#endif
#ifndef VISION_ZNCC_ENABLED
#define VISION_ZNCC_ENABLED 1
#endif
#ifndef VISION_FUSION_ENABLED
#define VISION_FUSION_ENABLED 1
#endif

// Provisional global settings for collecting labeled hardware measurements.
#define VISION_SOBEL_GRADIENT_THRESHOLD  80   // Native Sobel L1 magnitude.
#define VISION_SOBEL_STRONG_CHANGE       40.0f // Percent of unmatched edges.
#define VISION_SOBEL_EMPTY_CHANGE        12.0f
#define VISION_ZNCC_STRONG_CHANGE        0.60f // Correlation at or below this is strong change.
#define VISION_ZNCC_EMPTY_SIMILARITY     0.90f
#define VISION_FUSION_RAW_STRONG         30.0f // Percent. Thin raw evidence needs corroboration.
#define VISION_FUSION_STRUCTURE_SUPPORT  0.55f // Fraction of the strong-change threshold.

// Define VISION_LOG_FEATURES to log one sample per interval during tuning.
#define VISION_FEATURE_LOG_INTERVAL_MS   5000

#define CALIBRATION_FRAMES              15
#define CALIBRATION_CAPTURE_TIMEOUT_MS  10000
