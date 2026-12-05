#include <math.h>

#include "Fusion.h"
#include "config/vision_config.h"

vision_result_t vision_fuse(const vision_features_t *f)
{
    vision_result_t result = { .state = VISION_UNKNOWN };
    if (!f->similarity.quality_valid) return result;

    // Express change as a fraction of each feature's strong-change threshold.
    bool edge_valid = VISION_SOBEL_ENABLED && f->edge.valid && isfinite(f->edge.change_percent);
    bool zncc_valid = VISION_ZNCC_ENABLED && f->similarity.correlation_valid &&
                      isfinite(f->similarity.correlation);
    bool intensity_valid = f->intensity_valid && isfinite(f->raw_percent) && isfinite(f->cleaned_percent);
    float edge = edge_valid ? f->edge.change_percent / VISION_SOBEL_STRONG_CHANGE : 0.0f;
    float zncc = zncc_valid ? (1.0f - f->similarity.correlation) / (1.0f - VISION_ZNCC_STRONG_CHANGE) : 0.0f;
    float intensity = intensity_valid ? fmaxf(f->raw_percent / VISION_FUSION_RAW_STRONG,
                                              f->cleaned_percent / OCCUPANCY_THRESHOLD) : 0.0f;
    float structure = fmaxf(edge, zncc);
    float structural_pair = fminf(edge, zncc);
    float corroborated = fmaxf(structural_pair, fminf(intensity, structure));
    result.score = 100.0f * fmaxf(0.0f, fminf(1.0f, corroborated));

    bool edge_empty = edge_valid && f->edge.change_percent <= VISION_SOBEL_EMPTY_CHANGE;
    bool zncc_empty = zncc_valid && f->similarity.correlation >= VISION_ZNCC_EMPTY_SIMILARITY;
    // Compare native metrics at the boundary to avoid rounding the normalized ratios.
    bool structural_occupied = edge_valid && f->edge.change_percent >= VISION_SOBEL_STRONG_CHANGE &&
                               zncc_valid && f->similarity.correlation <= VISION_ZNCC_STRONG_CHANGE;
    if (structural_occupied ||
        (intensity >= 1.0f && structure >= VISION_FUSION_STRUCTURE_SUPPORT && !edge_empty && !zncc_empty)) {
        result.state = VISION_OCCUPIED;
    } else if (intensity_valid && (edge_empty || zncc_empty) &&
               (!VISION_SOBEL_ENABLED || edge_empty) && (!VISION_ZNCC_ENABLED || zncc_empty) &&
               f->raw_percent < OCCUPANCY_THRESHOLD - UNCERTAINTY_MARGIN &&
               f->cleaned_percent < OCCUPANCY_THRESHOLD - UNCERTAINTY_MARGIN) {
        result.state = VISION_EMPTY;
    }
    return result;
}
