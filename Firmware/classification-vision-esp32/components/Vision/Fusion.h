#pragma once

#include "Vision.h"
#include "ImageProcessing.h"

typedef struct {
    image_edge_change_t edge;
    image_similarity_t similarity;
    float raw_percent;
    float cleaned_percent;
    bool intensity_valid;
} vision_features_t;

vision_result_t vision_fuse(const vision_features_t *features);
