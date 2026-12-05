#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "config/settings.h"

enum class Color : uint8_t
{
    UNKNOWN, RED, GREEN, BLUE, YELLOW, ORANGE, WHITE, BLACK
};

constexpr Color identifyColor(int r, int g, int b)
{
    const int peak = std::max({r, g, b});
    const int floor = std::min({r, g, b});
    if (floor < 0 || peak > 255) return Color::UNKNOWN;

    // Provisional rules for basic color names. Tune against actual product samples.
    if (peak <= COLOR_BLACK_MAX_PEAK) return Color::BLACK;
    if (floor >= COLOR_WHITE_MIN_FLOOR && peak - floor <= COLOR_WHITE_MAX_CHROMA) return Color::WHITE;
    if (peak < COLOR_MIN_PEAK || peak - floor < COLOR_MIN_CHROMA) return Color::UNKNOWN;

    const int redGreenMin = std::min(r, g);
    if (redGreenMin >= COLOR_YELLOW_MIN_LEVEL && std::max(r, g) - redGreenMin <= COLOR_YELLOW_MAX_BALANCE &&
        redGreenMin - b >= COLOR_MIN_CHROMA)
        return Color::YELLOW;
    if (r >= COLOR_ORANGE_MIN_RED && 100 * g >= COLOR_ORANGE_MIN_GREEN_PERCENT * r &&
        100 * g <= COLOR_ORANGE_MAX_GREEN_PERCENT * r && g - b >= COLOR_ORANGE_MIN_GREEN_BLUE_GAP)
        return Color::ORANGE;

    if (100 * std::max(g, b) <= COLOR_MAX_SECONDARY_PERCENT * r) return Color::RED;
    if (100 * std::max(r, b) <= COLOR_MAX_SECONDARY_PERCENT * g) return Color::GREEN;
    if (100 * std::max(r, g) <= COLOR_MAX_SECONDARY_PERCENT * b) return Color::BLUE;
    return Color::UNKNOWN;
}

constexpr const char* colorName(Color color)
{
    switch (color) {
    case Color::RED: return "RED";
    case Color::GREEN: return "GREEN";
    case Color::BLUE: return "BLUE";
    case Color::YELLOW: return "YELLOW";
    case Color::ORANGE: return "ORANGE";
    case Color::WHITE: return "WHITE";
    case Color::BLACK: return "BLACK";
    case Color::UNKNOWN: return "UNKNOWN";
    }
    return "UNKNOWN";
}

enum class ViscosityType : uint8_t { INVALID, HIGH, LOW };

constexpr ViscosityType identifyViscosity(Color color)
{
    switch (color) {
    case Color::RED: return ViscosityType::HIGH;
    case Color::BLUE: return ViscosityType::LOW;
    default: return ViscosityType::INVALID;
    }
}

constexpr const char* viscosityTypeName(ViscosityType type)
{
    switch (type) {
    case ViscosityType::HIGH: return "HIGH";
    case ViscosityType::LOW: return "LOW";
    default: return "INVALID";
    }
}

struct ColorData
{
    int red = 0;
    int green = 0;
    int blue = 0;
    Color color = Color::UNKNOWN;
    ViscosityType viscosityType = ViscosityType::INVALID;
    bool valid = false;
    int64_t updatedAtUs = 0;
};

struct ColorAnalysis
{
    ColorData sample;
    float compensated[3] = {};
    float chromaticity[3] = {};
    const char* reason = nullptr;
};

inline ColorAnalysis analyzeColor(const float (&hz)[3], int64_t sampledAtUs,
                                  const float (&blackHz)[3] = COLOR_BLACK_HZ,
                                  const float (&whiteHz)[3] = COLOR_WHITE_HZ)
{
    ColorAnalysis result;
    for (int i = 0; i < 3; ++i) {
        const float span = whiteHz[i] - blackHz[i];
        if (!(blackHz[i] >= 0.0f) || !std::isfinite(span) || span <= 0.0f)
            return {{}, {}, {}, "INVALID_CALIBRATION"};
        if (!std::isfinite(hz[i]) || hz[i] < 0.0f)
            return {{}, {}, {}, "INVALID_SIGNAL"};
        result.compensated[i] = std::max(0.0f, (hz[i] - blackHz[i]) / span);
    }

    const auto& c = result.compensated;
    const float sum = c[0] + c[1] + c[2];
    if (!std::isfinite(sum)) return {{}, {}, {}, "INVALID_SIGNAL"};
    if (sum > 0.0f)
        for (int i = 0; i < 3; ++i) result.chromaticity[i] = c[i] / sum;

    const float peak = std::max({c[0], c[1], c[2]});
    if (peak <= 0.0f || peak < COLOR_MIN_COMPENSATED_PEAK) {
        result.reason = "LOW_SIGNAL";
        return result;
    }

    // Present the proportions on the existing 0-255 scale, with the strongest channel at 255.
    const float largestShare = peak / sum;
    const auto rgb = [&](int i) { return int(std::lround(255.0f * result.chromaticity[i] / largestShare)); };
    const int r = rgb(0), g = rgb(1), b = rgb(2);
    const Color color = identifyColor(r, g, b);
    result.sample = {r, g, b, color, identifyViscosity(color), color != Color::UNKNOWN, sampledAtUs};
    if (!result.sample.valid) result.reason = "AMBIGUOUS";
    return result;
}

// Read from the application task. Check valid before using the RGB values.
const ColorData& currentColor();
