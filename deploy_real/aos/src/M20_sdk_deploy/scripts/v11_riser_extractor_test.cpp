#include "v11_riser_extractor.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

void Require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::vector<m20::v11::Point> MakeTerrain(float step_height) {
    std::vector<m20::v11::Point> points;
    for (int xi = 0; xi < m20::v11::RiserExtractor::kRows; ++xi) {
        const float x = m20::v11::RiserExtractor::kXMinimum + 0.1F * xi;
        const float z = x < 0.25F ? 0.0F : (x < 0.55F ? step_height : 2.0F * step_height);
        for (int yi = 0; yi < m20::v11::RiserExtractor::kColumns; ++yi) {
            const float y = m20::v11::RiserExtractor::kYMinimum + 0.1F * yi;
            for (int sample = 0; sample < 4; ++sample) {
                points.push_back({x, y, z + 0.0002F * sample});
            }
        }
    }
    return points;
}

m20::v11::RiserExtractor::HeightGrid MakeDescendingHeightGrid(float step_height) {
    m20::v11::RiserExtractor::HeightGrid grid{};
    for (int row = 0; row < m20::v11::RiserExtractor::kRows; ++row) {
        const float z = row <= 6 ? 2.0F * step_height : (row <= 9 ? step_height : 0.0F);
        for (int column = 0; column < m20::v11::RiserExtractor::kColumns; ++column) {
            grid[static_cast<std::size_t>(
                row * m20::v11::RiserExtractor::kColumns + column)] = z;
        }
    }
    return grid;
}

m20::v11::RiserExtractor::HeightGrid MakePhysicalDescentHeightGrid(float step_height) {
    m20::v11::RiserExtractor::HeightGrid grid{};
    // The producer declares x_descending=true, so source rows run from front
    // to rear.  Increasing source height therefore becomes decreasing world
    // height as yaw-local x advances.
    for (int row = 0; row < m20::v11::RiserExtractor::kRows; ++row) {
        // After the producer's x reversal, place both descending edges inside
        // the extractor's forward anticipation window (x >= 0.02 m).
        const float z = row <= 4 ? 0.0F
            : (row <= 8 ? step_height
            : (row <= 12 ? 2.0F * step_height : 3.0F * step_height));
        for (int column = 0; column < m20::v11::RiserExtractor::kColumns; ++column) {
            grid[static_cast<std::size_t>(
                row * m20::v11::RiserExtractor::kColumns + column)] = z;
        }
    }
    return grid;
}

}  // namespace

int main() {
    setenv("M20_V11_FEATURE_CONTRACT", "v11_signed_edges_rear_axle_v3", 1);
    Require(m20::v11::FeatureModeFromEnvironment() ==
                m20::v11::FeatureMode::SignedEdgesRearAxle,
            "V3 sidecar contract must select rear-axle extraction mode");
    Require(std::string(m20::v11::FeatureContract(
                m20::v11::FeatureMode::SignedEdgesRearAxle)) ==
                "v11_signed_edges_rear_axle_v3",
            "V3 feature mode must round-trip to its explicit contract name");
    unsetenv("M20_V11_FEATURE_CONTRACT");
    m20::v11::RiserExtractor extractor;
    m20::v11::RiserExtractor signed_extractor(m20::v11::FeatureMode::SignedEdges);
    const auto stairs = extractor.Extract(MakeTerrain(0.17F));
    Require(stairs.geometry_ready, "synthetic stair geometry must be ready");
    Require(stairs.feature[0] == 1.0F && stairs.feature[3] == 1.0F,
            "two synthetic risers must be detected");
    Require(std::abs(stairs.feature[1] - 0.17F) < 0.002F &&
            std::abs(stairs.feature[4] - 0.17F) < 0.002F,
            "synthetic riser heights must match");

    const auto pgtt = extractor.ExtractHeightGrid(
        MakeDescendingHeightGrid(0.17F), true, true);
    Require(pgtt.geometry_ready, "descending PGTT heightmap must be ready");
    Require(pgtt.feature[0] == 1.0F && pgtt.feature[3] == 1.0F,
            "PGTT heightmap must produce two risers");
    Require(std::abs(pgtt.feature[1] - 0.17F) < 0.002F &&
            std::abs(pgtt.feature[2] - 0.30F) < 0.011F &&
            std::abs(pgtt.feature[4] - 0.17F) < 0.002F &&
            std::abs(pgtt.feature[5] - 0.60F) < 0.011F,
            "PGTT heightmap must preserve the training-side riser geometry");

    const auto legacy_descent = extractor.ExtractHeightGrid(
        MakePhysicalDescentHeightGrid(0.17F), true, true);
    Require(legacy_descent.feature[0] == 0.0F,
            "legacy positive-riser contract must hide descending edges");
    const auto descent = signed_extractor.ExtractHeightGrid(
        MakePhysicalDescentHeightGrid(0.17F), true, true);
    Require(descent.geometry_ready, "physical descent heightmap must be ready");
    Require(descent.feature[0] == 1.0F && descent.feature[1] < -0.168F,
            "physical descent must produce a signed edge");
    const auto two_descent = m20::v11::RiserExtractor::SelectTwoRisers({
        {0.20F, -0.17F}, {0.50F, -0.17F},
    });
    Require(two_descent[3] == 1.0F && two_descent[1] < -0.168F &&
            two_descent[4] < -0.168F,
            "two descending edges must retain their negative sign");
    Require(m20::v11::IsValidFeature(descent.feature, m20::v11::FeatureMode::SignedEdges),
            "negative heights are valid in signed-edge-v2");
    Require(!m20::v11::IsValidFeature(descent.feature, m20::v11::FeatureMode::PositiveRisers),
            "legacy feature validation must reject negative heights");

    const auto v2_handoff = m20::v11::RiserExtractor::SelectTwoRisers({
        {-0.20F, -0.17F}, {0.10F, -0.17F},
    }, m20::v11::FeatureMode::SignedEdges);
    const auto v3_handoff = m20::v11::RiserExtractor::SelectTwoRisers({
        {-0.20F, -0.17F}, {0.10F, -0.17F},
    }, m20::v11::FeatureMode::SignedEdgesRearAxle);
    Require(std::abs(v2_handoff[2] - 0.10F) < 0.001F,
            "V2 must preserve its base-centred nearest-edge selection");
    Require(std::abs(v3_handoff[2] - 0.1141F) < 0.001F &&
            std::abs(v3_handoff[5] - 0.4141F) < 0.001F,
            "V3 must retain the current descent edge in rear-axle coordinates");
    Require(m20::v11::IsValidFeature(
                v3_handoff, m20::v11::FeatureMode::SignedEdgesRearAxle),
            "rear-axle signed-edge feature must pass the unchanged safety range");
    const auto v3_ascent = m20::v11::RiserExtractor::SelectTwoRisers({
        {0.20F, 0.17F}, {0.50F, 0.17F},
    }, m20::v11::FeatureMode::SignedEdgesRearAxle);
    Require(std::abs(v3_ascent[2] - 0.20F) < 0.001F &&
            std::abs(v3_ascent[5] - 0.50F) < 0.001F,
            "V3 must leave positive ascent distances unchanged");
    const auto v3_far_next = m20::v11::RiserExtractor::SelectTwoRisers({
        {-0.20F, -0.17F}, {1.00F, -0.17F},
    }, m20::v11::FeatureMode::SignedEdgesRearAxle);
    Require(v3_far_next[0] == 1.0F && v3_far_next[3] == 0.0F &&
            v3_far_next[4] == 0.0F && v3_far_next[5] == 0.0F,
            "V3 must clear an adjusted second target outside the deployable window");

    const auto mixed = m20::v11::RiserExtractor::SelectTwoRisers({
        {0.20F, 0.17F}, {0.50F, -0.17F}, {0.80F, 0.17F},
    });
    Require(mixed[3] == 1.0F && std::abs(mixed[5] - 0.80F) < 0.001F,
            "slot two must skip an opposite-sign edge");

    const auto flat = extractor.Extract(MakeTerrain(0.0F));
    Require(flat.geometry_ready, "flat synthetic geometry must be ready");
    Require(flat.feature[0] == 0.0F && flat.feature[3] == 0.0F,
            "flat terrain must not create risers");

    const auto too_high = extractor.Extract(MakeTerrain(0.30F));
    Require(too_high.feature[0] == 0.0F && too_high.feature[3] == 0.0F,
            "out-of-contract step must be rejected");

    m20::v11::FeatureTracker tracker;
    auto output = tracker.Step(stairs.feature, true);
    Require(output[0] == 0.0F, "one camera frame must not confirm a riser");
    output = tracker.Step(stairs.feature, true);
    Require(output[0] == 0.0F, "two-frame confirmation must still observe policy delay");
    output = tracker.Step(stairs.feature, false);
    Require(output[0] == 0.0F, "first delay slot must hold the old feature");
    output = tracker.Step(stairs.feature, false);
    Require(output[0] == 1.0F, "confirmed feature must emerge after two policy steps");

    std::cout << "V11_RISER_EXTRACTOR_TEST: PASS\n";
    return 0;
}
