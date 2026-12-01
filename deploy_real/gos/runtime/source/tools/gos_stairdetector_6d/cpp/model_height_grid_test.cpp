#ifndef MODEL_HEIGHT_GRID_HEADER
#define MODEL_HEIGHT_GRID_HEADER "model_height_grid.hpp"
#endif
#include MODEL_HEIGHT_GRID_HEADER

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

using gos6d::height::BasePose;
using gos6d::height::FeatureMode;
using gos6d::height::ModelHeightGrid;
using gos6d::height::WorldPoint;

std::size_t checks = 0;

void Require(bool condition, const char* message) {
    ++checks;
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool Near(double left, double right, double tolerance = 1e-3) {
    return std::abs(left - right) <= tolerance;
}

bool SameHeights(const gos6d::height::HeightGrid& a,
                 const gos6d::height::HeightGrid& b) {
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i] != b[i] && !(std::isnan(a[i]) && std::isnan(b[i]))) return false;
    }
    return true;
}

void TestRequestedRoi() {
    const std::vector<WorldPoint> points = {
        {-.7,0,0}, {1.2,0,0}, {0,-.6,0}, {0,.6,0}, {0,0,0},
        {-.70001,0,0}, {1.20001,0,0}, {0,-.60001,0}, {0,.60001,0}};
    ModelHeightGrid map;
    auto result = map.Update(10, points.data(), points.size(), {}, 1);
    Require(result.processing_ok() && result.diagnostics.roi_points == 5,
            "requested ROI includes boundaries and excludes points just outside");
    std::vector<WorldPoint> outside(ModelHeightGrid::kMaximumRoiPointsPerScan + 1, {0,.65,0});
    result = map.Update(10.1, outside.data(), outside.size(), {}, 1);
    Require(result.processing_ok() && result.diagnostics.roi_points == 0,
            "out-of-ROI points do not consume ROI point budget");
    std::vector<WorldPoint> dense(30, {1.1,0,0});
    map.Reset(2);
    map.Update(11, dense.data(), dense.size(), {}, 2);
    result = map.Update(11.1, nullptr, 0, {-.16,0,0,0}, 2);
    Require(result.processing_ok() && result.diagnostics.history_samples == 0,
            "history is cropped in the current base frame too");
}

std::vector<WorldPoint> Terrain(double first_height = 0.16,
                                double second_height = 0.15,
                                bool add_vertical_face = false) {
    std::vector<WorldPoint> points;
    for (std::size_t row = 0; row < ModelHeightGrid::kRows; ++row) {
        const double x = ModelHeightGrid::kXMinimum + row * ModelHeightGrid::kSpacing;
        const double z = x < 0.40 ? 0
            : x < 0.70 ? first_height : first_height + second_height;
        for (std::size_t column = 0; column < ModelHeightGrid::kColumns; ++column) {
            const double y = ModelHeightGrid::kYMinimum + column * ModelHeightGrid::kSpacing;
            for (int sample = 0; sample < 24; ++sample) {
                points.push_back({
                    x + 0.001 * (sample - 11.5),
                    y + 0.001 * ((sample + 1) % 2 - 0.5),
                    z + 0.002 * sample,
                });
            }
        }
    }
    if (add_vertical_face) {
        for (double y = -0.08; y <= 0.081; y += 0.01) {
            for (double z = 0.005; z < 0.16; z += 0.02) {
                points.push_back({0.405, y, z});
            }
        }
    }
    return points;
}

std::vector<WorldPoint> Transform(const std::vector<WorldPoint>& local,
                                  const BasePose& pose) {
    std::vector<WorldPoint> world;
    world.reserve(local.size());
    const double cosine = std::cos(pose.yaw);
    const double sine = std::sin(pose.yaw);
    for (const auto& point : local) {
        world.push_back({
            pose.x + cosine * point.x - sine * point.y,
            pose.y + sine * point.x + cosine * point.y,
            pose.z + point.z,
        });
    }
    return world;
}

void TestSyntheticContract() {
    const auto local = Terrain();
    auto world = local;
    ModelHeightGrid map(FeatureMode::SignedEdges);
    auto result = map.Update(10, world.data(), world.size(), {}, 1);
    Require(result.processing_ok(), "synthetic heat map processes");
    Require(result.diagnostics.populated_cells > 0 &&
            std::isnan(result.heights.front()) && std::isnan(result.heights.back()),
            "cropped outer model cells remain unknown");
    Require(result.selection.features[0] == 1 &&
            result.selection.features[3] == 1,
            "synthetic terrain produces both edges");
    Require(Near(result.selection.features[1], 0.160, 0.003) &&
            Near(result.selection.features[2], 0.40) &&
            Near(result.selection.features[4], 0.150, 0.003) &&
            Near(result.selection.features[5], 0.70),
            "synthetic terrain preserves model B/H/D");
    const auto expected = m20::v11::RiserExtractor::ExtractFeature(
        result.heights, FeatureMode::SignedEdges);
    Require(result.selection.features == expected,
            "height grid uses the existing model contract extractor");

    ModelHeightGrid gated(FeatureMode::SignedEdges);
    result = gated.Update(11, world.data(), world.size(), {}, 1, false);
    Require(result.selection.features == gos6d::height::Feature{},
            "non-forward command masks actor geometry");
}

void TestDominantObservedLayer() {
    auto world = Terrain(0.16, 0.15, true);
    ModelHeightGrid map(FeatureMode::SignedEdges);
    auto result = map.Update(20, world.data(), world.size(), {}, 1);
    Require(result.processing_ok() &&
            Near(result.selection.features[1], 0.160, 0.003) &&
            Near(result.selection.features[4], 0.150, 0.003),
            "vertical face returns do not replace the tread layer");

    std::vector<WorldPoint> sparse_high;
    for (const auto& point : Terrain()) {
        sparse_high.push_back(point);
    }
    for (double y = -0.02; y <= 0.021; y += 0.01) {
        for (int sample = 0; sample < 3; ++sample) {
            sparse_high.push_back({0.405, y, 0.40 + 0.002 * sample});
        }
    }
    ModelHeightGrid dominant(FeatureMode::SignedEdges);
    result = dominant.Update(21, sparse_high.data(), sparse_high.size(), {}, 1);
    Require(result.processing_ok() &&
            Near(result.selection.features[1], 0.160, 0.003),
            "sparse high clutter does not outvote the tread layer");
}

void TestWorldTransformAndHistory() {
    const BasePose pose{2.5, -1.0, 0.48, 0.73};
    const auto local = Terrain();
    const auto world = Transform(local, pose);
    ModelHeightGrid map(FeatureMode::SignedEdges);
    auto result = map.Update(30, world.data(), world.size(), pose, 2);
    Require(result.processing_ok() && result.selection.features[0] == 1 &&
            Near(result.selection.features[2], 0.40),
            "yaw-aligned world points recover the same edge");
    const auto before = result.selection.features;
    result = map.Update(30.1, nullptr, 0, pose, 2);
    Require(result.processing_ok() && result.selection.features == before,
            "unobserved current scan may reuse bounded observed history");
    result = map.Update(33.11, nullptr, 0, pose, 2);
    Require(result.processing_ok() && result.selection.features == gos6d::height::Feature{},
            "expired observations become unknown zero");
}

void TestTranslationContinuity() {
    const auto local = Terrain();
    ModelHeightGrid map(FeatureMode::SignedEdges);
    auto result = map.Update(40, local.data(), local.size(), {0, 0, 0, 0}, 1);
    Require(Near(result.selection.features[2], 0.40) &&
            Near(result.selection.features[5], 0.70),
            "initial distances");
    const auto translation = 0.2;
    map.Reset(2);
    result = map.Update(40.1, local.data(), local.size(), {translation, 0, 0, 0}, 2);
    Require(Near(result.selection.features[2], 0.20) &&
            Near(result.selection.features[5], 0.50),
            "current translation updates both distances");
}

void TestUnknownGapAndDescendingEdge() {
    std::vector<WorldPoint> local;
    for (std::size_t row = 0; row < ModelHeightGrid::kRows; ++row) {
        const double x = ModelHeightGrid::kXMinimum + row * ModelHeightGrid::kSpacing;
        const double z = x < 0.40 ? 0.16
            : x < 0.70 ? 0.0 : -0.15;
        for (std::size_t column = 0; column < ModelHeightGrid::kColumns; ++column) {
            const double y = ModelHeightGrid::kYMinimum + column * ModelHeightGrid::kSpacing;
            for (int sample = 0; sample < 24; ++sample) {
                local.push_back({x, y, z + 0.001 * sample});
            }
        }
    }
    ModelHeightGrid map(FeatureMode::SignedEdges);
    auto result = map.Update(50, local.data(), local.size(), {}, 1);
    Require(result.selection.features[0] == 1 &&
            result.selection.features[1] < -0.158F &&
            result.selection.features[4] < -0.148F,
            "signed descending edges remain available");

    std::vector<WorldPoint> gap;
    for (const auto& point : local) {
        if (point.x > 0.34 && point.x < 0.46 && std::abs(point.y) < 0.06) {
            continue;
        }
        gap.push_back(point);
    }
    ModelHeightGrid missing(FeatureMode::SignedEdges);
    result = missing.Update(51, gap.data(), gap.size(), {}, 1);
    Require(result.processing_ok() &&
            std::isnan(result.heights[12 * ModelHeightGrid::kColumns + 7]),
            "unobserved cell is not filled as flat terrain");
}

void TestRejectionsAndDeterminism() {
    const auto local = Terrain();
    ModelHeightGrid map(FeatureMode::SignedEdges);
    auto result = map.Update(60, local.data(), local.size(), {}, 0);
    Require(result.status == gos6d::height::Status::WorldGenerationRequired,
            "historical map requires world generation");
    result = map.Update(60, local.data(), local.size(), {}, 1);
    const auto expected = result.selection.features;
    result = map.Update(60, local.data(), local.size(), {}, 1);
    Require(result.status == gos6d::height::Status::NonMonotonicSource,
            "source reorder is observable");
    result = map.Update(60.1, local.data(), local.size(), {}, 2);
    Require(result.processing_ok() && result.world_generation == 2 &&
            result.selection.features == expected,
            "generation reset is deterministic");
    result = map.Update(60.2, local.data(), local.size(), {}, 1);
    Require(result.status == gos6d::height::Status::GenerationRollback,
            "generation rollback is rejected");
    WorldPoint nan{0, 0, std::numeric_limits<double>::quiet_NaN()};
    result = map.Update(60.3, &nan, 1, {}, 2);
    Require(result.status == gos6d::height::Status::InvalidInput,
            "nonfinite point is rejected");
    Require(ModelHeightGrid::StorageBudgetBytes() < 64ULL * 1024 * 1024,
            "fixed scan-point budget stays below 64 MiB");
}

void TestMixedEdgeSpatialSelection() {
    std::vector<WorldPoint> points;
    const double x = ModelHeightGrid::kXMinimum + 12 * ModelHeightGrid::kSpacing;
    for (int i = 0; i < 80; ++i) {
        points.push_back({x - 0.045 + (i % 4) * 0.001, 0.001, 0});
    }
    for (int i = 0; i < 20; ++i) {
        points.push_back({x + (i % 4) * 0.001, 0.001, 0.16});
    }
    ModelHeightGrid map;
    auto result = map.Update(70, points.data(), points.size(), {}, 1);
    Require(Near(result.heights[12 * ModelHeightGrid::kColumns + 7], 0.16),
            "edge sampling selects surface at query instead of distant majority");
    std::reverse(points.begin(), points.end());
    ModelHeightGrid reversed;
    auto other = reversed.Update(70, points.data(), points.size(), {}, 1);
    Require(result.selection.features == other.selection.features &&
            Near(other.heights[12 * ModelHeightGrid::kColumns + 7], 0.16),
            "mixed edge selection is input-order independent");
}

void TestLatestObservationReplacesHistory() {
    auto old = Terrain();
    old.erase(std::remove_if(old.begin(), old.end(),
        [](const WorldPoint& p) { return std::abs(p.y) > .55; }), old.end());
    ModelHeightGrid map;
    map.Update(80, old.data(), old.size(), {}, 1);
    map.Update(80.1, old.data(), old.size(), {}, 1);
    auto current = old;
    for (auto& point : current) point.z += 0.12;
    auto result = map.Update(80.2, current.data(), current.size(), {}, 1);
    ModelHeightGrid single(FeatureMode::SignedEdges, 0);
    auto reference = single.Update(80.2, current.data(), current.size(), {}, 1);
    ModelHeightGrid merged(FeatureMode::SignedEdges, 2,
        gos6d::height::HistoryMode::MergePoints);
    merged.Update(80, old.data(), old.size(), {}, 1);
    merged.Update(80.1, old.data(), old.size(), {}, 1);
    auto stale = merged.Update(80.2, current.data(), current.size(), {}, 1);
    Require(!SameHeights(stale.heights, reference.heights),
            "merge baseline reproduces stale majority overriding current surface");
    Require(SameHeights(result.heights, reference.heights),
            "current observations replace denser old height without averaging");
    Require(result.diagnostics.history_samples == 0,
            "fully reobserved fine cells consume no historical samples");
    auto partial = current;
    partial.erase(std::remove_if(partial.begin(), partial.end(),
        [](const WorldPoint& point) { return point.x > 0.2; }), partial.end());
    result = map.Update(80.3, partial.data(), partial.size(), {}, 1);
    Require(SameHeights(result.heights, reference.heights) &&
            result.diagnostics.history_samples > 0 &&
            result.diagnostics.current_samples > 0,
            "history fills only unobserved fine cells");
    result = map.Update(80.4, nullptr, 0, {0.2, 0, 0, 0}, 1);
    Require(Near(result.selection.features[2], 0.2),
            "occluded world history reprojects distance with moving base");
    result = map.Update(83, nullptr, 0, {}, 1);
    Require(result.diagnostics.populated_cells == 0,
            "historical fine cells do not survive existing history horizon");
    map.Update(84, old.data(), old.size(), {}, 1);
    result = map.Update(84.1, nullptr, 0, {}, 2);
    Require(result.diagnostics.populated_cells == 0,
            "world generation reset clears incremental fine map");
}

}  // namespace

int main() {
    try {
        TestRequestedRoi();
        gos6d::height::HeightGrid boundary;
        boundary.fill(std::numeric_limits<float>::quiet_NaN());
        boundary[4*15+7]=0.06F;
        boundary[5*15+7]=0.F;
        boundary[15*15+7]=0.F;
        boundary[16*15+7]=0.16F;
        const auto boundary_feature=m20::v11::RiserExtractor::ExtractFeature(boundary,FeatureMode::SignedEdges);
        Require(boundary_feature[0]==1 && Near(boundary_feature[1],.16) && Near(boundary_feature[2],.8),
            "exact passed boundary excludes rear negative edge before choosing forward riser");
        TestSyntheticContract();
        TestDominantObservedLayer();
        TestWorldTransformAndHistory();
        TestTranslationContinuity();
        TestUnknownGapAndDescendingEdge();
        TestRejectionsAndDeterminism();
        TestMixedEdgeSpatialSelection();
        TestLatestObservationReplacesHistory();
        std::cout << "MODEL_HEIGHT_GRID_PASS checks=" << checks
                  << " scan_storage_bytes=" << ModelHeightGrid::StorageBudgetBytes()
                  << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "MODEL_HEIGHT_GRID_FAIL checks=" << checks
                  << " " << error.what() << '\n';
        return 1;
    }
}
