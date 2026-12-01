#pragma once

#include "v11_riser_extractor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gos6d::height {

using Feature = m20::v11::Feature;
using FeatureMode = m20::v11::FeatureMode;
using HeightGrid = m20::v11::RiserExtractor::HeightGrid;
enum class HistoryMode { MergePoints, LatestObservedFineCell };

struct WorldPoint {
    double x = 0;
    double y = 0;
    double z = 0;
};

struct BasePose {
    double x = 0;
    double y = 0;
    double z = 0;
    double yaw = 0;
    double cos_yaw = std::numeric_limits<double>::quiet_NaN();
    double sin_yaw = std::numeric_limits<double>::quiet_NaN();
};

enum class Status {
    Ok,
    InvalidInput,
    NonMonotonicSource,
    InputBudgetExceeded,
    RoiBudgetExceeded,
    HistoryBudgetExceeded,
    WorldGenerationRequired,
    GenerationRollback,
};

inline const char* StatusName(Status status) {
    switch (status) {
    case Status::Ok: return "ok";
    case Status::InvalidInput: return "invalid_input";
    case Status::NonMonotonicSource: return "nonmonotonic_source";
    case Status::InputBudgetExceeded: return "input_budget_exceeded";
    case Status::RoiBudgetExceeded: return "roi_budget_exceeded";
    case Status::HistoryBudgetExceeded: return "history_budget_exceeded";
    case Status::WorldGenerationRequired: return "world_generation_required";
    case Status::GenerationRollback: return "generation_rollback";
    }
    return "invalid_status";
}

struct RawRiser {
    bool valid = false;
    float height = 0;
    float distance = 0;
    std::size_t lower_cell = 0;
    std::size_t upper_cell = 0;
};

struct Selection {
    std::array<RawRiser, 2> raw{};
    Feature features{};
    bool promoted = false;
};

struct Diagnostics {
    std::size_t input_points = 0;
    std::size_t roi_points = 0;
    std::size_t retained_scans = 0;
    std::size_t retained_points = 0;
    std::size_t populated_cells = 0;
    std::size_t support_samples = 0;
    std::size_t rejected_clusters = 0;
    std::size_t current_samples = 0;
    std::size_t history_samples = 0;
    double oldest_support_stamp_s = 0;
    double oldest_retained_stamp_s = 0;
    double newest_retained_stamp_s = 0;
};

struct Result {
    Status status = Status::InvalidInput;
    HeightGrid heights{};
    std::array<double, m20::v11::RiserExtractor::kRows *
                       m20::v11::RiserExtractor::kColumns> observed_stamps{};
    std::array<int, m20::v11::RiserExtractor::kRows *
                       m20::v11::RiserExtractor::kColumns> support{};
    std::array<float, m20::v11::RiserExtractor::kRows *
                           m20::v11::RiserExtractor::kColumns> span{};
    Selection selection{};
    Diagnostics diagnostics{};
    double geometry_expires_stamp_s = 0;
    std::uint64_t world_generation = 0;

    Result() {
        heights.fill(std::numeric_limits<float>::quiet_NaN());
        span.fill(std::numeric_limits<float>::quiet_NaN());
    }
    bool processing_ok() const { return status == Status::Ok; }
};

class ModelHeightGrid {
public:
    static constexpr std::size_t kRows = m20::v11::RiserExtractor::kRows;
    static constexpr std::size_t kColumns = m20::v11::RiserExtractor::kColumns;
    static constexpr std::size_t kCells = kRows * kColumns;
    static constexpr double kXMinimum = m20::v11::RiserExtractor::kXMinimum;
    static constexpr double kYMinimum = m20::v11::RiserExtractor::kYMinimum;
    static constexpr double kSpacing = m20::v11::RiserExtractor::kGridSpacing;
    static constexpr double kRoiXMinimum = -0.7;
    static constexpr double kRoiXMaximum = 1.2;
    static constexpr double kRoiHalfWidth = 0.6;
    static constexpr std::size_t kMaximumInputPoints = 250000;
    static constexpr std::size_t kMaximumRoiPointsPerScan = 24576;
    static constexpr std::size_t kMaximumScans = 32;
    static constexpr double kMaximumHistorySeconds = 2.0;
    static constexpr double kHeightClusterTolerance = 0.04;
    static constexpr std::size_t kMinimumSupport = 15;
    static constexpr double kFineSpacing = 0.02;
    static constexpr std::size_t kSpatialSupport = 3;

    static bool InProcessingRoi(double x, double y) {
        return x >= kRoiXMinimum && x <= kRoiXMaximum &&
               std::abs(y) <= kRoiHalfWidth;
    }

    explicit ModelHeightGrid(
        FeatureMode mode = FeatureMode::SignedEdges,
        double history_seconds = kMaximumHistorySeconds,
        HistoryMode history_mode = HistoryMode::LatestObservedFineCell,
        double source_window_seconds = 0)
        : mode_(mode), history_seconds_(history_seconds), history_mode_(history_mode),
          source_window_seconds_(source_window_seconds) {
        if (!std::isfinite(history_seconds_) || history_seconds_ < 0 ||
            history_seconds_ > kMaximumHistorySeconds) {
            throw std::invalid_argument("height-grid history");
        }
        if (!std::isfinite(source_window_seconds_) || source_window_seconds_ < 0 ||
            source_window_seconds_ > history_seconds_) throw std::invalid_argument("height-grid source window");
    }

    void Reset(std::uint64_t generation) {
        scans_.clear();
        fine_scans_.clear();
        generation_ = generation;
        last_stamp_s_ = 0;
    }

    Result Update(double stamp_s, const WorldPoint* points, std::size_t count,
                  const BasePose& pose, std::uint64_t world_generation,
                  bool command_forward = true) {
        Result result;
        result.world_generation = world_generation;
        result.diagnostics.input_points = count;
        if (history_seconds_ > 0 && world_generation == 0) {
            return Reject(std::move(result), Status::WorldGenerationRequired);
        }
        if (world_generation < generation_) {
            return Reject(std::move(result), Status::GenerationRollback);
        }
        if (world_generation != generation_) {
            Reset(world_generation);
        }
        if (!Finite(pose) || !std::isfinite(stamp_s) || stamp_s <= 0 ||
            (count != 0 && points == nullptr)) {
            return Reject(std::move(result), Status::InvalidInput);
        }
        if (stamp_s <= last_stamp_s_) {
            return Reject(std::move(result), Status::NonMonotonicSource);
        }
        if (count > kMaximumInputPoints) {
            return Reject(std::move(result), Status::InputBudgetExceeded);
        }
        while (!scans_.empty() &&
               stamp_s - scans_.front().stamp_s > history_seconds_) {
            scans_.pop_front();
        }
        if (history_mode_ == HistoryMode::MergePoints && scans_.size() == kMaximumScans) {
            return Reject(std::move(result), Status::HistoryBudgetExceeded);
        }

        Scan scan;
        scan.stamp_s = stamp_s;
        scan.points.reserve(std::min(count, kMaximumRoiPointsPerScan));
        const bool projected_yaw = std::isfinite(pose.cos_yaw) &&
                                   std::isfinite(pose.sin_yaw);
        const double cosine = projected_yaw ? pose.cos_yaw : std::cos(pose.yaw);
        const double sine = projected_yaw ? pose.sin_yaw : std::sin(pose.yaw);
        for (std::size_t index = 0; index < count; ++index) {
            const auto& point = points[index];
            if (!Finite(point)) {
                return Reject(std::move(result), Status::InvalidInput);
            }
            const double dx = point.x - pose.x;
            const double dy = point.y - pose.y;
            const double x = cosine * dx + sine * dy;
            const double y = -sine * dx + cosine * dy;
            if (!InProcessingRoi(x, y)) {
                continue;
            }
            if (scan.points.size() == kMaximumRoiPointsPerScan) {
                return Reject(std::move(result), Status::RoiBudgetExceeded);
            }
            scan.points.push_back(point);
        }
        result.diagnostics.roi_points = scan.points.size();
        last_stamp_s_ = stamp_s;
        if (history_mode_ == HistoryMode::LatestObservedFineCell) scans_.clear();
        scans_.push_back(std::move(scan));

        std::array<std::vector<Sample>, kCells> cells;
        result.diagnostics.oldest_support_stamp_s = stamp_s;
        using FineKey = std::pair<double, double>;
        const auto fine_key = [](const WorldPoint& point) {
            return FineKey{std::floor(point.x / kFineSpacing),
                           std::floor(point.y / kFineSpacing)};
        };
        std::vector<const Scan*> selected_scans;
        if (history_mode_ == HistoryMode::LatestObservedFineCell) {
            for (auto it = fine_scans_.begin(); it != fine_scans_.end();) {
                if (stamp_s - it->second.stamp_s > history_seconds_ ||
                    (source_window_seconds_ > 0 && stamp_s + source_window_seconds_ >=
                        it->second.stamp_s + history_seconds_)) {
                    it = fine_scans_.erase(it);
                } else {
                    ++it;
                }
            }
            std::map<FineKey, Scan> incoming;
            for (const auto& point : scans_.back().points) {
                auto& cell = incoming[fine_key(point)];
                cell.stamp_s = stamp_s;
                cell.points.push_back(point);
            }
            for (auto& entry : incoming) {
                auto old = fine_scans_.find(entry.first);
                if (old != fine_scans_.end() && entry.second.points.size() < kMinimumSupport) {
                    std::sort(entry.second.points.begin(), entry.second.points.end(),
                        [](const WorldPoint& a, const WorldPoint& b) { return a.z < b.z; });
                    const double anchor_z = entry.second.points[entry.second.points.size()/2].z;
                    const double anchor_x = (entry.first.first + .5) * kFineSpacing;
                    const double anchor_y = (entry.first.second + .5) * kFineSpacing;
                    std::size_t support = 0;
                    for (int dx=-3; dx<=3 && support<kMinimumSupport; ++dx) {
                        auto neighbour = incoming.lower_bound(
                            {entry.first.first + dx, entry.first.second - 3});
                        for (int dy=-3; dy<=3 && support<kMinimumSupport; ++dy) {
                            const FineKey key{entry.first.first + dx, entry.first.second + dy};
                            while (neighbour != incoming.end() && neighbour->first < key) ++neighbour;
                            if (neighbour == incoming.end() || neighbour->first != key) continue;
                            for (const auto& point : neighbour->second.points) {
                                if (std::abs(point.x-anchor_x)<=kSpacing*.5 &&
                                    std::abs(point.y-anchor_y)<=kSpacing*.5 &&
                                    std::abs(point.z-anchor_z)<=kHeightClusterTolerance) ++support;
                                if (support>=kMinimumSupport) break;
                            }
                        }
                    }
                    if (support < kMinimumSupport) continue;
                }
                fine_scans_[entry.first] = entry.second;
            }
            for (const auto& cell : fine_scans_) selected_scans.push_back(&cell.second);
        } else {
            for (const auto& retained : scans_) selected_scans.push_back(&retained);
        }
        for (const auto* selected_scan : selected_scans) {
            const auto& retained = *selected_scan;
            result.diagnostics.retained_points += retained.points.size();
            for (const auto& point : retained.points) {
                const double dx = point.x - pose.x;
                const double dy = point.y - pose.y;
                const double x = cosine * dx + sine * dy;
                const double y = -sine * dx + cosine * dy;
                if (!InProcessingRoi(x, y)) continue;
                const auto row = static_cast<long>(
                    std::lround((x - kXMinimum) / kSpacing));
                const auto column = static_cast<long>(
                    std::lround((y - kYMinimum) / kSpacing));
                if (row < 0 || row >= static_cast<long>(kRows) ||
                    column < 0 || column >= static_cast<long>(kColumns)) {
                    continue;
                }
                const double centre_x = kXMinimum + static_cast<double>(row) * kSpacing;
                const double centre_y = kYMinimum + static_cast<double>(column) * kSpacing;
                if (std::abs(x - centre_x) > kSpacing * 0.5 + 1e-12 ||
                    std::abs(y - centre_y) > kSpacing * 0.5 + 1e-12) {
                    continue;
                }
                cells[static_cast<std::size_t>(row * kColumns + column)].push_back(
                    {point.z, point.x, point.y, retained.stamp_s});
                result.diagnostics.oldest_support_stamp_s = std::min(
                    result.diagnostics.oldest_support_stamp_s, retained.stamp_s);
                if (retained.stamp_s == stamp_s) {
                    ++result.diagnostics.current_samples;
                } else {
                    ++result.diagnostics.history_samples;
                }
            }
        }

        for (std::size_t cell_index = 0; cell_index < kCells; ++cell_index) {
            auto& samples = cells[cell_index];
            if (samples.size() < kMinimumSupport) {
                continue;
            }
            std::sort(samples.begin(), samples.end(),
                      [](const Sample& left, const Sample& right) {
                          return left.z < right.z;
                      });
            bool selected = false;
            double selected_height = -std::numeric_limits<double>::infinity();
            double selected_span = 0;
            std::size_t selected_count = 0;
            double selected_distance = std::numeric_limits<double>::infinity();
            double selected_stamp = stamp_s;
            const double query_x = kXMinimum + (cell_index / kColumns) * kSpacing;
            const double query_y = kYMinimum + (cell_index % kColumns) * kSpacing;
            const double world_x = pose.x + cosine * query_x - sine * query_y;
            const double world_y = pose.y + sine * query_x + cosine * query_y;
            std::size_t begin = 0;
            while (begin < samples.size()) {
                std::size_t end = begin + 1;
                while (end < samples.size() &&
                       samples[end].z - samples[begin].z <= kHeightClusterTolerance) {
                    ++end;
                }
                const auto cluster_size = end - begin;
                if (cluster_size >= kMinimumSupport) {
                    const auto middle = begin + cluster_size / 2;
                    const double height = cluster_size % 2
                        ? samples[middle].z
                        : 0.5 * (samples[middle - 1].z + samples[middle].z);
                    std::array<double, kSpatialSupport> nearest;
                    nearest.fill(std::numeric_limits<double>::infinity());
                    for (std::size_t sample = begin; sample < end; ++sample) {
                        const double fine_x = (std::floor(samples[sample].x / kFineSpacing) + 0.5) * kFineSpacing;
                        const double fine_y = (std::floor(samples[sample].y / kFineSpacing) + 0.5) * kFineSpacing;
                        const double distance = (fine_x - world_x) * (fine_x - world_x) +
                            (fine_y - world_y) * (fine_y - world_y);
                        if (distance < nearest.back()) {
                            nearest.back() = distance;
                            std::sort(nearest.begin(), nearest.end());
                        }
                    }
                    const double distance = nearest.back();
                    if (!selected || distance < selected_distance - 1e-12 ||
                        (std::abs(distance - selected_distance) <= 1e-12 &&
                         (cluster_size > selected_count ||
                          (cluster_size == selected_count && height > selected_height)))) {
                        selected = true;
                        selected_height = height;
                        selected_span = samples[end - 1].z - samples[begin].z;
                        selected_count = cluster_size;
                        selected_distance = distance;
                        selected_stamp = stamp_s;
                        for (std::size_t sample = begin; sample < end; ++sample)
                            selected_stamp = std::min(selected_stamp, samples[sample].stamp_s);
                    }
                } else {
                    result.diagnostics.rejected_clusters += 1;
                }
                begin = end;
            }
            if (!selected || !std::isfinite(selected_height)) {
                continue;
            }
            result.heights[cell_index] = static_cast<float>(selected_height);
            result.observed_stamps[cell_index] = selected_stamp;
            result.support[cell_index] = static_cast<int>(selected_count);
            result.span[cell_index] = static_cast<float>(selected_span);
            result.diagnostics.populated_cells += 1;
            result.diagnostics.support_samples += selected_count;
        }
        result.diagnostics.retained_scans = scans_.size();
        result.diagnostics.oldest_retained_stamp_s = scans_.front().stamp_s;
        result.diagnostics.newest_retained_stamp_s = scans_.back().stamp_s;
        result.selection = Select(result.heights);
        result.selection.features = m20::v11::RiserExtractor::ExtractFeature(result.heights, mode_);
        result.status = Status::Ok;
        if (result.selection.features[0] || result.selection.features[3]) {
            double observed = stamp_s;
            for (const auto& edge : result.selection.raw) {
                if (!edge.valid) continue;
                for (int slot : {0, 3}) {
                    const auto& f = result.selection.features;
                    if (f[slot] && f[slot+1] == edge.height && f[slot+2] ==
                        m20::v11::RiserExtractor::ActorDistance(edge.distance, edge.height, mode_)) {
                        observed = std::min({observed,
                            result.observed_stamps[edge.lower_cell],
                            result.observed_stamps[edge.upper_cell]});
                    }
                }
            }
            result.geometry_expires_stamp_s =
                observed + history_seconds_;
        }
        if (!command_forward) {
            result.selection.features = {};
        }
        return result;
    }

    static constexpr std::size_t StorageBudgetBytes() {
        return kMaximumScans * kMaximumRoiPointsPerScan * sizeof(WorldPoint);
    }

private:
    struct Sample {
        double z = 0;
        double x = 0;
        double y = 0;
        double stamp_s = 0;
    };
    struct Scan {
        double stamp_s = 0;
        std::vector<WorldPoint> points;
    };

    static bool Finite(const WorldPoint& point) {
        return std::isfinite(point.x) && std::isfinite(point.y) &&
               std::isfinite(point.z);
    }
    static bool Finite(const BasePose& pose) {
        return std::isfinite(pose.x) && std::isfinite(pose.y) &&
               std::isfinite(pose.z) && std::isfinite(pose.yaw) &&
               ((std::isfinite(pose.cos_yaw) && std::isfinite(pose.sin_yaw)) ||
                (!std::isfinite(pose.cos_yaw) && !std::isfinite(pose.sin_yaw)));
    }
    Result Reject(Result result, Status status) const {
        result.status = status;
        result.heights.fill(std::numeric_limits<float>::quiet_NaN());
        result.support.fill(0);
        result.span.fill(std::numeric_limits<float>::quiet_NaN());
        result.selection = {};
        result.geometry_expires_stamp_s = 0;
        return result;
    }

    Selection Select(const HeightGrid& heights) const {
        Selection selection;
        std::vector<RawRiser> risers;
        using Extractor = m20::v11::RiserExtractor;
        for (std::size_t row = 0; row + 1 < kRows; ++row) {
            float best = -std::numeric_limits<float>::infinity();
            RawRiser candidate;
            for (std::size_t column = 0; column < kColumns; ++column) {
                const float y = static_cast<float>(kYMinimum) +
                    static_cast<float>(column) * static_cast<float>(kSpacing);
                if (std::abs(y) > Extractor::kCorridorHalfWidth + 1e-5F) {
                    continue;
                }
                const auto lower = row * kColumns + column;
                const auto upper = (row + 1) * kColumns + column;
                const float low = heights[lower];
                const float high = heights[upper];
                if (!std::isfinite(low) || !std::isfinite(high)) {
                    continue;
                }
                const float height = high - low;
                const float magnitude = std::abs(height);
                const bool sign_allowed = m20::v11::IsSignedMode(mode_) || height > 0;
                if (!sign_allowed || magnitude < Extractor::kMinimumStepHeight ||
                    magnitude > Extractor::kMaximumStepHeight || magnitude <= best) {
                    continue;
                }
                best = magnitude;
                candidate.valid = true;
                candidate.height = height;
                candidate.distance = Extractor::GridRiserDistance(static_cast<int>(row));
                candidate.lower_cell = lower;
                candidate.upper_cell = upper;
            }
            if (candidate.valid && candidate.distance > Extractor::kPassedDistance) {
                risers.push_back(candidate);
            }
        }
        if (risers.empty()) {
            return selection;
        }
        const auto actor_distance = [this](const RawRiser& riser) {
            return m20::v11::RiserExtractor::ActorDistance(
                riser.distance, riser.height, mode_);
        };
        const auto first = std::min_element(
            risers.begin(), risers.end(),
            [&](const RawRiser& left, const RawRiser& right) {
                return std::abs(actor_distance(left)) <
                       std::abs(actor_distance(right));
            });
        selection.raw[0] = *first;
        std::vector<RawRiser> later;
        for (const auto& riser : risers) {
            if (riser.distance > first->distance + Extractor::kMinimumRiserSeparation &&
                (riser.height > 0) == (first->height > 0)) {
                later.push_back(riser);
            }
        }
        std::sort(later.begin(), later.end(),
                  [](const RawRiser& left, const RawRiser& right) {
                      return left.distance < right.distance;
                  });
        if (!later.empty()) {
            selection.raw[1] = later.front();
        }
        const float first_distance = actor_distance(selection.raw[0]);
        if (first_distance >= Extractor::kAnticipationMinimum &&
            first_distance <= Extractor::kAnticipationMaximum) {
            selection.features = {
                1, selection.raw[0].height, first_distance, 0, 0, 0,
            };
            if (selection.raw[1].valid) {
                const float second_distance = actor_distance(selection.raw[1]);
                if (mode_ != FeatureMode::SignedEdgesRearAxle ||
                    (second_distance >= Extractor::kAnticipationMinimum &&
                     second_distance <= Extractor::kAnticipationMaximum)) {
                    selection.features[3] = 1;
                    selection.features[4] = selection.raw[1].height;
                    selection.features[5] = second_distance;
                }
            }
            return selection;
        }
        selection.promoted = true;
        if (selection.raw[1].valid) {
            const float second_distance = actor_distance(selection.raw[1]);
            if (second_distance >= Extractor::kAnticipationMinimum &&
                second_distance <= Extractor::kAnticipationMaximum) {
                selection.features = {
                    1, selection.raw[1].height, second_distance, 0, 0, 0,
                };
            }
        }
        return selection;
    }

    FeatureMode mode_;
    double history_seconds_ = kMaximumHistorySeconds;
    HistoryMode history_mode_ = HistoryMode::LatestObservedFineCell;
    double source_window_seconds_ = 0;
    double last_stamp_s_ = 0;
    std::uint64_t generation_ = 0;
    std::deque<Scan> scans_;
    std::map<std::pair<double, double>, Scan> fine_scans_;
};

}  // namespace gos6d::height
