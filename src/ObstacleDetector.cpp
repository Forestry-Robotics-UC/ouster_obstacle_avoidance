#include "ouster_obstacle_avoidance/ObstacleDetector.hpp"
#include <ros/ros.h>
#include <algorithm>
#include <cmath>

namespace ouster_obstacle_avoidance {

ObstacleDetector::ObstacleDetector(const Params& params)
    : params_(params)
{
    aggregated_scan_.resize(params_.n_cols, 100.0f);
    grid_.resize(static_cast<size_t>(params_.n_sectors) * params_.max_range_bins);
    ground_z_.resize(static_cast<size_t>(params_.n_sectors) * params_.max_range_bins);
    occ_az_.resize(static_cast<size_t>(params_.max_range_bins) * params_.fine_az_bins);
    pts_.reserve(params_.n_rows * params_.n_cols / 4);
}

void ObstacleDetector::process(const sensor_msgs::PointCloud2& cloud_msg,
                               std::vector<ObstaclePoint>& points_out,
                               std::vector<SectorData>&    sectors_out)
{
    constexpr float kFarValue = 100.0f;
    const int   B            = params_.max_range_bins;
    const float two_pi       = 2.0f * static_cast<float>(M_PI);
    const float sector_width = two_pi / static_cast<float>(params_.n_sectors);
    const float max_horiz_sq = params_.max_horiz_dist * params_.max_horiz_dist;

    points_out.clear();
    points_out.reserve(cloud_msg.width * cloud_msg.height / 10);

    sectors_out.assign(params_.n_sectors, SectorData{});
    for (int s = 0; s < params_.n_sectors; ++s) {
        sectors_out[s].angle    = (s + 0.5f) * sector_width;
        sectors_out[s].d_min    = kFarValue;
        sectors_out[s].occupied = false;
    }

    std::fill(aggregated_scan_.begin(), aggregated_scan_.end(), kFarValue);
    std::fill(grid_.begin(), grid_.end(), PolarBin{});
    std::fill(occ_az_.begin(), occ_az_.end(), 0);
    pts_.clear();

    // ── Field offsets ─────────────────────────────────────────────────────────
    int x_offset = -1, y_offset = -1, z_offset = -1;
    int ambient_offset = -1; uint8_t ambient_type = 0;
    for (const auto& field : cloud_msg.fields) {
        if      (field.name == "x") x_offset = field.offset;
        else if (field.name == "y") y_offset = field.offset;
        else if (field.name == "z") z_offset = field.offset;
        else if (field.name == "ambient") { ambient_offset = field.offset; ambient_type = field.datatype; }
    }
    if (x_offset == -1 || y_offset == -1 || z_offset == -1) {
        ROS_WARN_ONCE("[Avoidance] PointCloud2 missing x/y/z!");
        return;
    }

    auto get_float_field = [](const uint8_t* fp, uint8_t datatype) -> float {
        switch (datatype) {
            case sensor_msgs::PointField::INT8:   return *reinterpret_cast<const int8_t*>(fp);
            case sensor_msgs::PointField::UINT8:  return *reinterpret_cast<const uint8_t*>(fp);
            case sensor_msgs::PointField::INT16:  return *reinterpret_cast<const int16_t*>(fp);
            case sensor_msgs::PointField::UINT16: return *reinterpret_cast<const uint16_t*>(fp);
            case sensor_msgs::PointField::INT32:  return *reinterpret_cast<const int32_t*>(fp);
            case sensor_msgs::PointField::UINT32: return *reinterpret_cast<const uint32_t*>(fp);
            case sensor_msgs::PointField::FLOAT32:return *reinterpret_cast<const float*>(fp);
            case sensor_msgs::PointField::FLOAT64:return static_cast<float>(*reinterpret_cast<const double*>(fp));
        }
        return 0.0f;
    };

    // ── Pass 1: crop to radius, bin, accumulate local-ground proxy ─────────────
    const uint8_t* ptr = cloud_msg.data.data();
    const size_t point_step = cloud_msg.point_step;
    const size_t num_points = static_cast<size_t>(cloud_msg.width) * cloud_msg.height;

    for (size_t i = 0; i < num_points; ++i, ptr += point_step) {
        const float x = *reinterpret_cast<const float*>(ptr + x_offset);
        const float y = *reinterpret_cast<const float*>(ptr + y_offset);
        const float z = *reinterpret_cast<const float*>(ptr + z_offset);

        if (std::isnan(x) || (x == 0.0f && y == 0.0f && z == 0.0f)) continue;

        const float horiz_sq = x * x + y * y;
        if (horiz_sq > max_horiz_sq) continue;
        const float horiz_dist = std::sqrt(horiz_sq);

        const float az      = std::atan2(y, x);
        const float az_norm = az < 0.0f ? az + two_pi : az;

        // Visualisation scan (column-wise min range).
        int col = static_cast<int>((az_norm / two_pi) * params_.n_cols);
        col = std::clamp(col, 0, params_.n_cols - 1);
        if (horiz_dist < aggregated_scan_[col]) aggregated_scan_[col] = horiz_dist;

        const int sector_idx = angleToSector(az_norm);
        const int bin_idx    = static_cast<int>(horiz_dist / params_.bin_size);
        if (bin_idx < 0 || bin_idx >= B) continue;

        float nearir_val = 0.0f;
        if (ambient_offset != -1)
            nearir_val = get_float_field(ptr + ambient_offset, ambient_type);

        // Local-ground proxy: minimum z seen in this bin over ALL points.
        PolarBin& gb = bin(sector_idx, bin_idx);
        if (z < gb.ground_min_z) gb.ground_min_z = z;

        pts_.push_back({x, y, z, horiz_dist, nearir_val, az_norm, sector_idx, bin_idx});
    }

    // ── Per-sector local-ground profile: windowed lower envelope + gap fill ────
    const int W = params_.ground_smooth_bins;
    for (int s = 0; s < params_.n_sectors; ++s) {
        float* g = &ground_z_[static_cast<size_t>(s) * B];
        for (int b = 0; b < B; ++b) {
            float m = FLT_MAX;
            const int lo = std::max(0, b - W), hi = std::min(B - 1, b + W);
            for (int w = lo; w <= hi; ++w)
                m = std::min(m, bin(s, w).ground_min_z);
            g[b] = m;
        }
        // Forward then backward fill so empty bins inherit the nearest known ground.
        float last = FLT_MAX;
        for (int b = 0; b < B; ++b) { if (g[b] != FLT_MAX) last = g[b]; else g[b] = last; }
        last = FLT_MAX;
        for (int b = B - 1; b >= 0; --b) { if (g[b] != FLT_MAX) last = g[b]; else g[b] = last; }
    }

    // ── Pass 2: keep only returns inside the drivable vertical envelope ────────
    for (const PtRec& p : pts_) {
        const float ground = ground_z_[static_cast<size_t>(p.sector) * B + p.bin];
        if (ground == FLT_MAX) continue;                 // no ground info for this column
        const float h = p.z - ground;                    // height above local ground
        if (h < params_.crossable_height || h > params_.robot_height) continue;

        PolarBin& bn = bin(p.sector, p.bin);
        bn.count++;
        bn.env_min_z = std::min(bn.env_min_z, p.z);
        bn.env_max_z = std::max(bn.env_max_z, p.z);
        bn.sum_nearir += p.nearir;

        // Fine global-azimuth occupancy at this range bin (for the width test).
        int fa = static_cast<int>(p.az / (2.0f * static_cast<float>(M_PI)) * params_.fine_az_bins);
        fa = std::clamp(fa, 0, params_.fine_az_bins - 1);
        occ_az_[static_cast<size_t>(p.bin) * params_.fine_az_bins + fa]++;

        ObstaclePoint op;
        op.x = p.x; op.y = p.y; op.z = p.z;
        op.horiz_dist = p.horiz_dist;
        op.nearir = p.nearir;
        op.reflectivity = 0.0f;
        op.sector = p.sector; op.bin = p.bin;
        op.is_obstacle = false;             // set below once the sweep picks a bin
        points_out.push_back(op);
    }

    // ── Automatic near-IR vegetation threshold (Otsu, EMA-smoothed) ────────────
    if (params_.use_nearir_veto) {
        const float t = otsuNearirThreshold();
        if (t > 0.0f) {
            nir_veg_thresh_ema_ = (nir_veg_thresh_ema_ < 0.0f)
                ? t
                : (1.0f - params_.nearir_ema_alpha) * nir_veg_thresh_ema_
                  + params_.nearir_ema_alpha * t;
        }
    }

    // ── Classification sweep: nearest hard-obstacle bin per sector ─────────────
    // A bin is solid when it is a real vertical surface AND a local range peak
    // (returns concentrate at this range, far above the neighbouring-range mean).
    std::vector<int> chosen_bin(params_.n_sectors, -1);
    const int L = params_.local_window;

    for (int s = 0; s < params_.n_sectors; ++s) {
        for (int b = 0; b < B; ++b) {
            const PolarBin& bn = bin(s, b);
            if (bn.count < params_.min_density_hits) continue;

            const float vertical_extent = bn.env_max_z - bn.env_min_z;
            if (vertical_extent < params_.min_vertical_extent) continue;

            // Width test: a thin, tall, isolated weed (few cm wide) is geometrically
            // a "thin pole" and would otherwise pass the vertical + peak tests. Measure
            // the CONTIGUOUS angular width of the structure on a fine global-azimuth
            // grid at this range: a real surface fills neighbouring azimuths; scattered
            // weeds do not. Width is in metres, so it is range-invariant.
            const float dist = (b + 0.5f) * params_.bin_size;
            const float width = contiguousWidth(s, b, dist);
            if (width < params_.min_obstacle_width) continue;

            // Local range-peak test: mean in-envelope count of neighbouring bins.
            const int lo = std::max(0, b - L), hi = std::min(B - 1, b + L);
            int neigh_sum = 0, neigh_n = 0;
            for (int w = lo; w <= hi; ++w) {
                if (w == b) continue;
                neigh_sum += bin(s, w).count;
                ++neigh_n;
            }
            const float neigh_mean = (neigh_n > 0)
                                   ? static_cast<float>(neigh_sum) / neigh_n : 0.0f;
            const bool is_peak = (neigh_mean <= 0.0f) ||
                (static_cast<float>(bn.count) >= params_.min_peak_ratio * neigh_mean);
            if (!is_peak) continue;

            // Near-IR vegetation veto: candidate bins brighter than the automatic
            // (Otsu) vegetation threshold are tall weeds, not hard obstacles.
            if (params_.use_nearir_veto && nir_veg_thresh_ema_ > 0.0f) {
                const float avg_nearir = bn.sum_nearir / static_cast<float>(bn.count);
                if (avg_nearir > nir_veg_thresh_ema_) continue;
            }

            sectors_out[s].d_min    = dist;
            sectors_out[s].occupied = true;
            chosen_bin[s] = b;
            break;  // nearest hard obstacle in this sector
        }
    }

    // ── Tag the points that belong to the chosen obstacle bin (for viz) ────────
    for (ObstaclePoint& op : points_out)
        op.is_obstacle = (chosen_bin[op.sector] == op.bin);
}

float ObstacleDetector::otsuNearirThreshold()
{
    const size_t n = pts_.size();
    if (n < 50) return -1.0f;

    // Robust bounds (2nd / 98th percentile) so a few bright outliers don't
    // collapse the histogram resolution.
    nir_scratch_.clear();
    nir_scratch_.reserve(n);
    for (const PtRec& p : pts_) nir_scratch_.push_back(p.nearir);
    const size_t i2  = n * 2  / 100;
    const size_t i98 = n * 98 / 100;
    std::nth_element(nir_scratch_.begin(), nir_scratch_.begin() + i2,  nir_scratch_.end());
    const float lo = nir_scratch_[i2];
    std::nth_element(nir_scratch_.begin(), nir_scratch_.begin() + i98, nir_scratch_.end());
    const float hi = nir_scratch_[i98];
    if (hi <= lo) return -1.0f;  // ~uniform near-IR ⇒ no usable split

    constexpr int K = 128;
    int hist[K] = {0};
    for (const PtRec& p : pts_) {
        int k = static_cast<int>((p.nearir - lo) / (hi - lo) * K);
        hist[k = std::clamp(k, 0, K - 1)]++;
    }

    // Otsu: threshold bin maximising between-class variance.
    double sum = 0.0;
    for (int i = 0; i < K; ++i) sum += static_cast<double>(i) * hist[i];
    double sumB = 0.0, maxVar = -1.0;
    long   wB = 0;
    int    thr = 0;
    for (int i = 0; i < K; ++i) {
        wB += hist[i];
        if (wB == 0) continue;
        const long wF = static_cast<long>(n) - wB;
        if (wF == 0) break;
        sumB += static_cast<double>(i) * hist[i];
        const double mB = sumB / wB;
        const double mF = (sum - sumB) / wF;
        const double var = static_cast<double>(wB) * wF * (mB - mF) * (mB - mF);
        if (var > maxVar) { maxVar = var; thr = i; }
    }
    // Map the threshold bin (its upper edge) back to a near-IR value.
    return lo + (thr + 1) * (hi - lo) / K;
}

float ObstacleDetector::contiguousWidth(int s, int b, float dist) const
{
    const int F = params_.fine_az_bins;
    const size_t base = static_cast<size_t>(b) * F;
    auto occ = [&](int f) -> int { f = ((f % F) + F) % F; return occ_az_[base + f]; };

    // Densest occupied fine-azimuth bin within this sector (count≥density ⇒ exists).
    const int f_lo = s * F / params_.n_sectors;
    const int f_hi = (s + 1) * F / params_.n_sectors - 1;
    int f_best = f_lo, best = -1;
    for (int f = f_lo; f <= f_hi; ++f) {
        const int o = occ(f);
        if (o > best) { best = o; f_best = f; }
    }
    if (best <= 0) return 0.0f;

    // Expand across the contiguous occupied run (modular, capped at the full ring).
    int left = f_best, right = f_best, steps = 0;
    while (occ(left - 1) > 0 && steps < F) { --left; ++steps; }
    steps = 0;
    while (occ(right + 1) > 0 && steps < F) { ++right; ++steps; }
    int run = right - left + 1;
    if (run > F) run = F;

    return run * (2.0f * static_cast<float>(M_PI) / F) * dist;
}

int ObstacleDetector::angleToSector(float angle_rad) const
{
    const float sector_width = 2.0f * static_cast<float>(M_PI)
                             / static_cast<float>(params_.n_sectors);
    const int s = static_cast<int>(angle_rad / sector_width);
    return std::clamp(s, 0, params_.n_sectors - 1);
}

} // namespace ouster_obstacle_avoidance
