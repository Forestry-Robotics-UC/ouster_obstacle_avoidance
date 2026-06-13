#pragma once

#include <vector>
#include <cfloat>
#include <sensor_msgs/PointCloud2.h>
#include <Eigen/Core>

#include "ouster_obstacle_avoidance/Types.hpp"

namespace ouster_obstacle_avoidance {

/**
 * ObstacleDetector
 *
 * Geometry-first local obstacle detector for forest terrain.
 *
 * It crops the Ouster cloud to a horizontal radius, estimates the *local ground*
 * per direction, and only considers returns inside the robot's drivable vertical
 * envelope (between `crossable_height` and `robot_height` above that local ground).
 * Within that envelope it distinguishes hard obstacles from traversable vegetation
 * purely by the SHAPE of the returns — no per-terrain / per-luminosity tuning:
 *
 *   - hard obstacle (trunk, stump, log, stone, person): opaque surface — its
 *     returns pile into one range bin with a tall vertical extent and little
 *     penetration beyond it;
 *   - vegetation (tall weeds/grass/foliage): porous — returns scatter across
 *     range bins (small per-bin vertical extent, high penetration).
 *
 * Near-IR is available as an optional confirmation only (off by default).
 *
 * Every frame is two tight passes over the cloud plus a cheap polar-grid sweep —
 * no PCL, no per-frame heap allocation (grid + scratch buffers are reused).
 */
class ObstacleDetector {
public:

    struct Params {
        // Image dimensions (n_cols used for the visualisation scan binning).
        int   n_rows          = 128;
        int   n_cols          = 1024;

        // Reconstruction radius — anything beyond this is ignored.
        float max_horiz_dist  = 5.00f;   // [m] (overwritten to field d_max by the node)

        // Number of angular sectors for aggregation.
        int   n_sectors       = 36;      // 10° each

        // ── Drivable vertical envelope, measured as height ABOVE LOCAL GROUND ──
        // Returns below `crossable_height` are driven over; returns whose whole
        // structure sits above `robot_height` are passed under. Only returns in
        // between can be obstacles.
        float crossable_height = 0.40f;  // [m] (set to the robot's real traversal clearance)
        float robot_height     = 1.20f;  // [m]
        int   ground_smooth_bins = 2;    // ± range-bin window for the ground lower-envelope

        // ── Polar grid ──
        float bin_size         = 0.10f;  // [m] radial thickness of polar bins
        int   max_range_bins   = 50;     // bins per sector (~5 m at 0.10 m)
        int   min_density_hits = 3;      // min in-envelope points per bin to consider it

        // ── Geometric solidity gate ──
        // A bin is a hard obstacle only when its in-envelope returns are ALL of:
        //   (1) a real vertical surface  — z-spread ≥ min_vertical_extent;
        //   (2) a local range PEAK       — far more returns concentrate at this
        //       range than at neighbouring ranges (≥ min_peak_ratio). Diffuse
        //       grass/ground spreads across bins and never peaks;
        //   (3) wide enough to matter    — horizontal (tangential) width
        //       ≥ min_obstacle_width. This is what separates a thin, tall, isolated
        //       WEED (a few cm wide — the robot pushes through it) from a tree
        //       trunk / wall / person / rock (≥ ~20 cm). Width is computed in metres
        //       so it is range-invariant; geometry only, no luminosity tuning.
        float min_vertical_extent = 0.15f;  // [m] vertical z-spread within one bin
        float min_peak_ratio      = 2.0f;   // count(b) vs mean of neighbouring bins
        int   local_window        = 4;      // ± range-bin window for the peak test
        float min_obstacle_width  = 0.20f;  // [m] min CONTIGUOUS horizontal width
        int   fine_az_bins        = 256;    // fine global-azimuth resolution for width

        // ── Near-IR vegetation veto (automatic, no fixed threshold) ──
        // Vegetation is bright in near-IR (chlorophyll); ground/bark/stone are darker.
        // Each frame we split the near-IR distribution into dark/bright classes with
        // Otsu's method (the automatic two-class threshold) and veto candidate bins
        // whose mean near-IR lands in the bright (vegetation) class. Because the whole
        // histogram scales with sunlight, the threshold self-adjusts to time-of-day /
        // terrain — nothing to hand-tune. The threshold is EMA-smoothed across frames.
        bool  use_nearir_veto   = true;
        float nearir_ema_alpha  = 0.10f; // smoothing of the auto threshold across frames
    };

    // Per (sector, range-bin) accumulator.
    struct PolarBin {
        int   count        = 0;          // in-envelope points
        float ground_min_z = +FLT_MAX;   // min z over ALL points (local-ground proxy)
        float env_min_z    = +FLT_MAX;   // min z over in-envelope points
        float env_max_z    = -FLT_MAX;   // max z over in-envelope points
        float sum_nearir   = 0.0f;       // for optional NIR confirmation
    };

    explicit ObstacleDetector(const Params& params);

    /**
     * process — main per-frame entry point.
     *
     * @param cloud_msg   sensor_msgs/PointCloud2 (Ouster)
     * @param points_out  in-envelope obstacle-candidate points (for visualisation)
     * @param sectors_out per-sector nearest hard-obstacle distance (size = n_sectors)
     */
    void process(const sensor_msgs::PointCloud2& cloud_msg,
                 std::vector<ObstaclePoint>& points_out,
                 std::vector<SectorData>&    sectors_out);

    /**
     * Aggregated 1D "scan" — column-wise minimum range. Size = n_cols.
     * Used only for visualisation. Valid after the most recent process() call.
     */
    const std::vector<float>& getAggregatedScan() const { return aggregated_scan_; }

private:
    // Compact per-point record kept between the two passes (reused each frame).
    struct PtRec {
        float x, y, z, horiz_dist, nearir, az;
        int   sector, bin;
    };

    Params params_;

    std::vector<float>    aggregated_scan_;  // n_cols entries (viz)
    std::vector<PolarBin> grid_;             // n_sectors * max_range_bins (reused)
    std::vector<int>      occ_az_;           // max_range_bins * fine_az_bins occupancy (reused)
    std::vector<PtRec>    pts_;              // per-frame scratch points (reused)
    std::vector<float>    ground_z_;         // per-sector ground profile scratch
    std::vector<float>    nir_scratch_;      // near-IR values scratch (Otsu)
    float nir_veg_thresh_ema_ = -1.0f;       // EMA-smoothed auto vegetation threshold

    int angleToSector(float angle_rad) const;
    // Contiguous angular width [m] of the occupied structure at (sector, range-bin).
    float contiguousWidth(int sector, int b, float dist) const;
    // Automatic near-IR vegetation threshold (Otsu over this frame's points); <0 if N/A.
    float otsuNearirThreshold();
    inline PolarBin& bin(int sector, int b) { return grid_[sector * params_.max_range_bins + b]; }
};

} // namespace ouster_obstacle_avoidance
