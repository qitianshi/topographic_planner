#include <cmath>
#include <limits>
#include <vector>

#include <grid_map_core/grid_map_core.hpp>
#include <gtest/gtest.h>

#include "topographic_planner/pathfinder.hpp"
#include "topographic_planner/smoother.hpp"

namespace {

constexpr const char* kElevLayer = "elevation";
constexpr const char* kTravLayer = "traversability";

grid_map::GridMap make_flat_map(double length_x, double length_y, double res,
                                float elev = 0.0f, float trav = 0.0f) {
  grid_map::GridMap map({kElevLayer, kTravLayer});
  map.setBasicLayers({kElevLayer, kTravLayer});
  map.setGeometry(grid_map::Length(length_x, length_y), res);
  map[kElevLayer].setConstant(elev);
  map[kTravLayer].setConstant(trav);
  return map;
}

double compute_path_length(const pathfinder::Path& path) {
  double total = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    total += (path[i] - path[i - 1]).norm();
  }
  return total;
}

double compute_bending_energy(const pathfinder::Path& path) {
  double energy = 0.0;
  for (size_t i = 1; i + 1 < path.size(); ++i) {
    const grid_map::Position lap = path[i - 1] + path[i + 1] - 2.0 * path[i];
    energy += lap.squaredNorm();
  }
  return energy;
}

double sample_elev_strict(const grid_map::GridMap& map,
                          const grid_map::Position& pos) {
  float z = map.atPosition(kElevLayer, pos,
                           grid_map::InterpolationMethods::INTER_LINEAR);
  if (std::isfinite(z)) return static_cast<double>(z);
  return static_cast<double>(
      map.atPosition(kElevLayer, pos,
                     grid_map::InterpolationMethods::INTER_NEAREST));
}

void expect_waypoints_and_segments_safe(const grid_map::GridMap& map,
                                        const smoother::Config& cfg,
                                        const pathfinder::Path& path,
                                        bool check_intermediate_slope = false) {
  const double res = map.getResolution();
  for (size_t i = 0; i < path.size(); ++i) {
    grid_map::Index idx;
    ASSERT_TRUE(map.getIndex(path[i], idx)) << "Waypoint " << i << " OOB";
    const float trav = map.at(cfg.trav_layer, idx);
    const float elev = map.at(cfg.elev_layer, idx);
    EXPECT_TRUE(std::isfinite(trav)) << "Waypoint " << i << " NaN trav";
    EXPECT_TRUE(std::isfinite(elev)) << "Waypoint " << i << " NaN elev";
    EXPECT_LT(trav, pathfinder::lethal_trav)
        << "Waypoint " << i << " entered lethal/inscribed cell";
  }

  for (size_t i = 1; i < path.size(); ++i) {
    const double seg_len = (path[i] - path[i - 1]).norm();
    ASSERT_GT(seg_len, 1e-6);

    const double z_a = sample_elev_strict(map, path[i - 1]);
    const double z_b = sample_elev_strict(map, path[i]);
    EXPECT_LT(std::abs(z_b - z_a) / seg_len, cfg.max_grad + 1e-4)
        << "Chord slope exceeded max_grad on segment " << (i - 1) << "->" << i;

    const int steps =
        std::max(2, static_cast<int>(std::ceil(seg_len / (0.25 * res))));
    grid_map::Position prev_sample = path[i - 1];
    double prev_z = z_a;
    for (int k = 1; k <= steps; ++k) {
      const double t = static_cast<double>(k) / steps;
      const grid_map::Position sample =
          path[i - 1] + t * (path[i] - path[i - 1]);
      grid_map::Index idx;
      ASSERT_TRUE(map.getIndex(sample, idx));
      const float trav = map.at(cfg.trav_layer, idx);
      const float elev = map.at(cfg.elev_layer, idx);
      EXPECT_TRUE(std::isfinite(trav)) << "Segment crossed NaN trav";
      EXPECT_TRUE(std::isfinite(elev)) << "Segment crossed NaN elev";
      EXPECT_LT(trav, pathfinder::lethal_trav) << "Segment crossed lethal cell";

      if (check_intermediate_slope) {
        const double cur_z = sample_elev_strict(map, sample);
        const double ds = (sample - prev_sample).norm();
        EXPECT_LT(std::abs(cur_z - prev_z) / ds, cfg.max_grad + 1e-3)
            << "Intermediate terrain along segment " << (i - 1) << "->" << i
            << " exceeded max_grad at t=" << t;
        prev_sample = sample;
        prev_z = cur_z;
      }
    }
  }
}

pathfinder::Path make_l_shaped_path(double x0, double y0, double x1, double y1,
                                    double step) {
  pathfinder::Path path;
  for (double x = x0; x <= x1 + 1e-9; x += step) {
    path.emplace_back(x, y0);
  }
  for (double y = y0 + step; y <= y1 + 1e-9; y += step) {
    path.emplace_back(x1, y);
  }
  return path;
}

}  // namespace

/**
 * Tests endpoint invariance during smoothing.
 * Expects start and goal waypoints to remain strictly unchanged after
 * relaxation.
 */
TEST(SmootherTest, PinsStartAndGoalEndpoints) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  smoother::Config cfg;
  auto path = make_l_shaped_path(-1.0, -1.0, 1.0, 1.0, 0.1);
  const grid_map::Position orig_start = path.front();
  const grid_map::Position orig_goal = path.back();

  smoother::smooth(map, cfg, path);

  EXPECT_EQ(path.front(), orig_start);
  EXPECT_EQ(path.back(), orig_goal);
}

/**
 * Tests geometric smoothing on an unobstructed flat plane with an L-shaped
 * input path. Expects strictly shorter total path length, strictly lower
 * discrete bending energy, and all waypoints/segments safe.
 */
TEST(SmootherTest, ReducesLengthAndBendingOnFlatPlane) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  smoother::Config cfg;
  cfg.w_data = 0.05f;
  cfg.w_smooth = 0.4f;
  cfg.max_iterations = 80;

  auto path = make_l_shaped_path(-1.0, -1.0, 1.0, 1.0, 0.1);
  const double orig_len = compute_path_length(path);
  const double orig_bend = compute_bending_energy(path);

  smoother::smooth(map, cfg, path);

  EXPECT_LT(compute_path_length(path), orig_len);
  EXPECT_LT(compute_bending_energy(path), orig_bend);
  expect_waypoints_and_segments_safe(map, cfg, path);
}

/**
 * Tests degenerate inputs (0, 1, or 2 waypoints, and max_iterations == 0).
 * Expects smooth() to be a safe no-op leaving every path unchanged.
 */
TEST(SmootherTest, NoOpOnShortPathsAndZeroIterations) {
  auto map = make_flat_map(2.0, 2.0, 0.1);
  smoother::Config cfg;

  pathfinder::Path empty_path;
  smoother::smooth(map, cfg, empty_path);
  EXPECT_TRUE(empty_path.empty());

  pathfinder::Path single = {{0.0, 0.0}};
  smoother::smooth(map, cfg, single);
  ASSERT_EQ(single.size(), 1u);
  EXPECT_EQ(single[0], grid_map::Position(0.0, 0.0));

  pathfinder::Path two = {{0.0, 0.0}, {0.5, 0.5}};
  smoother::smooth(map, cfg, two);
  ASSERT_EQ(two.size(), 2u);
  EXPECT_EQ(two[0], grid_map::Position(0.0, 0.0));
  EXPECT_EQ(two[1], grid_map::Position(0.5, 0.5));

  auto l_path = make_l_shaped_path(-0.5, -0.5, 0.5, 0.5, 0.1);
  const auto l_copy = l_path;
  cfg.max_iterations = 0;
  smoother::smooth(map, cfg, l_path);
  EXPECT_EQ(l_path, l_copy);
}

/**
 * Tests smoothing on a GridMap missing a required layer.
 * Expects smooth() to return without throwing and leave the path unmodified.
 */
TEST(SmootherTest, NoOpOnMissingLayers) {
  grid_map::GridMap map_missing({kElevLayer});
  map_missing.setGeometry(grid_map::Length(2.0, 2.0), 0.1);
  smoother::Config cfg;

  auto path = make_l_shaped_path(-0.5, -0.5, 0.5, 0.5, 0.1);
  const auto orig = path;
  EXPECT_NO_THROW(smoother::smooth(map_missing, cfg, path));
  EXPECT_EQ(path, orig);
}

/**
 * Tests obstacle safety when smoothing an L-shaped path around a solid lethal
 * (254) corner block. Expects no waypoint or interpolated segment to enter any
 * cell with traversability >= 253.
 */
TEST(SmootherTest, NeverEntersLethalCornerObstacle) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  // Put a lethal square block inside the L-bend (x in [-0.6, 0.7], y in [-0.6, 0.7])
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (pos.x() >= -0.6 && pos.x() <= 0.7 && pos.y() >= -0.6 &&
        pos.y() <= 0.7) {
      map.at(kTravLayer, *it) = 254.0f;
    }
  }

  smoother::Config cfg;
  cfg.w_data = 0.05f;
  cfg.w_smooth = 0.45f;
  cfg.max_iterations = 100;

  auto path = make_l_shaped_path(-1.0, -1.0, 1.0, 1.0, 0.1);
  smoother::smooth(map, cfg, path);

  expect_waypoints_and_segments_safe(map, cfg, path);
}

/**
 * Tests continuous segment collision safety around a 1-cell-thick lethal (254)
 * wall protruding into a U-shaped path. Expects no smoothed segment to cut
 * across the thin lethal wall.
 */
TEST(SmootherTest, NeverCutsAcrossThinLethalOrNanWall) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  // Single-cell-thick lethal wall protruding into the L-bend at x = 0.0, y in [-0.6, 0.8]
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (std::abs(pos.x()) < 0.06 && pos.y() >= -0.6 && pos.y() <= 0.8) {
      map.at(kTravLayer, *it) = 254.0f;
    }
  }

  smoother::Config cfg;
  cfg.w_data = 0.0f;
  cfg.w_smooth = 0.45f;
  cfg.max_iterations = 100;

  // Path goes up on the left of the wall, around the tip at y = 1.0, then down on the right
  pathfinder::Path path;
  for (double y = -0.5; y <= 1.0 + 1e-9; y += 0.1) path.emplace_back(-0.2, y);
  for (double x = -0.1; x <= 0.2 + 1e-9; x += 0.1) path.emplace_back(x, 1.0);
  for (double y = 0.9; y >= -0.5 - 1e-9; y -= 0.1) path.emplace_back(0.2, y);

  smoother::smooth(map, cfg, path);

  expect_waypoints_and_segments_safe(map, cfg, path);
}

/**
 * Tests the traversability-budget guardrail (max_trav_increase) when smoothing
 * next to a high-cost non-lethal zone (trav=150 vs orig_trav=10).
 * Expects every smoothed waypoint to remain <= orig_trav + max_trav_increase.
 */
TEST(SmootherTest, RespectsMaxTravIncreaseBudget) {
  auto map = make_flat_map(4.0, 4.0, 0.1, 0.0f, 10.0f);
  // High-cost (but non-lethal) zone inside the L-bend
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (pos.x() > -0.7 && pos.y() > -0.7 && pos.x() < 0.8 && pos.y() < 0.8) {
      map.at(kTravLayer, *it) = 150.0f;
    }
  }

  smoother::Config cfg;
  cfg.w_data = 0.0f;
  cfg.w_smooth = 0.45f;
  cfg.w_trav = 0.0f;
  cfg.max_trav_increase = 30.0f;
  cfg.max_iterations = 100;

  auto path = make_l_shaped_path(-1.0, -1.0, 1.0, 1.0, 0.1);
  smoother::smooth(map, cfg, path);

  for (const auto& pt : path) {
    const float trav = map.atPosition(kTravLayer, pt);
    EXPECT_LE(trav, 10.0f + cfg.max_trav_increase + 1e-3f);
  }
}

/**
 * Tests the hard slope cutoff (max_grad) around a raised plateau with cliff
 * edges exceeding max_grad. Expects all smoothed waypoints and segments to stay
 * within max_grad.
 */
TEST(SmootherTest, RespectsMaxGradientConstraint) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  // Raised plateau (height 0.6m -> cliff edge > max_grad=0.5) inside the L-bend
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (pos.x() >= -0.6 && pos.x() <= 0.7 && pos.y() >= -0.6 &&
        pos.y() <= 0.7) {
      map.at(kElevLayer, *it) = 0.6f;
    }
  }

  smoother::Config cfg;
  cfg.w_data = 0.05f;
  cfg.w_smooth = 0.45f;
  cfg.max_grad = 0.5f;
  cfg.max_iterations = 100;

  auto path = make_l_shaped_path(-1.0, -1.0, 1.0, 1.0, 0.1);
  smoother::smooth(map, cfg, path);

  expect_waypoints_and_segments_safe(map, cfg, path);
}

/**
 * Tests strict intermediate-terrain slope safety around a 1-cell-wide steep
 * ridge (gradient 5.0 >> max_grad=0.5) with zero traversability cost.
 * Expects smoothed segments NOT to bridge across the ridge even when both
 * segment endpoints sit on flat z=0 ground (chord slope == 0).
 */
TEST(SmootherTest, StrictSegmentIntermediateSlopeSafetyAcrossThinSteepRidge) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    // 1-cell-wide steep ridge (height 0.5m over 0.1m -> gradient = 5.0 >> 0.5)
    // with zero traversability cost (purely an elevation/slope hazard)
    if (std::abs(pos.x()) < 0.06 && pos.y() >= -0.6 && pos.y() <= 0.8) {
      map.at(kElevLayer, *it) = 0.5f;
    }
  }

  smoother::Config cfg;
  cfg.w_data = 0.0f;
  cfg.w_smooth = 0.45f;
  cfg.max_grad = 0.5f;
  cfg.max_iterations = 120;

  // Valid U-shaped path going cleanly around the ridge tip at y = 1.0
  pathfinder::Path path;
  for (double y = -0.5; y <= 1.0 + 1e-9; y += 0.1) path.emplace_back(-0.2, y);
  for (double x = -0.1; x <= 0.2 + 1e-9; x += 0.1) path.emplace_back(x, 1.0);
  for (double y = 0.9; y >= -0.5 - 1e-9; y -= 0.1) path.emplace_back(0.2, y);

  smoother::smooth(map, cfg, path);

  expect_waypoints_and_segments_safe(map, cfg, path,
                                     /*check_intermediate_slope=*/true);
}

/**
 * Tests the traversability-gradient descent term (w_trav) on a straight path
 * along a smooth lateral cost ramp (cost increasing with +y).
 * Expects interior waypoints to shift toward the lower-cost y < 0 side.
 */
TEST(SmootherTest, TraversabilityGradientPushesAwayFromHighCost) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  // Smooth lateral traversability ramp: trav increases with +y
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    const double t = std::clamp((pos.y() + 2.0) * 50.0, 0.0, 200.0);
    map.at(kTravLayer, *it) = static_cast<float>(t);
  }

  smoother::Config cfg;
  cfg.w_data = 0.05f;
  cfg.w_smooth = 0.2f;
  cfg.w_trav = 0.4f;
  cfg.w_slope = 0.0f;
  cfg.max_iterations = 80;

  // Straight horizontal path along y = 0
  pathfinder::Path path;
  for (double x = -1.0; x <= 1.0 + 1e-9; x += 0.1) path.emplace_back(x, 0.0);

  smoother::smooth(map, cfg, path);

  // Interior waypoints should drift meaningfully toward y < 0 (lower cost)
  // compared to smoothing with w_trav = 0 (which keeps a straight line at y = 0).
  double mean_interior_y = 0.0;
  for (size_t i = 1; i + 1 < path.size(); ++i) mean_interior_y += path[i].y();
  mean_interior_y /= static_cast<double>(path.size() - 2);
  EXPECT_LT(mean_interior_y, -0.005);
}

/**
 * Tests the along-path slope-gradient term (w_slope) on a path crossing the
 * flank of a smooth Gaussian hill. Expects enabling w_slope > 0 to produce
 * strictly lower total squared slope energy than w_slope == 0.
 */
TEST(SmootherTest, SlopeGradientReducesAlongPathSlopeOverHill) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  // Smooth Gaussian hill centered at (0, 0.3) so path along y=0 feels a lateral slope
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    const double dx = pos.x();
    const double dy = pos.y() - 0.3;
    const double z = 0.35 * std::exp(-(dx * dx + dy * dy) / (2.0 * 0.6 * 0.6));
    map.at(kElevLayer, *it) = static_cast<float>(z);
  }

  auto slope_energy = [&](const pathfinder::Path& p) {
    double e = 0.0;
    for (size_t i = 1; i < p.size(); ++i) {
      const double d = (p[i] - p[i - 1]).norm();
      const double dz =
          sample_elev_strict(map, p[i]) - sample_elev_strict(map, p[i - 1]);
      e += (dz / d) * (dz / d);
    }
    return e;
  };

  pathfinder::Path base_path;
  for (double x = -1.2; x <= 1.2 + 1e-9; x += 0.1) base_path.emplace_back(x, 0.0);

  smoother::Config cfg_no_slope;
  cfg_no_slope.w_data = 0.05f;
  cfg_no_slope.w_smooth = 0.2f;
  cfg_no_slope.w_trav = 0.0f;
  cfg_no_slope.w_slope = 0.0f;
  cfg_no_slope.max_iterations = 80;

  smoother::Config cfg_with_slope = cfg_no_slope;
  cfg_with_slope.w_slope = 0.4f;

  auto path_no_slope = base_path;
  auto path_with_slope = base_path;
  smoother::smooth(map, cfg_no_slope, path_no_slope);
  smoother::smooth(map, cfg_with_slope, path_with_slope);

  EXPECT_LT(slope_energy(path_with_slope), slope_energy(path_no_slope));
}
