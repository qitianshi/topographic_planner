#include <cmath>
#include <limits>
#include <string>

#include <grid_map_core/grid_map_core.hpp>
#include <gtest/gtest.h>

#include "topographic_planner/pathfinder.hpp"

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

pathfinder::Config make_admissible_config(float max_grad = 0.577f) {
  pathfinder::Config cfg;
  cfg.weights.xy_dist = 1.0f;
  cfg.weights.grad = 0.0f;
  cfg.weights.trav = 0.0f;
  cfg.weights.heuristic = 1.0f;
  cfg.weights.max_grad = max_grad;
  cfg.elev_layer = kElevLayer;
  cfg.trav_layer = kTravLayer;
  return cfg;
}

double compute_path_length(const pathfinder::Path& path) {
  double total = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    total += (path[i] - path[i - 1]).norm();
  }
  return total;
}

void expect_valid_8connected_path(const grid_map::GridMap& map,
                                  const pathfinder::Config& cfg,
                                  const pathfinder::Path& path,
                                  const grid_map::Position& start,
                                  const grid_map::Position& goal) {
  ASSERT_FALSE(path.empty());
  const double res = map.getResolution();
  const double max_step = std::sqrt(2.0) * res + 1e-4;

  grid_map::Index start_idx, goal_idx;
  ASSERT_TRUE(map.getIndex(start, start_idx));
  ASSERT_TRUE(map.getIndex(goal, goal_idx));
  grid_map::Position start_center, goal_center;
  map.getPosition(start_idx, start_center);
  map.getPosition(goal_idx, goal_center);

  EXPECT_NEAR((path.front() - start_center).norm(), 0.0, 1e-5);
  EXPECT_NEAR((path.back() - goal_center).norm(), 0.0, 1e-5);

  for (size_t i = 0; i < path.size(); ++i) {
    grid_map::Index idx;
    ASSERT_TRUE(map.getIndex(path[i], idx)) << "Waypoint " << i << " OOB";
    ASSERT_TRUE(map.isValid(idx)) << "Waypoint " << i << " invalid/NaN";
    EXPECT_LT(map.at(cfg.trav_layer, idx), pathfinder::lethal_trav)
        << "Waypoint " << i << " entered lethal/inscribed cell";
    EXPECT_TRUE(std::isfinite(map.at(cfg.elev_layer, idx)));

    if (i > 0) {
      const double step = (path[i] - path[i - 1]).norm();
      EXPECT_GT(step, 0.5 * res);
      EXPECT_LE(step, max_step);

      grid_map::Index prev_idx;
      ASSERT_TRUE(map.getIndex(path[i - 1], prev_idx));
      const float dz = std::abs(map.at(cfg.elev_layer, idx) -
                                map.at(cfg.elev_layer, prev_idx));
      EXPECT_LT(dz / step, cfg.weights.max_grad + 1e-5)
          << "Step " << (i - 1) << "->" << i << " exceeded max_grad";
    }
  }
}

}  // namespace

/**
 * Tests admissible A* optimality on unobstructed flat terrain.
 * Expects FoundPath with total length equal to the exact 8-connected octile
 * distance between the start and goal cell centers.
 */
TEST(PathfinderTest, FlatPlaneShortestOctilePath) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  auto cfg = make_admissible_config();
  pathfinder::Pathfinder pf;
  pathfinder::Path path;

  const grid_map::Position start(-1.5, -1.0);
  const grid_map::Position goal(1.5, 0.5);
  EXPECT_EQ(pf.search(map, cfg, start, goal, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, start, goal);

  grid_map::Index s_idx, g_idx;
  ASSERT_TRUE(map.getIndex(start, s_idx));
  ASSERT_TRUE(map.getIndex(goal, g_idx));
  const double dx = std::abs(s_idx(0) - g_idx(0)) * map.getResolution();
  const double dy = std::abs(s_idx(1) - g_idx(1)) * map.getResolution();
  const double expected_octile =
      std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy);

  EXPECT_NEAR(compute_path_length(path), expected_octile, 1e-3);
}

/**
 * Tests the degenerate case where start and goal fall inside the same grid cell.
 * Expects FoundPath with a single-waypoint path rather than failing or looping.
 */
TEST(PathfinderTest, StartEqualsGoalCell) {
  auto map = make_flat_map(2.0, 2.0, 0.1);
  auto cfg = make_admissible_config();
  pathfinder::Pathfinder pf;
  pathfinder::Path path;

  const grid_map::Position start(0.02, 0.02);
  const grid_map::Position goal(0.04, 0.04);
  EXPECT_EQ(pf.search(map, cfg, start, goal, path),
            pathfinder::Result::FoundPath);
  ASSERT_EQ(path.size(), 1u);
}

/**
 * Tests obstacle avoidance around a partial lethal (254) barrier wall.
 * Expects FoundPath that routes through the open gap without entering any cell
 * with traversability >= lethal_trav.
 */
TEST(PathfinderTest, AvoidsLethalObstacleWall) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  auto cfg = make_admissible_config();

  // Place a lethal barrier across x = 0 for y in [-1.8, 1.0], leaving a gap at y > 1.0
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (std::abs(pos.x()) <= 0.15 && pos.y() <= 1.0) {
      map.at(kTravLayer, *it) = 254.0f;
    }
  }

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  const grid_map::Position start(-1.0, 0.0);
  const grid_map::Position goal(1.0, 0.0);

  EXPECT_EQ(pf.search(map, cfg, start, goal, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, start, goal);

  bool passed_through_gap = false;
  for (const auto& pt : path) {
    if (pt.y() > 1.0) passed_through_gap = true;
  }
  EXPECT_TRUE(passed_through_gap);
}

/**
 * Tests the Nav2 costmap_2d inscribed-obstacle threshold boundary (253 vs 252).
 * Expects a full-width wall of cost 253 to return NoPath, and lowering the same
 * wall to 252 to return a valid FoundPath crossing it.
 */
TEST(PathfinderTest, InscribedCost253BlocksWhile252Passes) {
  auto map = make_flat_map(2.0, 2.0, 0.1);
  auto cfg = make_admissible_config();

  // Full vertical wall at x = 0 with cost 253 (INSCRIBED_INFLATED_OBSTACLE)
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (std::abs(pos.x()) <= 0.15) {
      map.at(kTravLayer, *it) = 253.0f;
    }
  }

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  EXPECT_EQ(pf.search(map, cfg, {-0.6, 0.0}, {0.6, 0.0}, path),
            pathfinder::Result::NoPath);

  // Lowering the wall to 252 must make it passable
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (std::abs(pos.x()) <= 0.15) {
      map.at(kTravLayer, *it) = 252.0f;
    }
  }
  EXPECT_EQ(pf.search(map, cfg, {-0.6, 0.0}, {0.6, 0.0}, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, {-0.6, 0.0}, {0.6, 0.0});
}

/**
 * Tests routing around an unobserved NaN cutout in the middle of the map.
 * Expects FoundPath with every waypoint finite and valid.
 */
TEST(PathfinderTest, AvoidsNanHole) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  auto cfg = make_admissible_config();

  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (std::abs(pos.x()) <= 0.4 && std::abs(pos.y()) <= 0.4) {
      map.at(kElevLayer, *it) = std::numeric_limits<float>::quiet_NaN();
      map.at(kTravLayer, *it) = std::numeric_limits<float>::quiet_NaN();
    }
  }

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  EXPECT_EQ(pf.search(map, cfg, {-1.2, 0.0}, {1.2, 0.0}, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, {-1.2, 0.0}, {1.2, 0.0});
}

/**
 * Tests that max_gradient blocks steep elevation steps symmetrically (both
 * uphill and downhill), while a uniform ramp below max_gradient succeeds in
 * both directions.
 */
TEST(PathfinderTest, EnforcesMaxGradientSymmetricallyUphillAndDownhill) {
  auto map = make_flat_map(3.0, 3.0, 0.1);
  auto cfg = make_admissible_config(/*max_grad=*/0.5f);

  // Step cliff across x = 0: height jump of 0.5m over 0.1m (gradient = 5.0 >> 0.5)
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    map.at(kElevLayer, *it) = (pos.x() >= 0.0) ? 0.5f : 0.0f;
  }

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  // Both uphill and downhill across the cliff must fail
  EXPECT_EQ(pf.search(map, cfg, {-1.0, 0.0}, {1.0, 0.0}, path),
            pathfinder::Result::NoPath);
  EXPECT_EQ(pf.search(map, cfg, {1.0, 0.0}, {-1.0, 0.0}, path),
            pathfinder::Result::NoPath);

  // Replace cliff with a gentle ramp of gradient 0.3 < 0.5 -> both directions pass
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    map.at(kElevLayer, *it) = static_cast<float>(0.3 * pos.x());
  }
  EXPECT_EQ(pf.search(map, cfg, {-1.0, 0.0}, {1.0, 0.0}, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, {-1.0, 0.0}, {1.0, 0.0});

  EXPECT_EQ(pf.search(map, cfg, {1.0, 0.0}, {-1.0, 0.0}, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, {1.0, 0.0}, {-1.0, 0.0});
}

/**
 * Tests the gradient weight term (weight_grad) when offered two equal-length
 * corridors: one flat (y > 0) and one climbing a passable ridge (y < 0).
 * Expects the planner to choose the flatter corridor (mean_y > 0).
 */
TEST(PathfinderTest, PrefersGentlerSlopeOverSteeperRoute) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  auto cfg = make_admissible_config(/*max_grad=*/1.0f);
  cfg.weights.grad = 5.0f;

  // Put a steep (but passable) ridge on y < 0, flat ground on y > 0, separated by
  // a central divider except near start/goal x ends.
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (std::abs(pos.x()) < 1.2 && std::abs(pos.y()) < 0.15) {
      map.at(kTravLayer, *it) = 254.0f;
    } else if (pos.y() < 0.0) {
      // Triangular ridge peaking at x=0 with slope 0.5
      double height = std::max(0.0, 0.5 * (1.2 - std::abs(pos.x())));
      map.at(kElevLayer, *it) = static_cast<float>(height);
    }
  }

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  EXPECT_EQ(pf.search(map, cfg, {-1.5, 0.0}, {1.5, 0.0}, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, {-1.5, 0.0}, {1.5, 0.0});

  // Path should take the flat y > 0 corridor rather than climbing the ridge
  double mean_y = 0.0;
  for (const auto& pt : path) mean_y += pt.y();
  mean_y /= static_cast<double>(path.size());
  EXPECT_GT(mean_y, 0.0);
}

/**
 * Tests the traversability weight term (weight_trav) when offered two
 * equal-length corridors: one smooth (trav=0, y > 0) and one rough (trav=180,
 * y < 0). Expects the planner to choose the smoother corridor (mean_y > 0).
 */
TEST(PathfinderTest, PrefersSmootherCorridorOverRoughTerrain) {
  auto map = make_flat_map(4.0, 4.0, 0.1);
  auto cfg = make_admissible_config();
  cfg.weights.trav = 0.05f;

  // Central divider forcing choice between rough (y < 0, trav=180) and smooth (y > 0, trav=0)
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    if (std::abs(pos.x()) < 1.2 && std::abs(pos.y()) < 0.15) {
      map.at(kTravLayer, *it) = 254.0f;
    } else if (pos.y() < 0.0) {
      map.at(kTravLayer, *it) = 180.0f;
    }
  }

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  EXPECT_EQ(pf.search(map, cfg, {-1.5, 0.0}, {1.5, 0.0}, path),
            pathfinder::Result::FoundPath);
  expect_valid_8connected_path(map, cfg, path, {-1.5, 0.0}, {1.5, 0.0});

  double mean_y = 0.0;
  for (const auto& pt : path) mean_y += pt.y();
  mean_y /= static_cast<double>(path.size());
  EXPECT_GT(mean_y, 0.0);
}

/**
 * Tests out-of-bounds start and goal positions.
 * Expects StartOutsideMap when start is outside the grid and GoalOutsideMap
 * when goal is outside.
 */
TEST(PathfinderTest, StartAndGoalOutsideMap) {
  auto map = make_flat_map(2.0, 2.0, 0.1);
  auto cfg = make_admissible_config();
  pathfinder::Pathfinder pf;
  pathfinder::Path path;

  EXPECT_EQ(pf.search(map, cfg, {5.0, 0.0}, {0.0, 0.0}, path),
            pathfinder::Result::StartOutsideMap);
  EXPECT_EQ(pf.search(map, cfg, {0.0, 0.0}, {-5.0, 0.0}, path),
            pathfinder::Result::GoalOutsideMap);
}

/**
 * Tests invalid start cells: inscribed/lethal traversability (253), NaN
 * traversability, and NaN elevation with finite traversability.
 * Expects StartOccupied in all three cases.
 */
TEST(PathfinderTest, StartOccupiedByLethalOrNan) {
  auto cfg = make_admissible_config();
  pathfinder::Pathfinder pf;
  pathfinder::Path path;

  {
    auto map = make_flat_map(2.0, 2.0, 0.1);
    map.atPosition(kTravLayer, {0.0, 0.0}) = 253.0f;
    EXPECT_EQ(pf.search(map, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
              pathfinder::Result::StartOccupied);
  }
  {
    auto map = make_flat_map(2.0, 2.0, 0.1);
    map.atPosition(kTravLayer, {0.0, 0.0}) =
        std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(pf.search(map, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
              pathfinder::Result::StartOccupied);
  }
  {
    auto map = make_flat_map(2.0, 2.0, 0.1);
    map.atPosition(kElevLayer, {0.0, 0.0}) =
        std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(pf.search(map, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
              pathfinder::Result::StartOccupied);
  }
}

/**
 * Tests invalid goal cells: lethal traversability (254), NaN traversability,
 * and NaN elevation with finite traversability.
 * Expects GoalOccupied in all three cases.
 */
TEST(PathfinderTest, GoalOccupiedByLethalOrNan) {
  auto cfg = make_admissible_config();
  pathfinder::Pathfinder pf;
  pathfinder::Path path;

  {
    auto map = make_flat_map(2.0, 2.0, 0.1);
    map.atPosition(kTravLayer, {0.5, 0.5}) = 254.0f;
    EXPECT_EQ(pf.search(map, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
              pathfinder::Result::GoalOccupied);
  }
  {
    auto map = make_flat_map(2.0, 2.0, 0.1);
    map.atPosition(kTravLayer, {0.5, 0.5}) =
        std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(pf.search(map, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
              pathfinder::Result::GoalOccupied);
  }
  {
    auto map = make_flat_map(2.0, 2.0, 0.1);
    map.atPosition(kElevLayer, {0.5, 0.5}) =
        std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(pf.search(map, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
              pathfinder::Result::GoalOccupied);
  }
}

/**
 * Tests an unreachable goal completely enclosed inside a lethal obstacle ring.
 * Expects NoPath once the reachable frontier is exhausted.
 */
TEST(PathfinderTest, NoPathWhenGoalWalledOff) {
  auto map = make_flat_map(3.0, 3.0, 0.1);
  auto cfg = make_admissible_config();

  // Enclose (0.8, 0.0) in a lethal ring
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    map.getPosition(*it, pos);
    const double d = (pos - grid_map::Position(0.8, 0.0)).norm();
    if (d >= 0.25 && d <= 0.45) {
      map.at(kTravLayer, *it) = 254.0f;
    }
  }

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  EXPECT_EQ(pf.search(map, cfg, {-0.8, 0.0}, {0.8, 0.0}, path),
            pathfinder::Result::NoPath);
}

/**
 * Tests searching on a GridMap missing either the elevation or traversability
 * layer. Expects MissingLayer cleanly without throwing an exception.
 */
TEST(PathfinderTest, MissingLayerReturnsMissingLayer) {
  auto cfg = make_admissible_config();
  pathfinder::Pathfinder pf;
  pathfinder::Path path;

  grid_map::GridMap map_no_trav({kElevLayer});
  map_no_trav.setGeometry(grid_map::Length(2.0, 2.0), 0.1);
  EXPECT_EQ(pf.search(map_no_trav, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
            pathfinder::Result::MissingLayer);

  grid_map::GridMap map_no_elev({kTravLayer});
  map_no_elev.setGeometry(grid_map::Length(2.0, 2.0), 0.1);
  EXPECT_EQ(pf.search(map_no_elev, cfg, {0.0, 0.0}, {0.5, 0.5}, path),
            pathfinder::Result::MissingLayer);
}

/**
 * Tests mid-search cancellation when abort_check_callback returns true.
 * Expects the search to terminate early and return Cancelled.
 */
TEST(PathfinderTest, RespectsAbortCallback) {
  auto map = make_flat_map(10.0, 10.0, 0.1);
  auto cfg = make_admissible_config();
  cfg.weights.heuristic = 0.0f;  // Dijkstra expands enough nodes to trigger abort check
  cfg.abort_check_callback = []() { return true; };

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  EXPECT_EQ(pf.search(map, cfg, {-4.5, -4.5}, {4.5, 4.5}, path),
            pathfinder::Result::Cancelled);
}

/**
 * Tests the search-tree visualization callback.
 * Expects at least one edge emitted during expansion and every edge to have
 * strictly positive length (no degenerate start->start self-edge).
 */
TEST(PathfinderTest, VisualizationCallbackEmitsNonDegenerateEdges) {
  auto map = make_flat_map(2.0, 2.0, 0.1);
  auto cfg = make_admissible_config();

  int edge_count = 0;
  cfg.visualization_callback = [&](const grid_map::Position& p1,
                                   const grid_map::Position& p2, int) {
    EXPECT_GT((p1 - p2).norm(), 1e-6) << "Emitted zero-length self-edge";
    ++edge_count;
  };

  pathfinder::Pathfinder pf;
  pathfinder::Path path;
  EXPECT_EQ(pf.search(map, cfg, {-0.5, 0.0}, {0.5, 0.0}, path),
            pathfinder::Result::FoundPath);
  EXPECT_GT(edge_count, 0);
}

/**
 * Tests reusing a single Pathfinder instance across sequential maps of
 * growing and shrinking dimensions. Expects all searches to return valid paths
 * without stale buffer state or crashes.
 */
TEST(PathfinderTest, ReusesSolverAcrossChangingMapSizes) {
  auto cfg = make_admissible_config();
  pathfinder::Pathfinder pf;
  pathfinder::Path path;

  for (const auto& dims : {std::pair{2.0, 2.0}, std::pair{5.0, 3.0},
                           std::pair{1.5, 1.5}}) {
    auto map = make_flat_map(dims.first, dims.second, 0.1);
    const grid_map::Position start(-0.4, -0.4);
    const grid_map::Position goal(0.4, 0.4);
    EXPECT_EQ(pf.search(map, cfg, start, goal, path),
              pathfinder::Result::FoundPath);
    expect_valid_8connected_path(map, cfg, path, start, goal);
  }
}
