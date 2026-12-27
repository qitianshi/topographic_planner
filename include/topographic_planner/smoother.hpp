#pragma once

#include <cstdint>
#include <string>

#include <grid_map_core/grid_map_core.hpp>

#include "topographic_planner/pathfinder.hpp"

namespace smoother {

/** Configuration parameters for 2.5D guarded gradient-descent path smoothing */
struct Config {
  float w_data = 0.2f;    ///< Anchor weight toward original A* waypoints
  float w_smooth = 0.3f;  ///< 1st-order Laplacian smoothness weight
  float w_trav = 0.1f;    ///< Weight for normalized traversability gradient
  float w_slope = 0.05f;  ///< Weight for along-path elevation slope gradient
  uint32_t max_iterations = 50;  ///< Hard cap on relaxation iterations
  float tolerance = 1e-4f;       ///< Early-stop max waypoint displacement (m)
  float max_step_ratio = 0.5f;   ///< Max per-iter shift as fraction of map res
  float max_trav_increase = 50.0f;  ///< Max trav increase over original A* cell
  float max_grad = 0.577f;  ///< Hard along-path slope cutoff (tan theta)
  std::string elev_layer = "elevation";
  std::string trav_layer = "traversability";
};

/**
 * @brief Smooths a 2.5D path in place using guarded gradient descent.
 *
 * Pins the start and goal waypoints and iteratively relaxes interior waypoints
 * under data-fidelity, Laplacian smoothness, traversability-gradient, and
 * along-path slope-gradient terms while enforcing lethal-traversability,
 * traversability-budget, and maximum-slope constraints.
 *
 * @param map Grid map containing elevation and traversability layers.
 * @param config Smoother configuration and safety limits.
 * @param path Input/output path modified in place.
 */
void smooth(const grid_map::GridMap& map, const Config& config,
            pathfinder::Path& path);

}  // namespace smoother
