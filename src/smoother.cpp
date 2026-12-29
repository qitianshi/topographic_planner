#include "topographic_planner/smoother.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace {

// Nav2 costmap_2d ceiling (NO_INFORMATION = 255); used to normalize gradients
// and push waypoints away from OOB/NaN borders.
constexpr float max_trav_cost = 255.0f;
// Minimum allowed distance (m) between adjacent waypoints to prevent division
// by zero in slope calculations when waypoints cluster.
constexpr double min_segment_dist = 1e-4;
// Distance floor (as a fraction of map resolution) used in compute_slope_grad
// to prevent 1/d^2 blow-up when adjacent waypoints move close together.
constexpr double slope_grad_min_dist_ratio = 0.25;
// Quarter-cell ray sampling spacing (fraction of resolution) and minimum step
// count (at least 1 interior midpoint) so segments cannot skip over thin
// 1-cell obstacles or narrow steep ridges.
constexpr double ray_step_ratio = 0.25;
constexpr int min_ray_steps = 2;
// Line-search step multipliers tried in order when a full step is infeasible.
constexpr std::array<float, 3> backtrack_alphas = {1.0f, 0.5f, 0.25f};

/** Samples nearest-cell traversability value; returns false if OOB or NaN */
bool sample_trav(const grid_map::GridMap& map, const grid_map::Matrix& trav_mat,
                 const grid_map::Position& pos, float& trav_out) {
  grid_map::Index idx;
  if (!map.getIndex(pos, idx)) return false;

  const float val = trav_mat(idx(0), idx(1));
  if (!std::isfinite(val)) return false;

  trav_out = val;
  return true;
}

/** Samples bilinearly interpolated elevation with border fallback */
bool sample_elev(const grid_map::GridMap& map, const grid_map::Matrix& elev_mat,
                 double res, const grid_map::Position& pos, float& elev_out) {
  grid_map::Index idx;
  if (!map.getIndex(pos, idx)) return false;

  const float z00 = elev_mat(idx(0), idx(1));
  if (!std::isfinite(z00)) return false;

  grid_map::Position center;
  map.getPosition(idx, center);

  const double dx = pos.x() - center.x();
  const double dy = pos.y() - center.y();
  const double sx = (dx >= 0.0) ? res : -res;
  const double sy = (dy >= 0.0) ? res : -res;
  const double tx = std::clamp(std::abs(dx) / res, 0.0, 1.0);
  const double ty = std::clamp(std::abs(dy) / res, 0.0, 1.0);

  auto try_cell = [&](const grid_map::Position& q, float& z_out) {
    grid_map::Index q_idx;
    if (!map.getIndex(q, q_idx)) return false;
    const float z = elev_mat(q_idx(0), q_idx(1));
    if (!std::isfinite(z)) return false;
    z_out = z;
    return true;
  };

  float z10 = 0.0f;
  float z01 = 0.0f;
  float z11 = 0.0f;
  if (try_cell(grid_map::Position(center.x() + sx, center.y()), z10) &&
      try_cell(grid_map::Position(center.x(), center.y() + sy), z01) &&
      try_cell(grid_map::Position(center.x() + sx, center.y() + sy), z11)) {
    const double interp = (1.0 - tx) * (1.0 - ty) * z00 +
                          tx * (1.0 - ty) * z10 + (1.0 - tx) * ty * z01 +
                          tx * ty * z11;
    elev_out = static_cast<float>(interp);
  } else {
    elev_out = z00;
  }
  return true;
}

/**
 * @brief Computes centered finite-difference gradient of normalized trav.
 *
 * Out-of-bounds or NaN neighbors are treated as max_trav_cost (255) so the
 * negative gradient naturally pushes waypoints away from boundaries/unknowns.
 */
grid_map::Position compute_trav_grad(const grid_map::GridMap& map,
                                     const grid_map::Matrix& trav_mat,
                                     double res,
                                     const grid_map::Position& pos) {
  grid_map::Index idx;
  if (!map.getIndex(pos, idx)) return grid_map::Position::Zero();

  grid_map::Position center;
  map.getPosition(idx, center);

  auto trav_or_max = [&](const grid_map::Position& q) {
    float val = max_trav_cost;
    sample_trav(map, trav_mat, q, val);
    return val;
  };

  const float t_px = trav_or_max(center + grid_map::Position(res, 0.0));
  const float t_nx = trav_or_max(center - grid_map::Position(res, 0.0));
  const float t_py = trav_or_max(center + grid_map::Position(0.0, res));
  const float t_ny = trav_or_max(center - grid_map::Position(0.0, res));

  const double scale = 1.0 / (2.0 * res * max_trav_cost);
  return grid_map::Position((t_px - t_nx) * scale, (t_py - t_ny) * scale);
}

/** Computes centered (with one-sided fallback) elevation gradient */
grid_map::Position compute_elev_grad(const grid_map::GridMap& map,
                                     const grid_map::Matrix& elev_mat,
                                     double res,
                                     const grid_map::Position& pos) {
  grid_map::Index idx;
  if (!map.getIndex(pos, idx)) return grid_map::Position::Zero();

  const float z_c = elev_mat(idx(0), idx(1));
  if (!std::isfinite(z_c)) return grid_map::Position::Zero();

  grid_map::Position center;
  map.getPosition(idx, center);

  auto try_cell = [&](const grid_map::Position& q, float& z_out) {
    grid_map::Index q_idx;
    if (!map.getIndex(q, q_idx)) return false;
    const float z = elev_mat(q_idx(0), q_idx(1));
    if (!std::isfinite(z)) return false;
    z_out = z;
    return true;
  };

  auto axis_deriv = [&](const grid_map::Position& offset) {
    float z_p = 0.0f;
    float z_n = 0.0f;
    const bool has_p = try_cell(center + offset, z_p);
    const bool has_n = try_cell(center - offset, z_n);
    if (has_p && has_n) return static_cast<double>(z_p - z_n) / (2.0 * res);
    if (has_p) return static_cast<double>(z_p - z_c) / res;
    if (has_n) return static_cast<double>(z_c - z_n) / res;
    return 0.0;
  };

  return grid_map::Position(axis_deriv(grid_map::Position(res, 0.0)),
                            axis_deriv(grid_map::Position(0.0, res)));
}

/**
 * @brief Computes gradient of 0.5 * (s_prev^2 + s_next^2) wrt p_curr.
 *
 * Units are 1/m (matching normalized trav gradient), so multiplying by
 * (w_slope * res^2) yields a displacement in meters.
 */
grid_map::Position compute_slope_grad(const grid_map::GridMap& map,
                                      const grid_map::Matrix& elev_mat,
                                      double res,
                                      const grid_map::Position& p_prev,
                                      const grid_map::Position& p_curr,
                                      const grid_map::Position& p_next) {
  float z_prev = 0.0f;
  float z_curr = 0.0f;
  float z_next = 0.0f;
  if (!sample_elev(map, elev_mat, res, p_prev, z_prev) ||
      !sample_elev(map, elev_mat, res, p_curr, z_curr) ||
      !sample_elev(map, elev_mat, res, p_next, z_next)) {
    return grid_map::Position::Zero();
  }

  const grid_map::Position grad_z =
      compute_elev_grad(map, elev_mat, res, p_curr);

  const double min_d = slope_grad_min_dist_ratio * res;
  const grid_map::Position v1 = p_curr - p_prev;
  const double d1 = std::max(v1.norm(), min_d);
  const double s1 = static_cast<double>(z_curr - z_prev) / d1;

  const grid_map::Position v2 = p_next - p_curr;
  const double d2 = std::max(v2.norm(), min_d);
  const double s2 = static_cast<double>(z_next - z_curr) / d2;

  return ((s1 / d1) - (s2 / d2)) * grad_z - ((s1 * s1) / (d1 * d1)) * v1 +
         ((s2 * s2) / (d2 * d2)) * v2;
}

/** Checks intermediate points along a segment for lethal, NaN, and slope safety */
bool is_segment_clear(const grid_map::GridMap& map,
                      const grid_map::Matrix& trav_mat,
                      const grid_map::Matrix& elev_mat, double res,
                      float max_grad, const grid_map::Position& a, float z_a,
                      const grid_map::Position& b, float z_b) {
  const double dist = (b - a).norm();
  if (dist < min_segment_dist) return true;

  const int num_steps = std::max(
      min_ray_steps,
      static_cast<int>(std::ceil(dist / (ray_step_ratio * res))));
  const double step_dist = dist / static_cast<double>(num_steps);

  float prev_z = z_a;
  for (int k = 1; k <= num_steps; ++k) {
    float cur_z = z_b;
    if (k < num_steps) {
      const double t = static_cast<double>(k) / num_steps;
      const grid_map::Position sample = a + t * (b - a);

      grid_map::Index idx;
      if (!map.getIndex(sample, idx)) return false;

      const float trav = trav_mat(idx(0), idx(1));
      const float elev = elev_mat(idx(0), idx(1));
      if (!std::isfinite(trav) || !std::isfinite(elev)) return false;
      if (trav >= pathfinder::lethal_trav) return false;
      if (!sample_elev(map, elev_mat, res, sample, cur_z)) return false;
    }

    if (std::abs(cur_z - prev_z) / step_dist >= max_grad) return false;
    prev_z = cur_z;
  }
  return true;
}

/** Validates candidate waypoint against lethal, budget, slope, & ray checks */
bool is_feasible(const grid_map::GridMap& map, const grid_map::Matrix& trav_mat,
                 const grid_map::Matrix& elev_mat, double res,
                 const smoother::Config& config, float orig_trav,
                 const grid_map::Position& p_prev,
                 const grid_map::Position& cand,
                 const grid_map::Position& p_next) {
  float cand_trav = 0.0f;
  if (!sample_trav(map, trav_mat, cand, cand_trav)) return false;
  if (cand_trav >= pathfinder::lethal_trav) return false;
  if (cand_trav > orig_trav + config.max_trav_increase) return false;

  const double d1 = (cand - p_prev).norm();
  const double d2 = (p_next - cand).norm();
  if (d1 < min_segment_dist || d2 < min_segment_dist) return false;

  float z_prev = 0.0f;
  float z_cand = 0.0f;
  float z_next = 0.0f;
  if (!sample_elev(map, elev_mat, res, p_prev, z_prev) ||
      !sample_elev(map, elev_mat, res, cand, z_cand) ||
      !sample_elev(map, elev_mat, res, p_next, z_next)) {
    return false;
  }

  if (std::abs(z_cand - z_prev) / d1 >= config.max_grad) return false;
  if (std::abs(z_next - z_cand) / d2 >= config.max_grad) return false;

  if (!is_segment_clear(map, trav_mat, elev_mat, res, config.max_grad, p_prev,
                        z_prev, cand, z_cand) ||
      !is_segment_clear(map, trav_mat, elev_mat, res, config.max_grad, cand,
                        z_cand, p_next, z_next)) {
    return false;
  }

  return true;
}

}  // namespace

namespace smoother {

void smooth(const grid_map::GridMap& map, const Config& config,
            pathfinder::Path& path) {
  if (path.size() < 3 || config.max_iterations == 0) return;
  if (!map.exists(config.trav_layer) || !map.exists(config.elev_layer)) return;

  const grid_map::Matrix& trav_mat = map.get(config.trav_layer);
  const grid_map::Matrix& elev_mat = map.get(config.elev_layer);
  const double res = map.getResolution();
  const double res_sq = res * res;
  const double max_step = config.max_step_ratio * res;

  const pathfinder::Path orig = path;
  std::vector<float> orig_trav(path.size(), pathfinder::lethal_trav);
  for (size_t i = 1; i + 1 < path.size(); ++i) {
    sample_trav(map, trav_mat, orig[i], orig_trav[i]);
  }

  for (uint32_t iter = 0; iter < config.max_iterations; ++iter) {
    double max_change = 0.0;

    for (size_t i = 1; i + 1 < path.size(); ++i) {
      const grid_map::Position& p_prev = path[i - 1];
      const grid_map::Position& p_curr = path[i];
      const grid_map::Position& p_next = path[i + 1];

      // 1. Data-anchor + 1st-order Laplacian smoothness step (meters)
      grid_map::Position delta =
          config.w_data * (orig[i] - p_curr) +
          config.w_smooth * (p_prev + p_next - 2.0 * p_curr);

      // 2. Traversability gradient step
      if (config.w_trav > 0.0f) {
        delta -= (config.w_trav * res_sq) *
                 compute_trav_grad(map, trav_mat, res, p_curr);
      }

      // 3. Along-path slope gradient step
      if (config.w_slope > 0.0f) {
        delta -= (config.w_slope * res_sq) *
                 compute_slope_grad(map, elev_mat, res, p_prev, p_curr, p_next);
      }

      // Clamp step length to avoid skipping thin obstacles/cliffs
      double norm = delta.norm();
      if (!std::isfinite(norm) || norm == 0.0) continue;
      if (norm > max_step) {
        delta *= (max_step / norm);
        norm = max_step;
      }

      // Projected descent with backtracking
      for (float alpha : backtrack_alphas) {
        const grid_map::Position cand = p_curr + alpha * delta;
        if (is_feasible(map, trav_mat, elev_mat, res, config, orig_trav[i],
                        p_prev, cand, p_next)) {
          path[i] = cand;
          max_change = std::max(max_change, alpha * norm);
          break;
        }
      }
    }

    if (max_change < config.tolerance) break;
  }
}

}  // namespace smoother
