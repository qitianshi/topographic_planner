#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_ros/grid_map_ros.hpp>

#include "topographic_planner/pathfinder.hpp"
#include "topographic_planner/smoother.hpp"

namespace {

void print_usage() {
  std::cerr << "Usage: verify_grid_map_bag <bag_dir> <topic> "
               "[--elev-layer NAME] [--trav-layer NAME] "
               "[--query X Y]... [--plan SX SY GX GY]\n";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    print_usage();
    return 2;
  }

  const std::string bag_dir = argv[1];
  const std::string topic = argv[2];
  std::string elev_layer = "elevation";
  std::string trav_layer = "traversability";
  std::vector<std::pair<double, double>> queries;
  bool run_plan = false;
  double sx = 0.0, sy = 0.0, gx = 0.0, gy = 0.0;

  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--elev-layer" && i + 1 < argc) {
      elev_layer = argv[++i];
    } else if (arg == "--trav-layer" && i + 1 < argc) {
      trav_layer = argv[++i];
    } else if (arg == "--query" && i + 2 < argc) {
      const double x = std::stod(argv[++i]);
      const double y = std::stod(argv[++i]);
      queries.emplace_back(x, y);
    } else if (arg == "--plan" && i + 4 < argc) {
      run_plan = true;
      sx = std::stod(argv[++i]);
      sy = std::stod(argv[++i]);
      gx = std::stod(argv[++i]);
      gy = std::stod(argv[++i]);
    } else {
      std::cerr << "Unknown or incomplete argument: " << arg << "\n";
      print_usage();
      return 2;
    }
  }

  grid_map::GridMap map;
  if (!grid_map::GridMapRosConverter::loadFromBag(bag_dir, topic, map)) {
    std::cerr << "Failed to load GridMap from bag '" << bag_dir
              << "' on topic '" << topic << "'\n";
    return 1;
  }

  if (!map.exists(elev_layer) || !map.exists(trav_layer)) {
    std::cerr << "Loaded GridMap is missing required layer '" << elev_layer
              << "' or '" << trav_layer << "'\n";
    return 1;
  }

  std::cout << "FRAME=" << map.getFrameId() << "\n";
  std::cout << "ROWS=" << map.getSize()(0) << "\n";
  std::cout << "COLS=" << map.getSize()(1) << "\n";
  std::cout << "RESOLUTION=" << map.getResolution() << "\n";
  std::cout << "CENTER_X=" << map.getPosition().x() << "\n";
  std::cout << "CENTER_Y=" << map.getPosition().y() << "\n";
  std::cout << "BASIC_LAYERS=" << map.getBasicLayers().size() << "\n";

  for (size_t q = 0; q < queries.size(); ++q) {
    const grid_map::Position pos(queries[q].first, queries[q].second);
    grid_map::Index idx;
    if (!map.getIndex(pos, idx)) {
      std::cout << "QUERY_" << q << "=OOB\n";
      continue;
    }
    const bool valid = map.isValid(idx);
    const float elev = map.at(elev_layer, idx);
    const float trav = map.at(trav_layer, idx);
    std::cout << "QUERY_" << q << "=" << (valid ? 1 : 0) << "," << elev << ","
              << trav << "\n";
  }

  if (run_plan) {
    pathfinder::Pathfinder pf;
    pathfinder::Config cfg;
    cfg.weights = {1.34f, 1.26f, 0.00706f, 3.5f, 0.577f};
    cfg.elev_layer = elev_layer;
    cfg.trav_layer = trav_layer;

    pathfinder::Path path;
    const auto res =
        pf.search(map, cfg, grid_map::Position(sx, sy),
                  grid_map::Position(gx, gy), path);
    std::cout << "PLAN_RESULT=" << static_cast<int>(res) << "\n";
    if (res != pathfinder::Result::FoundPath) {
      std::cerr << "Pathfinder failed with result code "
                << static_cast<int>(res) << "\n";
      return 1;
    }

    smoother::Config scfg;
    scfg.elev_layer = elev_layer;
    scfg.trav_layer = trav_layer;
    smoother::smooth(map, scfg, path);

    for (const auto& pt : path) {
      grid_map::Index idx;
      if (!map.getIndex(pt, idx) || !map.isValid(idx) ||
          map.at(trav_layer, idx) >= pathfinder::lethal_trav) {
        std::cerr << "Smoothed waypoint violated safety at (" << pt.x() << ", "
                  << pt.y() << ")\n";
        return 1;
      }
    }
    std::cout << "PLAN_WAYPOINTS=" << path.size() << "\n";
  }

  return 0;
}
