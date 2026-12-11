// vbm_probe: run the repository's VBM solver (src/solver.cpp, unmodified) on a
// given occupancy grid and dump the full-precision distance field.
// Used by docker/experiments.py (replication only, not part of upstream).
//
// usage: vbm_probe <grid.txt | empty:W:H> <sx> <sy> <repeats> <out.bin|-> [expandInObstacles=0]
//   grid.txt: "W H" then H rows of W chars ('1' free, '0' blocked), row 0 = y 0
//   (sx, sy): start cell (column, row) in the same coordinates
//   out.bin:  W*H float64, row-major (y*W + x); inf for unreached cells
// Prints one JSON line with timings (ms, median over repeats after one warm-up).
#include <array>
#include <cstdint>
#include <memory>
#include <queue>
#include <vector>
#include "flat_hash_map/flat_hash_map.hpp"
#include "environment/environment.hpp"
#include "solver/visibility_cache.hpp"
#define private public  // read Solver::gScore_ without editing upstream headers
#include "solver/solver.hpp"
#undef private

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char **argv) {
  if (argc < 6) {
    std::cerr << "usage: vbm_probe <grid.txt|empty:W:H> sx sy repeats out.bin [expand]\n";
    return 2;
  }
  std::string src = argv[1];
  int W, H;
  std::vector<char> grid;
  if (src.rfind("empty:", 0) == 0) {
    auto p = src.find(':', 6);
    W = std::stoi(src.substr(6, p - 6));
    H = std::stoi(src.substr(p + 1));
    grid.assign((size_t)W * H, '1');
  } else {
    std::ifstream in(src);
    in >> W >> H;
    grid.resize((size_t)W * H);
    for (int y = 0; y < H; ++y) {
      std::string row;
      in >> row;
      for (int x = 0; x < W; ++x) grid[(size_t)y * W + x] = row[x];
    }
  }
  const int sx = std::stoi(argv[2]), sy = std::stoi(argv[3]);
  const int repeats = std::stoi(argv[4]);
  vbm::Config config;
  config.mode = 1;
  config.ncols = W;
  config.nrows = H;
  config.nb_of_obstacles = 0;
  config.silent = true;
  config.timer = false;
  config.saveResults = false;
  config.saveVisibilityBasedSolverImage = false;
  config.saveDistanceFunctionImage = false;
  config.randomSeed = false;
  config.visibilityThreshold = 0.5;
  config.speedValue = 5.0;
  config.expandInObstacles = argc > 6 ? std::stoi(argv[6]) : 0;
  vbm::Environment env(config);
  auto field = env.getVisibilityField();
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x)
      if (grid[(size_t)y * W + x] != '1') {
        field->set(x, y, 0);
        env.getSpeedField()->set(x, y, config.speedValue);
      }
  auto settings = env.getConfig();
  settings->initialFrontline = {sx, H - 1 - sy};  // config uses bottom-left origin
  settings->target_x = sx;
  settings->target_y = H - 1 - sy;
  vbm::Solver solver(env);
  std::vector<double> times;
  bool ok = true;
  for (int i = -1; i < repeats; ++i) {
    auto t0 = std::chrono::steady_clock::now();
    ok = solver.visibilityBasedSolver() && ok;
    auto t1 = std::chrono::steady_clock::now();
    if (i >= 0) times.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
  }
  std::sort(times.begin(), times.end());
  double med = times.empty() ? 0 : times[times.size() / 2];
  if (std::string(argv[5]) != "-") {
    std::vector<double> out((size_t)W * H);
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) out[(size_t)y * W + x] = solver.gScore_(x, y);
    std::ofstream o(argv[5], std::ios::binary);
    o.write(reinterpret_cast<const char *>(out.data()), out.size() * sizeof(double));
  }
  std::cout << std::setprecision(10) << "{\"ok\":" << (ok ? "true" : "false")
            << ",\"W\":" << W << ",\"H\":" << H << ",\"median_ms\":" << med
            << ",\"min_ms\":" << (times.empty() ? 0 : times.front())
            << ",\"sources\":" << solver.lightSources_.size()
            << ",\"iterations\":" << solver.nb_of_iterations_ << "}" << std::endl;
  return ok ? 0 : 1;
}
