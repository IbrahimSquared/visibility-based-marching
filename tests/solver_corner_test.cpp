#include "solver/solver.hpp"

#include <iostream>
#include <stdexcept>

namespace vbm {
namespace {
void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}

Config settings(int n) {
  Config config;
  config.nrows = config.ncols = n;
  config.nb_of_obstacles = 0;
  config.silent = true;
  config.randomSeed = config.saveResults = config.expandInObstacles = false;
  return config;
}

// Enumerate grid vertices directly, independently of the solver's GCD test.
bool squeezed(const Field<double> &f, point p, point q) {
  const int dx = q.x - p.x, dy = q.y - p.y;
  for (int y = std::min(p.y, q.y); y < std::max(p.y, q.y); ++y) {
    for (int x = std::min(p.x, q.x); x < std::max(p.x, q.x); ++x) {
      if ((2 * (x - p.x) + 1) * dy != (2 * (y - p.y) + 1) * dx)
        continue;
      const bool forward = (dx > 0) == (dy > 0);
      if (f(x, y) == forward && f(x + 1, y + 1) == forward &&
          f(x, y + 1) != forward && f(x + 1, y) != forward)
        return true;
    }
  }
  return false;
}
} // namespace

struct SolverCornerTest {
  static void repeatedSearches() {
    auto config = settings(16);
    config.initialFrontline = {0, 15};
    Environment env(config);
    auto &f = *env.getVisibilityField();
    auto &s = *env.getConfig();
    Solver solver(env);
    // Alternate short searches and paths long enough to trigger V*'s scan.
    // Neither old scores nor a previous map's corner decision may carry over.
    for (int blocked : {0, 1, 0}) {
      f(10, 11) = f(11, 10) = 1 - blocked;
      for (int end : {2, 15}) {
        s.target_x = end;
        s.target_y = 15 - end;
        require(solver.vStarSearch(), "V* lost reachable endpoint on reset");
        const double direct = std::hypot(end, end);
        const double cost = solver.gScore_(end, end);
        require(blocked && end == 15 ? cost > direct : cost == direct,
                "V* missed a corner or retained stale search state");
      }
    }
  }

  static void detour() {
    auto config = settings(4);
    config.initialFrontline = {1, 2};
    config.target_x = 2;
    config.target_y = 1;
    Environment env(config);
    auto &f = *env.getVisibilityField();
    Solver solver(env);
    f(1, 2) = 0;
    for (int blocked : {0, 1, 0}) {
      // One flanking wall permits a diagonal. Two require a detour around
      // the outside, even though the endpoints remain connected.
      f(2, 1) = 1 - blocked;
      for (auto solve : {&Solver::visibilityBasedSolver, &Solver::vStarSearch,
                         &Solver::aStarSearch}) {
        require((solver.*solve)(), "lost reachable goal");
        const double cost = solver.gScore_(2, 2);
        require(blocked ? cost > std::sqrt(2.0) : cost == std::sqrt(2.0),
                "wrong diagonal cost");
      }
    }
  }

  static void rays() {
    auto config = settings(8);
    Environment env(config);
    auto &f = *env.getVisibilityField();
    Solver solver(env);
    for (int y = 0; y < 7; ++y) {
      for (int x = 0; x < 7; ++x) {
        for (int side : {0, 1}) {
          f(x + side, y) = f(x + 1 - side, y + 1) = 0;
          for (int a = 0; a < 64; ++a) {
            for (int b = 0; b < 64; ++b) {
              const point p{a % 8, a / 8}, q{b % 8, b / 8};
              if (!f(p.x, p.y) || !f(q.x, q.y)) continue;
              require(solver.crossesBlockedCorner(p.x, p.y, q.x, q.y) ==
                          squeezed(f, p, q), "corner intersection mismatch");
            }
          }
          f(x + side, y) = f(x + 1 - side, y + 1) = 1;
        }
      }
    }
  }

  static void grid() {
    auto config = settings(3);
    Environment env(config);
    auto &f = *env.getVisibilityField();
    auto &s = *env.getConfig();
    Solver solver(env);
    const double inf = std::numeric_limits<double>::infinity();
    const auto cell = [](int i) { return point{i % 3, i / 3}; };
    // All binary maps and all ordered free endpoints. Reuse the same solver
    // to exercise changes in occupancy and transitions between search modes.
    for (int mask = 0; mask < 512; ++mask) {
      double dist[9][9];
      for (int i = 0; i < 9; ++i) f(i % 3, i / 3) = (mask >> i) & 1;
      for (int i = 0; i < 9; ++i) {
        for (int j = 0; j < 9; ++j) {
          auto p = cell(i), q = cell(j);
          const double d = std::hypot(p.x - q.x, p.y - q.y);
          const bool legal = f(p.x, p.y) && f(q.x, q.y) && d < 2 &&
                             !squeezed(f, p, q);
          dist[i][j] = legal ? d : inf;
        }
      }
      for (int k = 0; k < 9; ++k)
        for (auto &row : dist)
          for (int j = 0; j < 9; ++j)
            row[j] = std::min(row[j], row[k] + dist[k][j]);

      for (int i = 0; i < 9; ++i) {
        if (dist[i][i] == inf) continue;
        s.initialFrontline = {i % 3, 2 - i / 3};
        const auto check = [&](int j, bool astar) {
          const auto goal = cell(j);
          const double length = solver.gScore_(goal.x, goal.y);
          if (dist[i][j] == inf) {
            require(length == inf, "reached disconnected cell");
            return;
          }
          if (astar)
            require(std::abs(length - dist[i][j]) < 1e-10, "A* cost mismatch");
          point p = goal;
          double replay = 0;
          for (int k = 0; p.x != i % 3 || p.y != i / 3; ++k) {
            require(k < 9, "cycle in path");
            const auto parent = solver.cameFrom_(p.x, p.y);
            const auto q = astar ? solver.coordinatesAt(parent)
                                 : solver.lightSources_.at(parent);
            require(!squeezed(f, p, q), "corner on reconstructed path");
            replay += std::hypot(p.x - q.x, p.y - q.y);
            p = q;
          }
          require(std::abs(replay - length) < 1e-10, "replay length mismatch");
        };
        require(solver.visibilityBasedSolver(), "VBM failed");
        for (int j = 0; j < 9; ++j) check(j, false);
        for (int j = 0; j < 9; ++j) {
          if (dist[j][j] == inf) continue;
          s.target_x = j % 3;
          s.target_y = 2 - j / 3;
          for (bool greedy : {false, true}) {
            s.greedy = greedy;
            const bool reachable = dist[i][j] != inf;
            require(solver.vStarSearch() == reachable, "V* reachability");
            check(j, false);
            require(solver.aStarSearch() == reachable, "A* reachability");
            check(j, true);
          }
        }
      }
    }
  }
};
} // namespace vbm

int main() {
  vbm::SolverCornerTest::repeatedSearches();
  vbm::SolverCornerTest::detour();
  vbm::SolverCornerTest::rays();
  vbm::SolverCornerTest::grid();
  std::cout << "Corner and grid checks passed\n";
}
