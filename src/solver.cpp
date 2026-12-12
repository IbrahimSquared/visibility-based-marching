#include "solver/solver.hpp"

#include <bit>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <numbers>

namespace vbm {

template <typename T> auto durationInMicroseconds(T start, T end) {
  return std::chrono::duration_cast<std::chrono::microseconds>(end - start)
      .count();
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
sf::Color getColor(double value) {
  // jet colormap for SFML visualization/plot
  const int color_index = 255 * value;
  double r, g, b;
  if (color_index < 32) {
    r = 0;
    g = 0;
    b = 0.5156 + 0.0156 * color_index;
  } else if (color_index < 96) {
    r = 0;
    g = 0.0156 + 0.9844 * (color_index - 32.0) / 64;
    b = 1;
  } else if (color_index < 158) {
    r = 0.0156 + (color_index - 96.0) / 64;
    g = 1;
    b = 0.9844 - (color_index - 96.0) / 64;
  } else if (color_index < 223) {
    r = 1;
    g = 1 - (color_index - 158.0) / 65;
    b = 0;
  } else {
    r = (2 - (color_index - 223.0) / 32) / 2.0;
    g = 0;
    b = 0;
  }
  return sf::Color(static_cast<sf::Uint8>(r * 255),
                   static_cast<sf::Uint8>(g * 255),
                   static_cast<sf::Uint8>(b * 255));
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
Solver::Solver(Environment &env)
    : sharedVisibilityField_(env.getVisibilityField()),
      sharedSpeedField_(env.getSpeedField()), sharedConfig_(env.getConfig()) {
  nx_ = sharedVisibilityField_->nx();
  ny_ = sharedVisibilityField_->ny();
  visibilityThreshold_ = sharedConfig_->visibilityThreshold;

  // Init environment image
  uniqueLoadedImage_ = std::make_unique<sf::Image>();
  uniqueLoadedImage_->create(nx_, ny_, sf::Color::Black);
  sf::Color color;
  color.a = 1;
  for (size_t i = 0; i < nx_; ++i) {
    for (size_t j = 0; j < ny_; ++j) {
      if (sharedVisibilityField_->get(i, j) < 1) {
        uniqueLoadedImage_->setPixel(i, j, color.Black);
      } else {
        uniqueLoadedImage_->setPixel(i, j, color.White);
      }
    }
  }
  // Init maps
  reset();
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
void Solver::reset() {
  gScore_.reset(nx_, ny_, std::numeric_limits<double>::infinity());
  fScore_.reset(nx_, ny_, std::numeric_limits<double>::infinity());
  cameFrom_.reset(nx_, ny_, 0);
  inOpenSet_.reset(nx_, ny_, false);
  updated_.reset(nx_, ny_, false);

  lightSources_.clear();
  lightSources_.reserve(nx_ * ny_);

  visibilityCache_.reset(nx_ * ny_);
  openSet_ = std::make_unique<std::priority_queue<Node>>();
  nb_of_iterations_ = 0;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
// A scan for alternating 2x2 blocks lets long searches skip all further
// corner checks on maps where no diagonal passage can be blocked.
bool Solver::hasBlockedCorners() const {
  const auto &field = *sharedVisibilityField_;
  for (size_t y = 1; y < ny_; ++y) {
    for (size_t x = 1; x < nx_; ++x) {
      const bool a = field(x - 1, y - 1) < 1;
      if (a != (field(x, y - 1) < 1) && a != (field(x - 1, y) < 1) &&
          a == (field(x, y) < 1)) {
        return true;
      }
    }
  }
  return false;
}

// A center-to-center segment can hit a grid vertex only when both
// components of its primitive step are odd. Each such step hits exactly
// one vertex at its midpoint. Check the four cells there, in travel order.
bool Solver::crossesBlockedCorner(int x, int y, int endX, int endY) const {
  const int dx = endX - x, dy = endY - y;
  // The reduced components can both be odd only if dx and dy
  // contain the same power of two. This also skips axis-aligned rays.
  if (dx == 0 || std::countr_zero(static_cast<unsigned>(dx)) !=
                     std::countr_zero(static_cast<unsigned>(dy))) {
    return false;
  }
  const int steps = std::gcd(dx, dy);
  const int ux = dx / steps, uy = dy / steps;
  const int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
  for (int i = 0; i < steps; ++i) {
    const int a = x + ux / 2, b = y + uy / 2;
    if (blockedDiagonal(a, b, a + sx, b + sy) &&
        sharedVisibilityField_->get(a, b) >= 1 &&
        sharedVisibilityField_->get(a + sx, b + sy) >= 1) {
      return true;
    }
    x += ux;
    y += uy;
  }
  return false;
}

bool Solver::visibilityBasedSolver() {
  reset();
  auto startTime = std::chrono::high_resolution_clock::now();
  const bool checkCorners = hasBlockedCorners();

  // Init
  double d = 0;
  int x = 0, y = 0, neighbour_x = 0, neighbour_y = 0;

  auto &initial_frontline = sharedConfig_->initialFrontline;

  if (initial_frontline.empty() || initial_frontline.size() % 2 != 0) {
    std::cout << "###################### Visibility-based solver output "
                 "######################"
              << std::endl;
    std::cout << "Initial frontline must contain one or more coordinate pairs "
                 "for visibility-based solver"
              << std::endl;
    return false;
  }
  for (size_t i = 0; i < initial_frontline.size(); i += 2) {
    x = initial_frontline[i];
    y = ny_ - 1 - initial_frontline[i + 1];
    // check if starting positions are inside the map
    if (!isValid(x, y)) {
      std::cout << "###################### Visibility-based solver output "
                   "######################"
                << std::endl;
      std::cout << "At least one of the starting positions is outside the map"
                << std::endl;
      return false;
    }

    if (sharedVisibilityField_->get(x, y) < 1) {
      std::cout << "###################### Visibility-based solver output "
                   "######################"
                << std::endl;
      std::cout << "At least one of the starting positions is invalid/occupied"
                << std::endl;
      return false;
    }

    d = 0;
    gScore_(x, y) = d;
    updated_(x, y) = true;
    const size_t newSourceIndex = lightSources_.size();
    cameFrom_(x, y) = newSourceIndex;
    lightSources_.push_back({x, y});

    openSet_->push(Node{x, y, d});
    const auto cell = hashFunction(x, y, 0);
    visibilityCache_.set(cell, newSourceIndex, lightStrength_);
    ++nb_of_iterations_;
  }

  // For queing unique sources from neighbours of neighbour. At most the
  // 8-neighborhood can contribute unique sources, so avoid heap-backed vectors.
  CandidateSources potentialSources;
  PotentialDistance bestPotentialDistance;

  double distance = 0;

  while (openSet_->size() > 0) {
    auto &current = openSet_->top();
    x = current.x;
    y = current.y;
    openSet_->pop();

    // Expand frontline at current & update neighbours
    for (size_t j = 0; j < 16; j += 2) {
      // NOTE those are always positive
      neighbour_x = x + neighbours_[j];
      neighbour_y = y + neighbours_[j + 1];

      // Box check
      if (!isValid(neighbour_x, neighbour_y)) {
        continue;
      }
      if (updated_(neighbour_x, neighbour_y)) {
        continue;
      };
      if (sharedVisibilityField_->get(neighbour_x, neighbour_y) < 1) {
        if (sharedConfig_->expandInObstacles) {
          gScore_(neighbour_x, neighbour_y) =
              gScore_(x, y) +
              evaluateDistanceSpeedField(x, y, neighbour_x, neighbour_y);
          openSet_->push(Node{neighbour_x, neighbour_y,
                              gScore_(neighbour_x, neighbour_y)});
        }
        cameFrom_(neighbour_x, neighbour_y) = cameFrom_(x, y);
        updated_(neighbour_x, neighbour_y) = true;
        continue;
      }

      // A new pivot could otherwise bypass the source visibility check.
      if (checkCorners && j >= 8 &&
          blockedDiagonal(x, y, neighbour_x, neighbour_y) &&
          sharedVisibilityField_->get(x, y) >= 1) {
        continue;
      }
      // in case only 1 source so far, no need to queue potential parents
      if (lightSources_.size() == 1) {
        potentialSources.clear();
        potentialSources.addUnique(0);
      } else {
        queuePotentialSources(potentialSources, neighbour_x, neighbour_y);
      }
      bestPotentialDistance = getPotentialDistanceSpeedField(
          potentialSources, neighbour_x, neighbour_y, checkCorners);
      distance = bestPotentialDistance.distance;

      if (distance == std::numeric_limits<double>::infinity()) {
        createNewPivot(x, y, neighbour_x, neighbour_y);
      } else {
        // use source giving least distance
        gScore_(neighbour_x, neighbour_y) = distance;
        cameFrom_(neighbour_x, neighbour_y) = bestPotentialDistance.source;
      }
      openSet_->push(
          Node{neighbour_x, neighbour_y, gScore_(neighbour_x, neighbour_y)});
      updated_(neighbour_x, neighbour_y) = true;
      ++nb_of_iterations_;
    }
  };

  auto stopTime = std::chrono::high_resolution_clock::now();
  auto executionDuration = durationInMicroseconds(startTime, stopTime);

  if (!sharedConfig_->silent) {
    std::cout << "###################### Visibility-based solver output "
                 "######################"
              << std::endl;
    if (sharedConfig_->timer) {
      std::cout << "Execution time in us: " << executionDuration << "us"
                << std::endl;
      std::cout << "Cached visibility entries: " << visibilityCache_.size()
                << std::endl;
      std::cout << "Iterations: " << nb_of_iterations_ << std::endl;
      std::cout << "Nb of sources: " << lightSources_.size() << std::endl;
    }
  }
  if (sharedConfig_->saveResults) {
    saveResults({}, "visibilityBased");
    if (sharedConfig_->saveVisibilityBasedSolverImage) {
      saveVisibilityBasedSolverImage(gScore_);
    }
  }
  return true;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
bool Solver::vStarSearch() {
  reset();
  auto startTime = std::chrono::high_resolution_clock::now();

  // Check short V* paths directly. Once enough cells have been expanded
  // to amortize a map scan, look for blocked corners once per search.
  // The 1/32 crossover affects work only. Both paths enforce the same rule.
  size_t scanAfter = nx_ * ny_ / 32 + 1;
  bool checkCorners = true;

  // Init
  double g = 0, h = 0, f = 0;
  int x = 0, y = 0, neighbour_x = 0, neighbour_y = 0;
  int endX = sharedConfig_->target_x;
  int endY = ny_ - 1 - sharedConfig_->target_y;

  if (!isValid(endX, endY)) {
    std::cout << "###################### VStar solver output "
                 "######################"
              << std::endl;
    std::cout << "Target position is outside the map" << std::endl;
    return false;
  }

  if (sharedVisibilityField_->get(endX, endY) < 1) {
    std::cout << "###################### VStar solver output "
                 "######################"
              << std::endl;
    std::cout << "Target position is invalid/occupied" << std::endl;
    return false;
  }

  auto &initial_frontline = sharedConfig_->initialFrontline;
  if (initial_frontline.size() != 2) {
    std::cout << "###################### VStar solver output "
                 "######################"
              << std::endl;
    std::cout << "Initial frontline must be of size 2 for vStar" << std::endl;
    return false;
  }

  // Fill in data from initial frontline
  for (size_t i = 0; i < initial_frontline.size(); i += 2) {
    x = initial_frontline[i];
    y = ny_ - 1 - initial_frontline[i + 1];

    if (!isValid(x, y)) {
      std::cout << "The starting position is outside the map" << std::endl;
      return false;
    }

    if (sharedVisibilityField_->get(x, y) < 1) {
      std::cout << "Starting position is invalid/occupied" << std::endl;
      return false;
    }
    g = 0;
    h = 0;
    if (sharedConfig_->greedy) {
      h = evaluateDistance(x, y, endX, endY);
    }
    f = g + h;
    openSet_->push(Node{x, y, f});

    gScore_(x, y) = g;
    fScore_(x, y) = f;
    const size_t newSourceIndex = lightSources_.size();
    cameFrom_(x, y) = newSourceIndex;
    updated_(x, y) = true;
    lightSources_.push_back({x, y});
    const auto cell = hashFunction(x, y, 0);
    visibilityCache_.set(cell, newSourceIndex, lightStrength_);
    ++nb_of_iterations_;
  }

  // For queing unique sources from neighbours of neighbour. At most the
  // 8-neighborhood can contribute unique sources, so avoid heap-backed vectors.
  CandidateSources potentialSources;
  PotentialDistance bestPotentialDistance;

  double distance = 0;

  while (openSet_->size() > 0) {
    auto &current = openSet_->top();
    x = current.x;
    y = current.y;
    if (x == endX && y == endY) {
      auto stopTime = std::chrono::high_resolution_clock::now();
      auto executionDuration = durationInMicroseconds(startTime, stopTime);

      if (!sharedConfig_->silent) {
        std::cout << "###################### VStar solver output "
                     "######################"
                  << std::endl;
        std::cout << "Path found" << std::endl;
        if (sharedConfig_->timer) {
          std::cout << "Execution time in us: " << executionDuration << "us"
                    << std::endl;
        }
        std::cout << "Cached visibility entries: " << visibilityCache_.size()
                  << std::endl;
        std::cout << "Iterations: " << nb_of_iterations_ << std::endl;
      }
      reconstructPath(current, "vstar");
      return true;
    }

    openSet_->pop();

    if (scanAfter && --scanAfter == 0) {
      checkCorners = hasBlockedCorners();
    }
    // Expand frontline at current & update neighbours
    for (size_t j = 0; j < 16; j += 2) {
      // NOTE those are always positive
      neighbour_x = x + neighbours_[j];
      neighbour_y = y + neighbours_[j + 1];

      // Box check
      if (!isValid(neighbour_x, neighbour_y)) {
        continue;
      }
      if (updated_(neighbour_x, neighbour_y)) {
        continue;
      };
      if (sharedVisibilityField_->get(neighbour_x, neighbour_y) < 1) {
        cameFrom_(neighbour_x, neighbour_y) = cameFrom_(x, y);
        updated_(neighbour_x, neighbour_y) = true;
        continue;
      }

      if (checkCorners && j >= 8 &&
          blockedDiagonal(x, y, neighbour_x, neighbour_y)) {
        continue;
      }
      // in case only 1 source so far, no need to queue potential parents
      if (lightSources_.size() == 1) {
        potentialSources.clear();
        potentialSources.addUnique(0);
      } else {
        queuePotentialSources(potentialSources, neighbour_x, neighbour_y);
      }
      bestPotentialDistance = getPotentialDistance(
          potentialSources, neighbour_x, neighbour_y, checkCorners);
      distance = bestPotentialDistance.distance;

      if (distance == std::numeric_limits<double>::infinity()) {
        createNewPivot(x, y, neighbour_x, neighbour_y);
      } else {
        // use source giving least distance
        gScore_(neighbour_x, neighbour_y) = distance;
        cameFrom_(neighbour_x, neighbour_y) = bestPotentialDistance.source;
      }

      h = 0;
      if (sharedConfig_->greedy) {
        h = evaluateDistance(neighbour_x, neighbour_y, endX, endY);
      }
      f = gScore_(neighbour_x, neighbour_y) + h;
      fScore_(neighbour_x, neighbour_y) = f;

      openSet_->push(Node{neighbour_x, neighbour_y, f});
      updated_(neighbour_x, neighbour_y) = true;
      ++nb_of_iterations_;
    }
  }

  auto stopTime = std::chrono::high_resolution_clock::now();
  auto executionDuration = durationInMicroseconds(startTime, stopTime);

  if (!sharedConfig_->silent) {
    std::cout << "###################### VStar solver output "
                 "######################"
              << std::endl;
    std::cout << "Path could not be found" << std::endl;
    if (sharedConfig_->timer) {
      std::cout << "Execution time in us: " << executionDuration << "us"
                << std::endl;
    }
    std::cout << "Cached visibility entries: " << visibilityCache_.size()
              << std::endl;
    std::cout << "Iterations: " << nb_of_iterations_ << std::endl;
  }
  return false;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
bool Solver::aStarSearch() {
  reset();
  const auto startTime = std::chrono::high_resolution_clock::now();

  // Init
  double g = 0, h = 0, f = 0;
  int x = 0, y = 0, neighbour_x = 0, neighbour_y = 0;
  const int endX = sharedConfig_->target_x;
  const int endY = ny_ - 1 - sharedConfig_->target_y;

  // check if target is inside the map
  if (!isValid(endX, endY)) {
    std::cout << "###################### AStar solver output "
                 "######################"
              << std::endl;
    std::cout << "Target position is outside the map" << std::endl;
    return false;
  }

  // check if target is feasible
  if (sharedVisibilityField_->get(endX, endY) < 1) {
    std::cout << "###################### AStar solver output "
                 "######################"
              << std::endl;

    std::cout << "Target position is invalid/occupied" << std::endl;
    return false;
  }

  auto &initial_frontline = sharedConfig_->initialFrontline;

  // To use astar, initial frontline must be of size 2
  if (initial_frontline.size() != 2) {
    std::cout << "##################### AStar solver output "
                 "#####################"
              << std::endl;

    std::cout << "Initial frontline must be of size 2 for aStar" << std::endl;
    return false;
  }

  // Fill in data from initial frontline
  for (size_t i = 0; i < initial_frontline.size(); i += 2) {
    x = initial_frontline[i];
    y = ny_ - 1 - initial_frontline[i + 1];

    // check if starting positions are inside the map
    if (!isValid(x, y)) {
      std::cout << "The starting position is outside the map" << std::endl;
      return false;
    }

    // Check if starting position is valid
    if (sharedVisibilityField_->get(x, y) < 1) {
      std::cout << "Starting position is invalid/occupied" << std::endl;
      return false;
    }

    g = 0;
    h = 0;
    if (sharedConfig_->greedy) {
      h = evaluateDistance(x, y, endX, endY);
    }
    f = g + h;
    openSet_->push(Node{x, y, f});
    inOpenSet_(x, y) = true;

    gScore_(x, y) = g;
    fScore_(x, y) = f;
    cameFrom_(x, y) = indexAt(x, y);
    ++nb_of_iterations_;
  }

  while (openSet_->size() > 0) {
    Node current = openSet_->top();
    openSet_->pop();

    x = current.x;
    y = current.y;

    // Re-pushed improvements leave older entries in the queue.
    if (current.f > fScore_(x, y)) {
      continue;
    }

    if (x == endX && y == endY) {
      const auto stopTime = std::chrono::high_resolution_clock::now();
      const auto executionDuration =
          durationInMicroseconds(startTime, stopTime);

      if (!sharedConfig_->silent) {
        std::cout << "##################### AStar solver output "
                     "#####################"
                  << std::endl;
        std::cout << "Path found" << std::endl;
        if (sharedConfig_->timer) {
          std::cout << "Execution time in us: " << executionDuration << "us"
                    << std::endl;
        }
        std::cout << "Iterations: " << nb_of_iterations_ << std::endl;
      }
      reconstructPath(current, "astar");
      return true;
    }

    inOpenSet_(x, y) = false;

    // Expand frontline at current & update neighbours
    for (size_t j = 0; j < 16; j += 2) {
      // NOTE those are always positive
      neighbour_x = x + neighbours_[j];
      neighbour_y = y + neighbours_[j + 1];

      // Box check
      if (!isValid(neighbour_x, neighbour_y)) {
        continue;
      }
      if (sharedVisibilityField_->get(neighbour_x, neighbour_y) < 1) {
        continue;
      }

      g = gScore_(x, y) + (j < 8 ? 1.0 : std::numbers::sqrt2);
      if (g >= gScore_(neighbour_x, neighbour_y) ||
          (j >= 8 && blockedDiagonal(x, y, neighbour_x, neighbour_y))) {
        continue;
      };

      cameFrom_(neighbour_x, neighbour_y) = indexAt(x, y);
      gScore_(neighbour_x, neighbour_y) = g;

      h = 0.0;
      if (sharedConfig_->greedy) {
        h = evaluateDistance(neighbour_x, neighbour_y, endX, endY);
      }
      f = g + h;
      fScore_(neighbour_x, neighbour_y) = f;
      ++nb_of_iterations_;

      openSet_->push(Node{neighbour_x, neighbour_y, f});
      inOpenSet_(neighbour_x, neighbour_y) = true;
    }
  };

  auto stopTime = std::chrono::high_resolution_clock::now();
  auto executionDuration = durationInMicroseconds(startTime, stopTime);

  if (!sharedConfig_->silent) {
    std::cout << "##################### AStar Solver output "
                 "#####################"
              << std::endl;
    std::cout << "Path could not be found" << std::endl;
    if (sharedConfig_->timer) {
      std::cout << "Execution time in us: " << executionDuration << "us"
                << std::endl;
    }
    std::cout << "Iterations: " << nb_of_iterations_ << std::endl;
  }
  return false;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
bool Solver::computeDistanceFunction() {
  reset();
  auto startTime = std::chrono::high_resolution_clock::now();
  std::vector<int> initial_frontline;
  for (size_t i = 0; i < nx_; ++i) {
    for (size_t j = 0; j < ny_; ++j) {
      if (sharedVisibilityField_->get(i, j) <= visibilityThreshold_) {
        initial_frontline.push_back(i);
        initial_frontline.push_back(j);
      }
    }
  }
  // Init
  int x = 0, y = 0, neighbour_x = 0, neighbour_y = 0;
  double g = 0;
  // Fill in data from initial frontline
  for (size_t i = 0; i < initial_frontline.size(); i += 2) {
    x = initial_frontline[i];
    y = initial_frontline[i + 1];
    g = 0;
    openSet_->push(Node{x, y, g});

    gScore_(x, y) = g;
    updated_(x, y) = true;
    const size_t newSourceIndex = lightSources_.size();
    cameFrom_(x, y) = newSourceIndex;
    lightSources_.push_back({x, y});
    const auto cell = hashFunction(x, y, 0);
    visibilityCache_.set(cell, newSourceIndex, lightStrength_);
  }

  // For queing unique sources from neighbours of neighbour. At most the
  // 8-neighborhood can contribute unique sources, so avoid heap-backed vectors.
  CandidateSources potentialSources;
  PotentialDistance bestPotentialDistance;

  double distance = 0;

  while (openSet_->size() > 0) {
    auto &current = openSet_->top();
    x = current.x;
    y = current.y;

    openSet_->pop();

    // Expand frontline at current & update neighbours
    for (size_t j = 0; j < 16; j += 2) {
      // NOTE those are always positive
      neighbour_x = x + neighbours_[j];
      neighbour_y = y + neighbours_[j + 1];

      // Box check
      if (!isValid(neighbour_x, neighbour_y)) {
        continue;
      }
      if (updated_(neighbour_x, neighbour_y)) {
        continue;
      };

      queuePotentialSources(potentialSources, neighbour_x, neighbour_y);
      bestPotentialDistance = getPotentialDistanceFunction(
          potentialSources, neighbour_x, neighbour_y);
      distance = bestPotentialDistance.distance;
      // use source giving least distance
      gScore_(neighbour_x, neighbour_y) = distance;
      cameFrom_(neighbour_x, neighbour_y) = bestPotentialDistance.source;
      openSet_->push(Node{neighbour_x, neighbour_y, distance});
      updated_(neighbour_x, neighbour_y) = true;
    }
  };

  auto stopTime = std::chrono::high_resolution_clock::now();
  auto executionDuration = durationInMicroseconds(startTime, stopTime);

  if (!sharedConfig_->silent) {
    std::cout << "##################### Distance function computation "
                 "output #####################"
              << std::endl;
    if (sharedConfig_->timer) {
      std::cout << "Constructed distance function" << std::endl;
      std::cout << "Execution time in us: " << executionDuration << "us"
                << std::endl;
    }
  }
  if (sharedConfig_->saveResults) {
    saveResults({}, "distanceFunction");
    if (sharedConfig_->saveDistanceFunctionImage) {
      saveDistanceFunctionImage(gScore_);
    }
  }
  return true;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
inline void Solver::queuePotentialSources(CandidateSources &potentialSources,
                                          const int neighbour_x,
                                          const int neighbour_y) const {
  potentialSources.clear();
  const auto gather = [&](size_t k) {
    const int x = neighbour_x + neighbours_[k];
    const int y = neighbour_y + neighbours_[k + 1];
    if (updated_(x, y)) potentialSources.addUnique(cameFrom_(x, y));
  };

  // Preserve source order for ties. All eight offsets are valid in the
  // interior, where constant offsets also avoid repeating bounds checks.
  if (neighbour_x > 0 && neighbour_y > 0 &&
      isValid(neighbour_x + 1, neighbour_y + 1)) {
    gather(0);
    gather(2);
    gather(4);
    gather(6);
    gather(8);
    gather(10);
    gather(12);
    gather(14);
    return;
  }
  for (size_t k = 0; k < 16; k += 2) {
    if (isValid(neighbour_x + neighbours_[k], neighbour_y + neighbours_[k + 1])) {
      gather(k);
    }
  }
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
Solver::PotentialDistance
Solver::getPotentialDistance(const CandidateSources &potentialSources,
                             const int neighbour_x, const int neighbour_y,
                             const bool checkCorners) {
  PotentialDistance best;

  for (std::uint8_t k = 0; k < potentialSources.size; ++k) {
    const size_t potentialSource = potentialSources.values[k];
    const int LS_x = lightSources_[potentialSource].x;
    const int LS_y = lightSources_[potentialSource].y;

    const double visibility = updatePointVisibility(potentialSource, LS_x, LS_y,
                                                    neighbour_x, neighbour_y);
    if (visibility < visibilityThreshold_) {
      continue;
    }

    const double distance =
        gScore_(LS_x, LS_y) +
        evaluateDistance(LS_x, LS_y, neighbour_x, neighbour_y);
    if (distance < best.distance &&
        (!checkCorners ||
         !crossesBlockedCorner(LS_x, LS_y, neighbour_x, neighbour_y))) {
      best.distance = distance;
      best.source = potentialSource;
    }
  }

  return best;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
Solver::PotentialDistance
Solver::getPotentialDistanceSpeedField(const CandidateSources &potentialSources,
                                       const int neighbour_x,
                                       const int neighbour_y,
                                       const bool checkCorners) {
  PotentialDistance best;

  for (std::uint8_t k = 0; k < potentialSources.size; ++k) {
    const size_t potentialSource = potentialSources.values[k];
    const int LS_x = lightSources_[potentialSource].x;
    const int LS_y = lightSources_[potentialSource].y;

    const double visibility = updatePointVisibility(potentialSource, LS_x, LS_y,
                                                    neighbour_x, neighbour_y);
    if (visibility < visibilityThreshold_) {
      continue;
    }

    const double distance =
        gScore_(LS_x, LS_y) +
        evaluateDistanceSpeedField(LS_x, LS_y, neighbour_x, neighbour_y);
    if (distance < best.distance &&
        (!checkCorners ||
         !crossesBlockedCorner(LS_x, LS_y, neighbour_x, neighbour_y))) {
      best.distance = distance;
      best.source = potentialSource;
    }
  }

  return best;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
Solver::PotentialDistance
Solver::getPotentialDistanceFunction(const CandidateSources &potentialSources,
                                     const int neighbour_x,
                                     const int neighbour_y) const {
  PotentialDistance best;

  for (std::uint8_t k = 0; k < potentialSources.size; ++k) {
    const size_t potentialSource = potentialSources.values[k];
    const int LS_x = lightSources_[potentialSource].x;
    const int LS_y = lightSources_[potentialSource].y;

    const double distance =
        gScore_(LS_x, LS_y) +
        evaluateDistance(LS_x, LS_y, neighbour_x, neighbour_y);
    if (distance < best.distance) {
      best.distance = distance;
      best.source = potentialSource;
    }
  }

  return best;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
void Solver::createNewPivot(const int x, const int y, const int neighbour_x,
                            const int neighbour_y) {
  int pivot_neighbour_x, pivot_neighbour_y;
  // Pushback parent as a new lightSource
  const size_t newSourceIndex = lightSources_.size();
  lightSources_.push_back({x, y});
  // Pusback pivot & update light source visibility
  const auto cell = hashFunction(x, y, 0);
  visibilityCache_.set(cell, newSourceIndex, lightStrength_);
  // Update maps of new pivot_
  // Update neighbours of initial frontline points - both distance & visibility
  for (size_t p = 0; p < 16; p += 2) {
    // NOTE those are always positive
    pivot_neighbour_x = x + neighbours_[p];
    pivot_neighbour_y = y + neighbours_[p + 1];
    // Box check
    if (!isValid(pivot_neighbour_x, pivot_neighbour_y)) {
      continue;
    }
    // Update neighbour visibility
    updatePointVisibility(newSourceIndex, x, y, pivot_neighbour_x,
                          pivot_neighbour_y);
  }
  cameFrom_(neighbour_x, neighbour_y) = newSourceIndex;
  gScore_(neighbour_x, neighbour_y) =
      gScore_(x, y) + evaluateDistance(x, y, neighbour_x, neighbour_y);
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
double Solver::updatePointVisibility(const size_t lightSourceNumber,
                                     const int LS_x, const int LS_y,
                                     const int x, const int y) {
  const auto cell = hashFunction(x, y, 0);
  double cachedVisibility;
  if (visibilityCache_.tryGet(cell, lightSourceNumber, cachedVisibility)) {
    return cachedVisibility;
  }

  if (x == LS_x && y == LS_y) {
    visibilityCache_.set(cell, lightSourceNumber, lightStrength_);
    return lightStrength_;
  }

  if (sharedVisibilityField_->get(x, y) < visibilityThreshold_) {
    visibilityCache_.set(cell, lightSourceNumber, 0);
    return 0;
  }

  double v = 0;
  double c = 0;

  if (x == LS_x) {
    if (y - LS_y > 0) {
      v = updatePointVisibility(lightSourceNumber, LS_x, LS_y, x, y - 1);
    } else {
      v = updatePointVisibility(lightSourceNumber, LS_x, LS_y, x, y + 1);
    }
  } else if (y == LS_y) {
    if (x - LS_x > 0) {
      v = updatePointVisibility(lightSourceNumber, LS_x, LS_y, x - 1, y);
    } else {
      v = updatePointVisibility(lightSourceNumber, LS_x, LS_y, x + 1, y);
    }
  } else {
    // Q1
    if ((x - LS_x > 0) && (y - LS_y > 0)) {
      const double v_diag =
          updatePointVisibility(lightSourceNumber, LS_x, LS_y, x - 1, y - 1);
      if (x - LS_x == y - LS_y) {
        v = v_diag;
      } else if (x - LS_x < y - LS_y) {
        const double v1 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x, y - 1);
        c = static_cast<double>(x - LS_x) / (y - LS_y);
        v = v1 - c * (v1 - v_diag);
      } else if (x - LS_x > y - LS_y) {
        const double v2 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x - 1, y);
        c = static_cast<double>(y - LS_y) / (x - LS_x);
        v = v2 - c * (v2 - v_diag);
      }
    }
    // Q2
    else if ((x - LS_x < 0) && (y - LS_y > 0)) {
      const double v_diag =
          updatePointVisibility(lightSourceNumber, LS_x, LS_y, x + 1, y - 1);
      if (LS_x - x == y - LS_y) {
        v = v_diag;
      } else if (LS_x - x < y - LS_y) {
        const double v1 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x, y - 1);
        c = static_cast<double>(LS_x - x) / (y - LS_y);
        v = v1 - c * (v1 - v_diag);
      } else if (LS_x - x > y - LS_y) {
        const double v2 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x + 1, y);
        c = static_cast<double>(y - LS_y) / (LS_x - x);
        v = v2 - c * (v2 - v_diag);
      }
    }
    // Q3
    else if ((x - LS_x < 0) && (y - LS_y < 0)) {
      const double v_diag =
          updatePointVisibility(lightSourceNumber, LS_x, LS_y, x + 1, y + 1);
      if (LS_x - x == LS_y - y) {
        v = v_diag;
      } else if (LS_x - x < LS_y - y) {
        const double v1 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x, y + 1);
        c = static_cast<double>(LS_x - x) / (LS_y - y);
        v = v1 - c * (v1 - v_diag);
      } else if (LS_x - x > LS_y - y) {
        const double v2 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x + 1, y);
        c = static_cast<double>(LS_y - y) / (LS_x - x);
        v = v2 - c * (v2 - v_diag);
      }
    }
    // Q4
    else if ((x - LS_x > 0) && (y - LS_y < 0)) {
      const double v_diag =
          updatePointVisibility(lightSourceNumber, LS_x, LS_y, x - 1, y + 1);
      if (x - LS_x == LS_y - y) {
        v = v_diag;
      } else if (x - LS_x < LS_y - y) {
        const double v1 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x, y + 1);
        c = static_cast<double>(x - LS_x) / (LS_y - y);
        v = v1 - c * (v1 - v_diag);
      } else if (x - LS_x > LS_y - y) {
        const double v2 =
            updatePointVisibility(lightSourceNumber, LS_x, LS_y, x - 1, y);
        c = static_cast<double>(LS_y - y) / (x - LS_x);
        v = v2 - c * (v2 - v_diag);
      }
    }
  }

  v *= sharedVisibilityField_->get(x, y);
  visibilityCache_.set(cell, lightSourceNumber, v);
  return v;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
void Solver::reconstructPath(const Node &current,
                             const std::string &methodName) {
  std::vector<point> resultingPath;
  int x = current.x, y = current.y;
  double t = cameFrom_(x, y);
  double t_old = std::numeric_limits<double>::infinity();
  while (t != t_old) {
    resultingPath.push_back({x, y});
    t_old = t;
    if (methodName == "vstar") {
      x = lightSources_[t].x;
      y = lightSources_[t].y;
    } else if (methodName == "astar") {
      auto p = coordinatesAt(t);
      x = p.x;
      y = p.y;
    }
    t = cameFrom_(x, y);
  }
  resultingPath.push_back({x, y});
  std::reverse(resultingPath.begin(), resultingPath.end());

  if (sharedConfig_->saveResults) {
    saveImageWithPath(resultingPath, methodName);
    saveResults(resultingPath, methodName);
  }

  // compute total distance
  double totalDistance = 0;
  for (size_t i = 0; i < resultingPath.size() - 1; ++i) {
    totalDistance +=
        evaluateDistance(resultingPath[i].x, resultingPath[i].y,
                         resultingPath[i + 1].x, resultingPath[i + 1].y);
  }
  if (!sharedConfig_->silent) {
    std::cout << methodName << " path length: " << totalDistance << std::endl;
  }

  return;
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
void Solver::saveImageWithPath(const std::vector<point> &path,
                               const std::string &methodName) const {
  sf::Image image;
  image = *uniqueLoadedImage_;
  sf::Color color;
  color.a = 1;
  int x0, y0, x1, y1;
  int dx, dy, sx, sy, err;

  for (size_t i = 0; i < path.size() - 1; ++i) {
    x0 = path[i].x;
    y0 = path[i].y;
    x1 = path[i + 1].x;
    y1 = path[i + 1].y;

    dx = std::abs(x1 - x0);
    dy = std::abs(y1 - y0);
    sx = (x0 < x1) ? 1 : -1;
    sy = (y0 < y1) ? 1 : -1;
    err = dx - dy;

    while (x0 != x1 || y0 != y1) {
      image.setPixel(x0, y0, color.Magenta);
      int e2 = 2 * err;
      if (e2 > -dy) {
        err -= dy;
        x0 += sx;
      }
      if (e2 < dx) {
        err += dx;
        y0 += sy;
      }
    }
  }
  int radius = sharedConfig_->ballRadius;
  int x = sharedConfig_->initialFrontline[0];
  int y = ny_ - 1 - sharedConfig_->initialFrontline[1];
  for (int i = -radius; i <= radius; ++i) {
    for (int j = -radius; j <= radius; ++j) {
      if (i * i + j * j <= radius * radius) {
        if (isValid(x + i, y + j)) {
          image.setPixel(x + i, y + j, color.Green);
        }
      }
    }
  }
  x = sharedConfig_->target_x;
  y = ny_ - 1 - sharedConfig_->target_y;
  for (int i = -radius; i <= radius; ++i) {
    for (int j = -radius; j <= radius; ++j) {
      if (i * i + j * j <= radius * radius) {
        if (isValid(x + i, y + j)) {
          image.setPixel(x + i, y + j, color.Red);
        }
      }
    }
  }
  std::string imageName = "output/" + methodName + ".png";
  image.saveToFile(imageName);
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
void Solver::saveVisibilityBasedSolverImage(const Field<double> &gScore) const {
  const int width = nx_;
  const int height = ny_;

  sf::Image image;
  image.create(width, height);

  double minVal = std::numeric_limits<double>::max();
  double maxVal = std::numeric_limits<double>::min();

  // Find min and max values in gScore for normalization
  for (int i = 0; i < width; ++i) {
    for (int j = 0; j < height; ++j) {
      double val = gScore(i, j);
      if (val == std::numeric_limits<double>::infinity())
        continue;
      if (val < minVal)
        minVal = val;
      if (val > maxVal)
        maxVal = val;
    }
  }

  // Generate the image
  for (int i = 0; i < width; ++i) {
    for (int j = 0; j < height; ++j) {
      if (sharedVisibilityField_->get(i, j) < 1) {
        image.setPixel(i, j, sf::Color::Black);
      } else {
        const double normalized_value = gScore(i, j) / (maxVal - minVal);
        sf::Color color = getColor(normalized_value);
        image.setPixel(i, j, color);
      }
    }
  }

  // color all initial frontline points as green circles with radius 10
  sf::Color color;
  color.a = 1;
  int x0, y0;
  int radius = 10;
  for (size_t k = 0; k < sharedConfig_->initialFrontline.size(); k += 2) {
    x0 = sharedConfig_->initialFrontline[k];
    y0 = ny_ - 1 - sharedConfig_->initialFrontline[k + 1];
    for (int i = -radius; i <= radius; ++i) {
      for (int j = -radius; j <= radius; ++j) {
        if (i * i + j * j <= radius * radius) {
          if (isValid(x0 + i, y0 + j)) {
            image.setPixel(x0 + i, y0 + j, color.Green);
          }
        }
      }
    }
  }

  if (sharedConfig_->contourLines) {
    // compute the step size based on the max and min values
    int number_of_contour_lines = sharedConfig_->number_of_contour_lines;
    double stepSize = (maxVal - minVal) / number_of_contour_lines;

    std::vector<double> contourLevels;
    for (double level = minVal; level <= maxVal; level += stepSize) {
      contourLevels.push_back(level);
    }
    // Draw contour lines on the image
    for (double level : contourLevels) {
      for (int i = 0; i < width; ++i) {
        for (int j = 0; j < height; ++j) {
          double value = gScore(i, j);
          if (std::abs(value - level) <= stepSize / 15) {
            image.setPixel(i, j, sf::Color::Black);
          }
        }
      }
    }
  }

  std::string outputPath = "./output/visibilityBasedSolver.png";
  image.saveToFile(outputPath);
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
void Solver::saveDistanceFunctionImage(const Field<double> &gScore) const {
  const int width = nx_;
  const int height = ny_;

  sf::Image image;
  image.create(width, height);

  double minVal = std::numeric_limits<double>::max();
  double maxVal = std::numeric_limits<double>::min();

  // Find min and max values in gScore for normalization
  for (int i = 0; i < width; ++i) {
    for (int j = 0; j < height; ++j) {
      double val = gScore(i, j);
      if (val == std::numeric_limits<double>::infinity())
        continue;
      if (val < minVal)
        minVal = val;
      if (val > maxVal)
        maxVal = val;
    }
  }

  // Generate the image
  for (int i = 0; i < width; ++i) {
    for (int j = 0; j < height; ++j) {
      if (sharedVisibilityField_->get(i, j) < 1) {
        image.setPixel(i, j, sf::Color::Black);
      } else {
        const double normalized_value = gScore(i, j) / (maxVal - minVal);
        sf::Color color = getColor(normalized_value);
        image.setPixel(i, j, color);
      }
    }
  }

  // compute the step size based on the max and min values
  int number_of_contour_lines = sharedConfig_->number_of_contour_lines / 3;
  double stepSize = (maxVal - minVal) / number_of_contour_lines;

  std::vector<double> contourLevels;
  for (double level = minVal; level <= maxVal; level += stepSize) {
    contourLevels.push_back(level);
  }

  // Draw contour lines on the image
  for (double level : contourLevels) {
    for (int i = 0; i < width; ++i) {
      for (int j = 0; j < height; ++j) {
        double value = gScore(i, j);
        if (std::abs(value - level) <= stepSize / 15) {
          image.setPixel(i, j, sf::Color::Black);
        }
      }
    }
  }

  std::string outputPath = "./output/distanceFunction.png";
  image.saveToFile(outputPath);
}

/*****************************************************************************/
/*****************************************************************************/
/*****************************************************************************/
void Solver::saveResults(const std::vector<point> &resultingPath,
                         const std::string &methodName) const {
  namespace fs = std::filesystem;

  // Define the path to the output file
  std::string outputFilePath = "./output/" + methodName + ".txt";

  // Check if the directory exists, and create it if it doesn't
  fs::path directory = fs::path(outputFilePath).parent_path();
  if (!fs::exists(directory)) {
    if (!fs::create_directories(directory)) {
      std::cerr << "Failed to create directory " << directory.string()
                << std::endl;
      return;
    }
  }

  if (methodName == "distanceFunction") {
    // save distance function
    if (sharedConfig_->saveDistanceFunction) {
      std::fstream of(outputFilePath, std::ios::out | std::ios::trunc);
      if (!of.is_open()) {
        std::cerr << "Failed to open output file " << outputFilePath
                  << std::endl;
        return;
      }
      std::ostream &os = of;
      for (int j = ny_ - 1; j >= 0; --j) {
        for (size_t i = 0; i < nx_; ++i) {
          os << gScore_(i, j) << " ";
        }
        os << "\n";
      }
      of.close();
      if (!sharedConfig_->silent) {
        std::cout << "Saved " + methodName << std::endl;
      }
    }
    return;
  }

  if (methodName == "visibilityBased") {
    std::fstream of(outputFilePath, std::ios::out | std::ios::trunc);
    if (!of.is_open()) {
      std::cerr << "Failed to open output file " << outputFilePath << std::endl;
      return;
    }
    std::ostream &os = of;
    for (int j = ny_ - 1; j >= 0; --j) {
      for (size_t i = 0; i < nx_; ++i) {
        os << gScore_(i, j) << " ";
      }
      os << "\n";
    }
    of.close();
    if (!sharedConfig_->silent) {
      std::cout << "Saved " + methodName + " solution" << std::endl;
    }

    if (sharedConfig_->saveCameFrom) {
      outputFilePath = "./output/" + methodName + "_cameFrom.txt";
      std::fstream of1(outputFilePath, std::ios::out | std::ios::trunc);
      if (!of1.is_open()) {
        std::cerr << "Failed to open output file " << outputFilePath
                  << std::endl;
        return;
      }
      std::ostream &os1 = of1;
      for (int j = ny_ - 1; j >= 0; --j) {
        for (size_t i = 0; i < nx_; ++i) {
          os1 << cameFrom_(i, j) << " ";
        }
        os1 << "\n";
      }
      of1.close();
      if (!sharedConfig_->silent) {
        std::cout << "Saved " + methodName + " cameFrom_" << std::endl;
      }
    }

    if (sharedConfig_->saveLightSources) {
      outputFilePath = "./output/" + methodName + "_lightSources.txt";
      std::fstream of3(outputFilePath, std::ios::out | std::ios::trunc);
      if (!of3.is_open()) {
        std::cerr << "Failed to open output file " << outputFilePath
                  << std::endl;
        return;
      }
      std::ostream &os = of3;
      for (size_t i = 0; i < lightSources_.size(); ++i) {
        os << lightSources_[i].x << " " << ny_ - 1 - lightSources_[i].y;
        os << "\n";
      }
      of3.close();
      if (!sharedConfig_->silent) {
        std::cout << "Saved " + methodName + " lightSources" << std::endl;
      }
    }
    return;
  }

  // Save resulting path
  if (sharedConfig_->savePath) {
    outputFilePath = "./output/" + methodName + "_path.txt";
    std::fstream of(outputFilePath, std::ios::out | std::ios::trunc);
    if (!of.is_open()) {
      std::cerr << "Failed to open output file " << outputFilePath << std::endl;
      return;
    }
    std::ostream &os = of;
    for (size_t i = 0; i < resultingPath.size(); ++i) {
      os << resultingPath[i].x << " " << ny_ - 1 - resultingPath[i].y;
      os << "\n";
    }
    of.close();
    if (!sharedConfig_->silent) {
      std::cout << "Saved " + methodName + " path" << std::endl;
    }
  }

  // Save gScore_
  if (sharedConfig_->saveGScore) {
    outputFilePath = "./output/" + methodName + "_gScore.txt";
    std::fstream of1(outputFilePath, std::ios::out | std::ios::trunc);
    if (!of1.is_open()) {
      std::cerr << "Failed to open output file " << outputFilePath << std::endl;
      return;
    }
    std::ostream &os = of1;
    for (int j = ny_ - 1; j >= 0; --j) {
      for (size_t i = 0; i < nx_; ++i) {
        os << gScore_(i, j) << " ";
      }
      os << "\n";
    }
    of1.close();
    if (!sharedConfig_->silent) {
      std::cout << "Saved " + methodName + " gScore" << std::endl;
    }
  }

  // Save fScore_
  if (sharedConfig_->saveFScore) {
    outputFilePath = "./output/" + methodName + "_fScore.txt";
    std::fstream of2(outputFilePath, std::ios::out | std::ios::trunc);
    if (!of2.is_open()) {
      std::cerr << "Failed to open output file " << outputFilePath << std::endl;
      return;
    }
    std::ostream &os = of2;
    for (int j = ny_ - 1; j >= 0; --j) {
      for (size_t i = 0; i < nx_; ++i) {
        os << fScore_(i, j) << " ";
      }
      os << "\n";
    }
    of2.close();
    if (!sharedConfig_->silent) {
      std::cout << "Saved " + methodName + " fScore" << std::endl;
    }
  }

  // Save lightsources
  if (sharedConfig_->saveLightSources) {
    outputFilePath = "./output/" + methodName + "_lightSources.txt";
    std::fstream of3(outputFilePath, std::ios::out | std::ios::trunc);
    if (!of3.is_open()) {
      std::cerr << "Failed to open output file " << outputFilePath << std::endl;
      return;
    }
    std::ostream &os = of3;
    for (size_t i = 0; i < lightSources_.size(); ++i) {
      os << lightSources_[i].x << " " << ny_ - 1 - lightSources_[i].y;
      os << "\n";
    }
    of3.close();
    if (!sharedConfig_->silent) {
      std::cout << "Saved " + methodName + " lightSources" << std::endl;
    }
  }
}

} // namespace vbm
