#ifndef MR_HET_COORD_BASE_PLANNER_HPP
#define MR_HET_COORD_BASE_PLANNER_HPP

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "mr_het_coord/map/map.hpp"

/**
 * @brief Model-independent (geometry-only) safety metrics of a route.
 * @details Computed only from the route geometry and the grid map (terrain
 * labels and obstacle distance transform), i.e. without lambda_trav,
 * lambda_coll, gamma or any other parameter of the accident model. All values
 * are in meters. See BasePlanner::computeRouteGeometryMetrics.
 */
struct RouteGeometryMetrics {
  // Arc length covered by the samples [m] (equals computeDistance(path)).
  float length = 0.0f;
  // Distance travelled over difficult terrain cells [m] (cells with
  // GridMap::grid_map_terrain == 1, i.e. those that get lambda_bad_trav).
  float difficult_terrain_dist = 0.0f;
  // Minimum clearance (obstacle distance transform) along the route [m].
  float min_clearance = std::numeric_limits<float>::quiet_NaN();
  // Arc-length weighted mean clearance along the route [m].
  float mean_clearance = std::numeric_limits<float>::quiet_NaN();
  // Clearance thresholds [m] and, for each, the distance travelled with
  // clearance strictly below it [m].
  std::vector<float> clearance_thresholds;
  std::vector<float> close_dist;
};

class BasePlanner {
 public:
  virtual std::vector<std::vector<float>> searchPath(std::vector<float> start,
                                                     std::vector<float> goal,
                                                     float dist_th) const = 0;

  virtual bool isVisible(float x1, float y1, float x2, float y2) const = 0;

  std::vector<std::vector<float>> invertPath(
      const std::vector<std::vector<float>>& path) const {
    std::vector<std::vector<float>> inverted_path;
    for (int i = path.size() - 1; i >= 0; --i) {
      inverted_path.push_back(path[i]);
    }
    return inverted_path;
  }

  float computeDistance(std::vector<std::vector<float>> path) const {
    // If path found
    if (!path.empty()) {
      // Compute distance
      float distance = 0.0;
      for (size_t i = 1; i < path.size(); ++i) {
        float x = path[i][0] - path[i - 1][0];
        float y = path[i][1] - path[i - 1][1];
        distance += sqrt(x * x + y * y);
      }
      return distance;
    } else {
      // Path not found. Return -1
      return -1;
    }
  };

  float computeTraversabilityCost(const GridMap& map,
                                  const std::vector<std::vector<float>>& path,
                                  AgentType agent_type, float lambda_good_trav,
                                  float lambda_bad_trav) const {
    if (path.empty()) return -1.0f;
    if (agent_type == AgentType::AERIAL)
    {
      return 0.0f;  // Aerial unaffected by traversability
    }

    float total_accident_rate = 0.0f;
    const float dist_interv = sampleStep(map);

    for (size_t i = 1; i < path.size(); ++i) {
      float dx = path[i][0] - path[i - 1][0];
      float dy = path[i][1] - path[i - 1][1];
      float total_dist = std::sqrt(dx * dx + dy * dy);

      for (float s = 0.0f; s < total_dist; s += dist_interv) {
        float x = path[i - 1][0] + s * dx / total_dist;
        float y = path[i - 1][1] + s * dy / total_dist;

        float lambda = (map.getTraversability(x, y, agent_type) == 0)
                           ? lambda_bad_trav
                           : lambda_good_trav;

        // Weight by the arc length of the sample (the last one may be shorter)
        total_accident_rate += lambda * std::min(dist_interv, total_dist - s);
      }
    }

    float survival_prob = std::exp(-total_accident_rate);
    return 1.0f - survival_prob;
  }

  float computeCollisionRate(float dist, float gamma, float d_05) const {
    // Logistic function for collision rate
    return 1.0f / (1.0f + exp(gamma * (dist - d_05)));
  }

  float computeCollisionCost(const GridMap& map,
                             const std::vector<std::vector<float>>& path,
                             AgentType agent_type, float gamma,
                             float d_05) const {
    if (path.empty()) return -1.0f;
    if (agent_type != AgentType::AERIAL)
    {
      return 0.0f;  // Ground unaffected by collision
    }

    float total_accident_rate = 0.0f;
    const float dist_interv = sampleStep(map);

    for (size_t i = 1; i < path.size(); ++i) {
      float dx = path[i][0] - path[i - 1][0];
      float dy = path[i][1] - path[i - 1][1];
      float total_dist = std::sqrt(dx * dx + dy * dy);

      for (float s = 0.0f; s < total_dist; s += dist_interv) {
        float x = path[i - 1][0] + s * dx / total_dist;
        float y = path[i - 1][1] + s * dy / total_dist;

        float dist_to_obstacle = map.getDistance(x, y);
        float lambda = computeCollisionRate(dist_to_obstacle, gamma, d_05);
        // Weight by the arc length of the sample (the last one may be shorter)
        total_accident_rate += lambda * std::min(dist_interv, total_dist - s);
      }
    }

    float survival_prob = std::exp(-total_accident_rate);
    return 1.0f - survival_prob;
  }

  float computeSafetyCost(const GridMap& map,
                          const std::vector<std::vector<float>>& path,
                          AgentType agent_type, float lambda_good_trav,
                          float lambda_bad_trav, float gamma,
                          float d_05) const {
    // Return 0 if no path or trivial path
    if (path.empty()) return -1.0f;

    float total_accident_rate =
        computeAccumulatedRate(map, path, agent_type, lambda_good_trav,
                               lambda_bad_trav, gamma, d_05);

    return safetyCostFromRate(total_accident_rate);
  }

  /**
   * @brief Safety cost 1 - exp(-Lambda) of a path from its integrated
   * accident rate Lambda (computeAccumulatedRate), so that the safety cost and
   * the risk budget share one integration.
   */
  float safetyCostFromRate(float total_accident_rate) const {
    // Poisson survival probability: S(pi) = exp(-Lambda(pi))
    float survival_prob = exp(-total_accident_rate);

    // Safety cost: 1 - S(pi)
    return 1.0f - survival_prob;
  }

  /**
   * @brief Integrated accident rate Lambda(pi) = int_pi lambda dl of a path.
   * @details The probability of traversing the path without accident is
   * exp(-Lambda(pi)). Since Lambda is additive along a route, it is the
   * quantity accumulated by the risk budget. Returns -1 for an empty path.
   */
  float computeAccumulatedRate(const GridMap& map,
                               const std::vector<std::vector<float>>& path,
                               AgentType agent_type, float lambda_good_trav,
                               float lambda_bad_trav, float gamma,
                               float d_05) const {
    if (path.empty()) return -1.0f;

    float total_accident_rate = 0.0f;
    float dist_interv = sampleStep(map);

    for (size_t i = 1; i < path.size(); ++i) {
      float dx = path[i][0] - path[i - 1][0];
      float dy = path[i][1] - path[i - 1][1];
      float total_dist = sqrt(dx * dx + dy * dy);
      float dist_along_path = 0.0f;

      while (dist_along_path < total_dist) {
        float x = path[i - 1][0] + dist_along_path * dx / total_dist;
        float y = path[i - 1][1] + dist_along_path * dy / total_dist;

        float local_rate = 0.0f;

        // Traversability-related accident rate (for ground agents)
        if (agent_type == AgentType::GROUND) {
          if (map.getTraversability(x, y, agent_type) == 0) {
            local_rate += lambda_bad_trav;
          } else {
            local_rate += lambda_good_trav;
          }
        }

        // Collision-related accident rate (for aerial agents)
        if (agent_type == AgentType::AERIAL) {
          float dist_to_obstacle = map.getDistance(x, y);
          local_rate += computeCollisionRate(dist_to_obstacle, gamma, d_05);
        }

        // Weight by the arc length of the sample (the last one may be shorter)
        total_accident_rate +=
            local_rate * std::min(dist_interv, total_dist - dist_along_path);
        dist_along_path += dist_interv;
      }
    }

    return total_accident_rate;
  }

  /**
   * @brief Visits the same sample points used to integrate the accident rates
   * in computeTraversabilityCost / computeCollisionCost / computeSafetyCost.
   * @details For every segment (p_{i-1}, p_i) samples are taken at arc lengths
   * s = 0, step, 2*step, ... < |p_i - p_{i-1}| (identical expressions and float
   * arithmetic as in those functions). Each sample is reported with the
   * arc length it represents, min(step, |segment| - s), so the weights of a
   * path add up to its length, as in the accident integrals above.
   * @param fn Callable fn(float x, float y, float weight).
   */
  template <typename SampleFn>
  void forEachPathSample(const std::vector<std::vector<float>>& path,
                         float step, SampleFn&& fn) const {
    for (size_t i = 1; i < path.size(); ++i) {
      float dx = path[i][0] - path[i - 1][0];
      float dy = path[i][1] - path[i - 1][1];
      float total_dist = std::sqrt(dx * dx + dy * dy);

      for (float s = 0.0f; s < total_dist; s += step) {
        float x = path[i - 1][0] + s * dx / total_dist;
        float y = path[i - 1][1] + s * dy / total_dist;
        fn(x, y, std::min(step, total_dist - s));
      }
    }
  }

  /**
   * @brief Computes model-independent safety metrics of a route.
   * @details The route is sampled every sampleStep(map) m with forEachPathSample
   * (same sample points as the accident probabilities). At each sample:
   *  - difficult terrain: map.getTraversability(x, y, GROUND) == 0, i.e. the
   *    same cells that receive lambda_bad_trav (grid_map_terrain == 1);
   *  - clearance: map.getDistance(x, y), i.e. the same obstacle distance
   *    transform (sdf_map) used by lambda_coll.
   * The final route vertex is also evaluated for the minimum clearance (it is
   * not reached by the half-open per-segment sampling). Metrics are computed
   * for any agent type; which ones are meaningful (terrain for ground,
   * clearance for aerial) is decided by the caller.
   * @param clearance_thresholds Thresholds [m] for the "distance travelled
   * with clearance below threshold" metric (one output per threshold).
   * @return Metrics in meters. For an empty path, length is -1 (like
   * computeDistance) and clearance metrics are NaN.
   */
  RouteGeometryMetrics computeRouteGeometryMetrics(
      const GridMap& map, const std::vector<std::vector<float>>& path,
      const std::vector<float>& clearance_thresholds) const {
    RouteGeometryMetrics m;
    m.clearance_thresholds = clearance_thresholds;
    m.close_dist.assign(clearance_thresholds.size(), 0.0f);
    if (path.empty()) {
      m.length = -1.0f;
      return m;
    }

    double length = 0.0, terrain = 0.0, clearance_integral = 0.0;
    std::vector<double> close(clearance_thresholds.size(), 0.0);
    float min_clearance = std::numeric_limits<float>::infinity();

    forEachPathSample(path, sampleStep(map), [&](float x, float y, float w) {
      length += w;
      if (map.getTraversability(x, y, AgentType::GROUND) == 0.0f) {
        terrain += w;
      }
      float clearance = map.getDistance(x, y);
      min_clearance = std::min(min_clearance, clearance);
      clearance_integral += double(w) * clearance;
      for (size_t t = 0; t < clearance_thresholds.size(); ++t) {
        if (clearance < clearance_thresholds[t]) close[t] += w;
      }
    });

    // Final vertex of the route (zero arc-length weight)
    float last_clearance = map.getDistance(path.back()[0], path.back()[1]);
    min_clearance = std::min(min_clearance, last_clearance);

    m.length = float(length);
    m.difficult_terrain_dist = float(terrain);
    m.min_clearance = min_clearance;
    m.mean_clearance =
        length > 0.0 ? float(clearance_integral / length) : last_clearance;
    for (size_t t = 0; t < close.size(); ++t) m.close_dist[t] = float(close[t]);
    return m;
  }

  std::vector<std::vector<float>> simplifyPath(
      std::vector<std::vector<float>> const& path) const {
    if (path.size() <= 2) {
      return path;  // No simplification needed if there are only two points
    }

    std::vector<std::vector<float>> simplifiedPath;
    simplifiedPath.push_back(path[0]);  // Always keep the start point

    int lastKeptPoint = 0;  // Index of the last kept point

    for (size_t i = 1; i < path.size(); i++) {
      // Check if the next point is visible from the last kept point
      // TODO: Below is not good practice since we are modifying i inside the
      // for
      if (!isVisible(path[lastKeptPoint][0], path[lastKeptPoint][1], path[i][0],
                     path[i][1])) {
        simplifiedPath.push_back(
            path[i - 1]);       // Add the last point if not visible
        lastKeptPoint = i - 1;  // Update the last kept point
      }
    }

    // Always add the last point
    simplifiedPath.push_back(path[path.size() - 1]);

    return simplifiedPath;
  }

  float euclideanDistance(std::vector<float> const& p1,
                          std::vector<float> const& p2) const {
    float dx = p1[0] - p2[0];
    float dy = p1[1] - p2[1];
    return std::sqrt(dx * dx + dy * dy);
  }

  /**
   * @brief Sets the arc-length step [m] used to sample paths in the accident
   * integrals and the geometry metrics. The step used is never coarser than
   * the map resolution; a value <= 0 means the map resolution.
   */
  void setSampleStep(float step) { sample_step_ = step; }

  /** @brief Arc-length sampling step [m] for the given map. */
  float sampleStep(const GridMap& map) const {
    return sample_step_ > 0.0f ? std::min(sample_step_, map.resolution)
                               : map.resolution;
  }

 private:
  float sample_step_ = 0.0f;  // <= 0: map resolution
};

#endif