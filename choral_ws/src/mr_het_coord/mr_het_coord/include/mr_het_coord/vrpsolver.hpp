#ifndef MR_HET_COORD_VRPSOLVER_HPP
#define MR_HET_COORD_VRPSOLVER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "google/protobuf/duration.pb.h"
#include "mr_het_coord/planners/base_planner.hpp"
#include "ortools/constraint_solver/routing.h"
#include "ortools/constraint_solver/routing_enums.pb.h"
#include "ortools/constraint_solver/routing_index_manager.h"
#include "ortools/constraint_solver/routing_parameters.h"

using namespace operations_research;

class VRPSolver {
 public:
  VRPSolver() {};
  // Scale of the integer hazard matrices (Lambda_ij * hazardScaling())
  static constexpr int64_t hazardScaling() { return HAZARD_SCALING; }

  /**
   * Computes the distance matrix and paths between all positions using the
   * provided path planner.
   *
   * For each pair of positions, this function calculates the path using the
   * path planner and computes the path distance. If the path cannot be found,
   * the function approximates the distance using the Euclidean distance and
   * applies a scaling factor. The distance matrix is made asymmetric by setting
   * the arcs to the depot to 0.
   *
   * @param positions The list of positions as (x, y) coordinates.
   * @param path_planner The path planner used to compute paths and distances.
   * @param[out] distance_matrix The computed distance matrix.
   * @param[out] paths A 4D vector representing paths between each pair of
   * positions.
   */
  void distanceFromPathPlanner(
      std::vector<std::vector<float>> const& positions,
      BasePlanner& path_planner,
      std::vector<std::vector<int64_t>>& distance_matrix,
      std::vector<std::vector<std::vector<std::vector<float>>>>& paths) const;

  void distanceFromPaths(
      const std::vector<std::vector<std::vector<std::vector<float>>>>& paths,
      const BasePlanner& path_planner,
      std::vector<std::vector<int64_t>>& distance_matrix) const;

  void uniformCostMatrices(
      std::vector<std::vector<int64_t>> const& distance_matrix,
      int num_vehicles,
      std::vector<std::vector<std::vector<int64_t>>>& cost_matrices) const;

  std::vector<std::vector<int64_t>> solveWithMaxSpan(
      std::vector<std::vector<int64_t>> distance_matrix,
      std::vector<std::vector<std::vector<int64_t>>> cost_matrices,
      float cost_scaling, std::vector<float> velocities, int num_vehicles,
      int depot_idx, int solver_seconds,
      std::vector<int64_t>& resulting_route_distances) const;

  /**
   * @brief Time and risk budgets per robot (see solveWithBudgets).
   * @param time_budget_s Time budget T^k [s] per vehicle. A value <= 0 uses
   *        the automatic budget T^k = s * L_NN / sum_k v_k, i.e., the
   *        balanced mission time estimated from the length L_NN of a
   *        nearest-neighbour tour through all tasks from the depot, split
   *        among the robots in proportion to their velocities, times the
   *        slack s = time_budget_slack.
   * @param min_success_prob Minimum probability p^k of completing the route
   *        without accident, per vehicle, in (0, 1).
   * @param phase1_max_seconds Upper bound on the duration of phase 1 of the
   *        search [s] (0: half of the time limit); phase 2 gets the rest.
   */
  struct BudgetParams {
    std::vector<double> time_budget_s;
    std::vector<double> min_success_prob;
    double time_budget_slack = 3.0;
    int phase1_max_seconds = 0;
  };

  /** @brief Integrated accident rate Lambda_ij of every path, per robot type. */
  struct RateMatrices {
    std::vector<std::vector<float>> aerial;
    std::vector<std::vector<float>> ground;
  };

  /**
   * @brief Integrates the accident rate once along every path paths[i][j]
   * (direction of travel), for both robot types. Entries of empty paths and
   * of the diagonal are -1.
   */
  RateMatrices accumulatedRateMatrices(
      GridMap const& grid_map, BasePlanner const& path_planner,
      std::vector<std::vector<std::vector<std::vector<float>>>> const& paths,
      float lambda_good_trav, float lambda_bad_trav, float gamma_collision,
      float d_05_collision) const;

  /**
   * @brief Cost matrix of each vehicle (safety cost c_safe = 1 - exp(-Lambda_ij)),
   * from the integrated rates of accumulatedRateMatrices.
   */
  void hetPlatformCostMatrices(
      BasePlanner const& path_planner, RateMatrices const& rates,
      std::vector<std::vector<std::vector<std::vector<float>>>> const& paths,
      int num_vehicles, std::vector<AgentType> const& agent_types,
      std::vector<std::vector<std::vector<int64_t>>>& cost_matrices) const;

  /**
   * @brief Integrated accident rate Lambda_ij of every path, per vehicle,
   * scaled by HAZARD_SCALING (rounded up), from accumulatedRateMatrices.
   * Returning to the depot is free.
   */
  void hazardMatrices(
      RateMatrices const& rates,
      std::vector<std::vector<std::vector<std::vector<float>>>> const& paths,
      int num_vehicles, std::vector<AgentType> const& agent_types,
      std::vector<std::vector<std::vector<int64_t>>>& hazard_matrices) const;

  /**
   * @brief Same objective as solveWithMaxSpan (arc costs + global span of the
   * combined cost), with time and risk budgets per robot.
   * @details Time dimension (sum of d_ij / v_k <= T^k) and Risk dimension
   * (sum of Lambda_ij <= -ln p^k, i.e. P_success(R_k) >= p^k). The capacity
   * of the span dimension is the one implied by the budgets,
   * C^k = T^k + alpha * R^k (in normalized units), so it never restricts the
   * solution further.
   * The time limit is split in two phases: the first one solves the same
   * model with the budgets as penalized soft bounds to find a route set
   * within the budgets (OR-Tools' first solution heuristics usually fail on
   * tight budgets); the second one solves the model with hard budgets from
   * that route set.
   * @return Empty if no route set satisfies the budgets within the time limit.
   */
  std::vector<std::vector<int64_t>> solveWithBudgets(
      std::vector<std::vector<int64_t>> distance_matrix,
      std::vector<std::vector<std::vector<int64_t>>> cost_matrices,
      std::vector<std::vector<std::vector<int64_t>>> const& hazard_matrices,
      float cost_scaling, std::vector<float> velocities, int num_vehicles,
      int depot_idx, int solver_seconds, BudgetParams const& budgets,
      std::vector<int64_t>& resulting_route_costs) const;

  std::vector<std::vector<int64_t>> getSolution_(
      RoutingIndexManager const& manager, RoutingModel const& routing,
      Assignment const& solution) const;

  void printSolution_(RoutingIndexManager const& manager,
                      RoutingModel const& routing,
                      Assignment const& solution) const;

  std::vector<int64_t> getRouteCosts_(RoutingIndexManager const& manager,
                                      RoutingModel const& routing,
                                      Assignment const& solution,
                                      std::vector<int64_t>& route_costs) const;

 private:
  static constexpr int64_t DISTANCE_SCALING =
      1e4;  // For converting everything to integer
  static constexpr int64_t IMPOSIBLE_COST =
      1e10;  // As a prohibitive value that can also be converted to double
  static constexpr int64_t HAZARD_SCALING = 1e6;  // Lambda_ij to integer
  static constexpr int64_t TIME_SCALING = 100;    // Seconds to integer (cs)

  void makeAsymmetric_(std::vector<std::vector<int64_t>> &matrix) const {
    for (size_t i = 0; i < matrix.size(); ++i) {
      matrix[i][0] = 0;  // Going from any node to the virtual depot is free
    }
  }

  void makeAsymmetric_(
      std::vector<std::vector<std::vector<int64_t>>> &matrix) const {
    for (size_t k = 0; k < matrix.size(); ++k) {
      for (size_t i = 0; i < matrix[k].size(); ++i) {
        matrix[k][i][0] =
            0;  // Going from any node to the virtual depot is free
      }
    }
  }

  int64_t getMedianDistance_(
      std::vector<std::vector<int64_t>> const& distance_matrix) const;

  std::vector<int64_t> getMedianCost_(
      std::vector<std::vector<std::vector<int64_t>>> const& cost_matrices)
      const;

  int64_t getMaxDistance_(
      std::vector<std::vector<int64_t>> const& distance_matrix) const;

  int64_t getMaxCost_(std::vector<std::vector<std::vector<int64_t>>> const&
                          cost_matrices) const;

  void normalizeDistanceMatrix_(
      std::vector<std::vector<int64_t>>& distance_matrix) const;

  void normalizeCostMatrices_(
      std::vector<std::vector<std::vector<int64_t>>>& cost_matrices) const;

  void addCostHeterogeneous_(
      RoutingModel& routing, RoutingIndexManager& manager,
      const std::vector<std::vector<int64_t>>& distance_matrix,
      const std::vector<std::vector<std::vector<int64_t>>>& cost_matrices,
      float cost_scaling, std::vector<float>& velocities,
      std::vector<int>& transit_callback_indeces) const;

  void addMaxSpanConstraint_(RoutingModel& routing, int64_t median_dist,
                             int64_t median_cost, int num_nodes, int num_vehicles,
                             std::vector<int> transit_callback_indeces) const;

  RoutingSearchParameters addInitialHeuristic_(RoutingIndexManager& manager,
                                               RoutingModel& routing,
                                               int solver_time) const;
};

#endif