#include "mr_het_coord/vrpsolver.hpp"

#include <chrono>
#include <limits>
#include <memory>
#include <numeric>

#include "mr_het_coord/utils/thread_pool.hpp"

namespace {
// Logs every improvement of the objective with the elapsed search time
// ("SEARCH <tag> t=<s> obj=<cost>"), to check convergence within the limit.
void addSearchTrace(operations_research::RoutingModel& rm, std::string tag) {
  auto const t0 = std::make_shared<std::chrono::steady_clock::time_point>(
      std::chrono::steady_clock::now());
  auto const best =
      std::make_shared<int64_t>(std::numeric_limits<int64_t>::max());
  rm.AddAtSolutionCallback([&rm, tag, t0, best]() {
    int64_t const obj = rm.CostVar()->Max();
    if (obj >= *best) {
      return;
    }
    *best = obj;
    double const t = std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - *t0)
                         .count();
    std::cout << "SEARCH " << tag << " t=" << t << " obj=" << obj
              << std::endl;
  });
}
}  // namespace

void VRPSolver::distanceFromPathPlanner(
    std::vector<std::vector<float>> const& positions, BasePlanner& path_planner,
    std::vector<std::vector<int64_t>>& distance_matrix,
    std::vector<std::vector<std::vector<std::vector<float>>>>& paths) const {
  distance_matrix = std::vector<std::vector<int64_t>>(
      positions.size(), std::vector<int64_t>(positions.size(), 0));

  paths = std::vector<std::vector<std::vector<std::vector<float>>>>(
      positions.size(),
      std::vector<std::vector<std::vector<float>>>(
          positions.size(), std::vector<std::vector<float>>(0)));

  std::cout << "Start distances" << std::endl;
  // auto start = std::chrono::high_resolution_clock::now();
  // int total = positions.size() * positions.size();
  for (size_t i = 0; i < distance_matrix.size(); ++i) {
    for (size_t j = 0; j <= i; ++j) {
      std::vector<float> position1 = positions[i];
      std::vector<float> position2 = positions[j];

      if (i == j) {
        paths[i][j] = {position1, position2};
        paths[j][i] = {position2, position1};
        distance_matrix[i][j] = 0;
        distance_matrix[j][i] = 0;
        continue;
      }

      // NOTE: Can return an empty path, resulting in -1 distance
      paths[i][j] = path_planner.searchPath(position1, position2, 0.2f);
      paths[j][i] = path_planner.invertPath(paths[i][j]);

      float path_dist = path_planner.computeDistance(paths[i][j]);
      if (path_dist == -1) {
        path_dist = int64_t(IMPOSIBLE_COST);
      }
      distance_matrix[i][j] = int(path_dist * DISTANCE_SCALING);
      distance_matrix[j][i] = distance_matrix[i][j];
    }
  }
  // auto end = std::chrono::high_resolution_clock::now();
  // auto duration =
  //     std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  // std::cout << "############## Time taken on computing distances: "
  //           << duration.count() << " ms" << std::endl;
  makeAsymmetric_(distance_matrix);
}

void VRPSolver::distanceFromPaths(
    const std::vector<std::vector<std::vector<std::vector<float>>>>& paths,
    const BasePlanner& path_planner,
    std::vector<std::vector<int64_t>>& distance_matrix) const {
  distance_matrix = std::vector<std::vector<int64_t>>(
      paths.size(), std::vector<int64_t>(paths.size(), 0));

  std::cout << "Start distances" << std::endl;

  for (size_t i = 0; i < distance_matrix.size(); ++i) {
    for (size_t j = 0; j <= i; ++j) {
      float path_dist = path_planner.computeDistance(paths[i][j]);
      if (path_dist == -1) {
        // The PRM is assumed to be fully connected (its construction fails
        // otherwise), so a missing path between two tasks is an error.
        throw std::runtime_error("No PRM path between tasks " +
                                 std::to_string(i) + " and " +
                                 std::to_string(j));
      }
      distance_matrix[i][j] = int(path_dist * DISTANCE_SCALING);
      distance_matrix[j][i] = distance_matrix[i][j];
    }
  }
  std::cout << "Finish distances" << std::endl;
  // Print distance matrix
  // for (size_t i = 0; i < distance_matrix.size(); ++i) {
  //   for (size_t j = 0; j < distance_matrix.size(); ++j) {
  //     std::cout << "From " << i << " to " << j << ": " << distance_matrix[i][j]
  //               << std::endl;
  //   }
  //   std::cout << std::endl;
  // }
  makeAsymmetric_(distance_matrix);
}

void VRPSolver::uniformCostMatrices(
    std::vector<std::vector<int64_t>> const& distance_matrix, int num_vehicles,
    std::vector<std::vector<std::vector<int64_t>>>& cost_matrices) const {
  cost_matrices = std::vector<std::vector<std::vector<int64_t>>>(
      num_vehicles, std::vector<std::vector<int64_t>>(
                        distance_matrix.size(),
                        std::vector<int64_t>(distance_matrix.size(), 0)));
  // Consider untraversable paths
  for (size_t i = 0; i < distance_matrix.size(); ++i) {
    for (size_t j = 0; j < distance_matrix.size(); ++j) {
      if (distance_matrix[i][j] >= IMPOSIBLE_COST * DISTANCE_SCALING) {
        for (int k = 0; k < num_vehicles; ++k) {
          cost_matrices[k][i][j] = IMPOSIBLE_COST * DISTANCE_SCALING;
        }
      }
    }
  }
  makeAsymmetric_(cost_matrices);
}

void VRPSolver::addCostHeterogeneous_(
    RoutingModel& routing, RoutingIndexManager& manager,
    std::vector<std::vector<int64_t>> const& distance_matrix,
    std::vector<std::vector<std::vector<int64_t>>> const& cost_matrices,
    float cost_scaling, std::vector<float>& velocities,
    std::vector<int>& transit_callback_indeces) const {
  for (size_t vehicle_id = 0; vehicle_id < cost_matrices.size(); ++vehicle_id) {
    int64_t const transit_callback_index_vehicle =
        routing.RegisterTransitCallback(
            [&cost_matrices, &distance_matrix, &manager, vehicle_id,
             cost_scaling, &velocities](int64_t const from_index,
                                        int64_t const to_index) -> int64_t {
              int const from_node = manager.IndexToNode(from_index).value();
              int const to_node = manager.IndexToNode(to_index).value();

              // Remove impossible paths
              if (distance_matrix[from_node][to_node] >=
                      IMPOSIBLE_COST * DISTANCE_SCALING ||
                  cost_matrices[vehicle_id][from_node][to_node] >=
                      IMPOSIBLE_COST * DISTANCE_SCALING) {
                return IMPOSIBLE_COST * DISTANCE_SCALING;
              }

              return int64_t(double(distance_matrix[from_node][to_node]) /
                             velocities[vehicle_id]) +
                     cost_scaling *
                         double(cost_matrices[vehicle_id][from_node][to_node]);
            });

    transit_callback_indeces.push_back(
        transit_callback_index_vehicle);  // For max span

    routing.SetArcCostEvaluatorOfVehicle(transit_callback_index_vehicle,
                                         vehicle_id);
  }
}

void VRPSolver::addMaxSpanConstraint_(
    RoutingModel& routing, int64_t median, int64_t median_cost, int num_nodes,
    int num_vehicles, std::vector<int> transit_callback_indeces) const {
  // std::cout << "Median distance: " << median << std::endl;
  // std::cout << "Median safety cost: " << median_cost << std::endl;
  // Minimize each vehicles' global span
  // Divide by (num_vehicles - 1) to leave slack in the per-vehicle bound; with a
  // single vehicle this would divide by zero, so the divisor is clamped to 1.
  int64_t const divisor = std::max(num_vehicles - 1, 1);
  int64_t est_route_cost = (median * (num_nodes) / divisor) +
                           (median_cost * (num_nodes) / divisor);  // Ideally no added cost
  // std::cout << "Median route cost: " << est_route_cost << std::endl;

  routing.AddDimensionWithVehicleTransits(
      transit_callback_indeces, int64_t{0}, est_route_cost,
      true,         // start cumul to zero
      "Distance");  // Format the name of the vehicle d1, d2, ...
  routing.GetMutableDimension("Distance")->SetGlobalSpanCostCoefficient(100);
}

RoutingSearchParameters VRPSolver::addInitialHeuristic_(
    RoutingIndexManager& manager, RoutingModel& routing,
    int solver_seconds) const {
  // Setting first solution heuristic.
  RoutingSearchParameters search_parameters = DefaultRoutingSearchParameters();
  search_parameters.set_first_solution_strategy(
      FirstSolutionStrategy::PATH_CHEAPEST_ARC);
  search_parameters.set_local_search_metaheuristic(
      LocalSearchMetaheuristic::GUIDED_LOCAL_SEARCH);
  search_parameters.mutable_time_limit()->set_seconds(solver_seconds);

  return search_parameters;
}

int64_t VRPSolver::getMaxDistance_(
    std::vector<std::vector<int64_t>> const& distance_matrix) const {
  int64_t max_distance = 0;
  for (size_t i = 0; i < distance_matrix.size(); ++i) {
    for (size_t j = 0; j < distance_matrix.size(); ++j) {
      if (distance_matrix[i][j] > max_distance &&
          distance_matrix[i][j] != IMPOSIBLE_COST * DISTANCE_SCALING) {
        max_distance = distance_matrix[i][j];
      }
    }
  }
  return max_distance;
}

int64_t VRPSolver::getMaxCost_(
    std::vector<std::vector<std::vector<int64_t>>> const& cost_matrices) const {
  int64_t max_cost = 0;
  for (size_t k = 0; k < cost_matrices.size(); ++k) {
    for (size_t i = 0; i < cost_matrices[k].size(); ++i) {
      for (size_t j = 0; j < cost_matrices[k].size(); ++j) {
        if (cost_matrices[k][i][j] > max_cost &&
            cost_matrices[k][i][j] != IMPOSIBLE_COST * DISTANCE_SCALING) {
          max_cost = cost_matrices[k][i][j];
        }
      }
    }
  }
  return max_cost;
}

std::vector<int64_t> VRPSolver::getMedianCost_(
    std::vector<std::vector<std::vector<int64_t>>> const& cost_matrices) const {

  int64_t high_cost = 0.9 * DISTANCE_SCALING;
  std::vector<int64_t> median_costs;
  for (size_t k = 0; k < cost_matrices.size(); ++k) {
    std::vector<int64_t> costs;
    for (size_t i = 0; i < cost_matrices[k].size(); ++i) {
      for (size_t j = 0; j < cost_matrices[k].size(); ++j) {
        if (cost_matrices[k][i][j] != IMPOSIBLE_COST * DISTANCE_SCALING &&
            cost_matrices[k][i][j] < high_cost) {
          costs.push_back(cost_matrices[k][i][j]);
        }
      }
    }
    if (costs.empty()) {
      median_costs.push_back(
          0);
      continue;
    }
    std::sort(costs.begin(), costs.end());
    size_t size = costs.size();
    if (size % 2 == 0) {
      // Even number of elements
      median_costs.push_back((costs[size / 2 - 1] + costs[size / 2]) / 2);
    } else {
      // Odd number of elements
      median_costs.push_back(costs[size / 2]);
    }
  }
  return median_costs;
}

int64_t VRPSolver::getMedianDistance_(
    std::vector<std::vector<int64_t>> const& distance_matrix) const {
  std::vector<int64_t> distances;
  for (size_t i = 0; i < distance_matrix.size(); ++i) {
    for (size_t j = 0; j < distance_matrix.size(); ++j) {
      if (distance_matrix[i][j] != IMPOSIBLE_COST * DISTANCE_SCALING) {
        distances.push_back(distance_matrix[i][j]);
      }
    }
  }
  if (distances.empty()) {
    return 0;
  }
  std::sort(distances.begin(), distances.end());
  size_t size = distances.size();
  if (size % 2 == 0) {
    // Even number of elements
    return (distances[size / 2 - 1] + distances[size / 2]) / 2;
  } else {
    // Odd number of elements
    return distances[size / 2];
  }
}

void VRPSolver::normalizeDistanceMatrix_(
    std::vector<std::vector<int64_t>>& distance_matrix) const {
  int64_t max_distance = getMaxDistance_(distance_matrix);
  if (max_distance == 0) {
    return;
  }
  double scaling = (double)max_distance / (double)DISTANCE_SCALING;
  // std::cout << "Scaling distance: " << scaling << std::endl;
  for (size_t i = 0; i < distance_matrix.size(); ++i) {
    for (size_t j = 0; j < distance_matrix.size(); ++j) {
      if (distance_matrix[i][j] != IMPOSIBLE_COST * DISTANCE_SCALING) {
        distance_matrix[i][j] = (double)distance_matrix[i][j] / scaling;
      }
    }
  }
}

void VRPSolver::normalizeCostMatrices_(
    std::vector<std::vector<std::vector<int64_t>>>& cost_matrices) const {
  int64_t max_cost = getMaxCost_(cost_matrices);
  if (max_cost == 0) {
    return;
  }
  double scaling =
      (double)max_cost /
      (double)DISTANCE_SCALING;  // Get the scaling without the scaling part
  // std::cout << "Scaling cost: " << scaling << std::endl;
  for (size_t k = 0; k < cost_matrices.size(); ++k) {
    for (size_t i = 0; i < cost_matrices[k].size(); ++i) {
      for (size_t j = 0; j < cost_matrices[k].size(); ++j) {
        if (cost_matrices[k][i][j] != IMPOSIBLE_COST * DISTANCE_SCALING) {
          cost_matrices[k][i][j] = (double)cost_matrices[k][i][j] / scaling;
        }
      }
    }
  }
}

std::vector<std::vector<int64_t>> VRPSolver::solveWithMaxSpan(
    std::vector<std::vector<int64_t>> distance_matrix,
    std::vector<std::vector<std::vector<int64_t>>> cost_matrices,
    float cost_scaling, std::vector<float> velocities, int num_vehicles,
    int depot_idx, int solver_seconds,
    std::vector<int64_t>& resulting_route_costs) const {
  // Init the solver
  const RoutingIndexManager::NodeIndex depot{depot_idx};
  RoutingIndexManager manager(distance_matrix.size(), num_vehicles, depot);
  RoutingModel routing(manager);

  // Normalize matrix so values are comparable
  normalizeDistanceMatrix_(distance_matrix);
  normalizeCostMatrices_(cost_matrices);

  // Get median distance for adding a capacity in MaxSpan
  int64_t median_dist = getMedianDistance_(distance_matrix);

  int64_t max_time_dist = median_dist;
  for (size_t i = 1; i < velocities.size(); ++i) {
    int64_t time = double(median_dist) / velocities[i];
    if (time > max_time_dist) {
      max_time_dist = time;
    }
  }

  std::vector<int64_t> median_costs = getMedianCost_(cost_matrices);

  int64_t max_median_cost = median_costs[0];
  for (size_t i = 1; i < median_costs.size(); ++i) {
    if (median_costs[i] > max_median_cost) {
      max_median_cost = median_costs[i];
    }
  }

  std::vector<int>
      transit_callback_indeces;  // Keep this for adding constraints later
  addCostHeterogeneous_(routing, manager, distance_matrix, cost_matrices,
                        cost_scaling, velocities, transit_callback_indeces);

  addMaxSpanConstraint_(routing, max_time_dist, max_median_cost,
                        distance_matrix.size(), num_vehicles,
                        transit_callback_indeces);

  // Setting first solution heuristic.
  RoutingSearchParameters search_parameters =
      addInitialHeuristic_(manager, routing, solver_seconds);

  // Solve!
  addSearchTrace(routing, "maxspan");
  Assignment const* solution = routing.SolveWithParameters(search_parameters);
  if (solution == nullptr) {
    std::cout << "No solution found for VRP!" << std::endl;
    return {};
  }
  // Print solution on console.
  printSolution_(manager, routing, *solution);
  // Get route costs for the metrics
  getRouteCosts_(manager, routing, *solution, resulting_route_costs);

  return getSolution_(manager, routing, *solution);
}

std::vector<std::vector<int64_t>> VRPSolver::getSolution_(
    RoutingIndexManager const& manager, RoutingModel const& routing,
    Assignment const& solution) const {
  int num_vehicles = routing.vehicles();
  std::vector<std::vector<int64_t>> routes(num_vehicles);
  for (int vehicle_id = 0; vehicle_id < num_vehicles; ++vehicle_id) {
    int64_t index = routing.Start(vehicle_id);
    while (!routing.IsEnd(index)) {
      int const node_index = manager.IndexToNode(index).value();
      index = solution.Value(routing.NextVar(index));
      routes[vehicle_id].push_back(node_index);
    }
  }
  return routes;
}

void VRPSolver::printSolution_(RoutingIndexManager const& manager,
                               RoutingModel const& routing,
                               Assignment const& solution) const {
  int64_t total_cost = 0;
  // int64_t total_load = 0;
  for (int vehicle_id = 0; vehicle_id < routing.vehicles(); ++vehicle_id) {
    int64_t index = routing.Start(vehicle_id);
    LOG(INFO) << "Route for Vehicle " << vehicle_id << ":";
    int64_t route_cost = 0;
    // int64_t route_load = 0;
    std::stringstream route;
    while (!routing.IsEnd(index)) {
      int const node_index = manager.IndexToNode(index).value();
      // route_load += data.demands[node_index];
      route << node_index << " -> ";
      int64_t const previous_index = index;
      index = solution.Value(routing.NextVar(index));
      route_cost = route_cost + routing.GetArcCostForVehicle(
                                    previous_index, index, int64_t{vehicle_id});
    }
    LOG(INFO) << route.str() << manager.IndexToNode(index).value();
    LOG(INFO) << "Cost of the route: " << float(route_cost) << "m";
    total_cost += route_cost;
  }
  LOG(INFO) << "Total cost of all routes: " << total_cost << "m";
  LOG(INFO) << "";
  LOG(INFO) << "Problem solved in " << routing.solver()->wall_time() << "ms";
}

std::vector<int64_t> VRPSolver::getRouteCosts_(
    RoutingIndexManager const& manager, RoutingModel const& routing,
    Assignment const& solution, std::vector<int64_t>& route_costs) const {
  int num_vehicles = routing.vehicles();
  route_costs = std::vector<int64_t>(num_vehicles, 0);
  for (int vehicle_id = 0; vehicle_id < routing.vehicles(); ++vehicle_id) {
    int64_t index = routing.Start(vehicle_id);
    int64_t route_distance = 0;
    while (!routing.IsEnd(index)) {
      int64_t const previous_index = index;
      index = solution.Value(routing.NextVar(index));
      route_distance =
          route_distance + routing.GetArcCostForVehicle(previous_index, index,
                                                        int64_t{vehicle_id});
    }
    route_costs[vehicle_id] = route_distance;
  }
  return route_costs;
}

VRPSolver::RateMatrices VRPSolver::accumulatedRateMatrices(
    GridMap const& grid_map, BasePlanner const& path_planner,
    std::vector<std::vector<std::vector<std::vector<float>>>> const& paths,
    float lambda_good_trav, float lambda_bad_trav, float gamma_collision,
    float d_05_collision) const {
  size_t const n = paths.size();
  RateMatrices rates;
  rates.aerial.assign(n, std::vector<float>(n, -1.0f));
  rates.ground.assign(n, std::vector<float>(n, -1.0f));
  // Integrated along paths[i][j], the path a robot follows from i to j (the
  // sampled integral depends on the direction of travel)
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = 0; j < n; ++j) {
      if (i == j || paths[i][j].empty()) continue;
      rates.aerial[i][j] = path_planner.computeAccumulatedRate(
          grid_map, paths[i][j], AgentType::AERIAL, lambda_good_trav,
          lambda_bad_trav, gamma_collision, d_05_collision);
      rates.ground[i][j] = path_planner.computeAccumulatedRate(
          grid_map, paths[i][j], AgentType::GROUND, lambda_good_trav,
          lambda_bad_trav, gamma_collision, d_05_collision);
    }
  }
  return rates;
}

void VRPSolver::hetPlatformCostMatrices(
    BasePlanner const& path_planner, RateMatrices const& rates,
    std::vector<std::vector<std::vector<std::vector<float>>>> const& paths,
    int num_vehicles, std::vector<AgentType> const& agent_types,
    std::vector<std::vector<std::vector<int64_t>>>& cost_matrices) const {
  size_t const n = paths.size();
  std::vector<std::vector<int64_t>> aerial_cost_matrix(
      n, std::vector<int64_t>(n, 0));
  std::vector<std::vector<int64_t>> ground_cost_matrix(
      n, std::vector<int64_t>(n, 0));
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = 0; j < n; ++j) {
      if (i == j) continue;
      if (paths[i][j].empty()) {  // untraversable paths
        aerial_cost_matrix[i][j] = IMPOSIBLE_COST * DISTANCE_SCALING;
        ground_cost_matrix[i][j] = IMPOSIBLE_COST * DISTANCE_SCALING;
        continue;
      }
      // c_safe = 1 - exp(-Lambda_ij)
      aerial_cost_matrix[i][j] =
          path_planner.safetyCostFromRate(rates.aerial[i][j]) *
          DISTANCE_SCALING;
      ground_cost_matrix[i][j] =
          path_planner.safetyCostFromRate(rates.ground[i][j]) *
          DISTANCE_SCALING;
    }
  }
  cost_matrices.assign(num_vehicles, {});
  for (int k = 0; k < num_vehicles; ++k) {
    cost_matrices[k] = (agent_types[k] == AgentType::AERIAL)
                           ? aerial_cost_matrix
                           : ground_cost_matrix;
  }
  makeAsymmetric_(cost_matrices);
}

void VRPSolver::hazardMatrices(
    RateMatrices const& rates,
    std::vector<std::vector<std::vector<std::vector<float>>>> const& paths,
    int num_vehicles, std::vector<AgentType> const& agent_types,
    std::vector<std::vector<std::vector<int64_t>>>& hazard_matrices) const {
  size_t const n = paths.size();
  std::vector<std::vector<int64_t>> aerial(n, std::vector<int64_t>(n, 0));
  std::vector<std::vector<int64_t>> ground(n, std::vector<int64_t>(n, 0));
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = 0; j < n; ++j) {
      if (i == j) continue;
      if (paths[i][j].empty()) {
        // The PRM is assumed to be fully connected
        throw std::runtime_error("No PRM path between tasks " +
                                 std::to_string(i) + " and " +
                                 std::to_string(j));
      }
      // Rounded up, so the integer risk budget implies P_success >= p_min
      double const rate_aerial = rates.aerial[i][j];
      double const rate_ground = rates.ground[i][j];
      aerial[i][j] = (int64_t)std::ceil(rate_aerial * HAZARD_SCALING);
      ground[i][j] = (int64_t)std::ceil(rate_ground * HAZARD_SCALING);
    }
  }
  hazard_matrices.assign(num_vehicles, {});
  for (int k = 0; k < num_vehicles; ++k) {
    hazard_matrices[k] =
        (agent_types[k] == AgentType::AERIAL) ? aerial : ground;
  }
  makeAsymmetric_(hazard_matrices);  // Returning to the depot is free
}

std::vector<std::vector<int64_t>> VRPSolver::solveWithBudgets(
    std::vector<std::vector<int64_t>> distance_matrix,
    std::vector<std::vector<std::vector<int64_t>>> cost_matrices,
    std::vector<std::vector<std::vector<int64_t>>> const& hazard_matrices,
    float cost_scaling, std::vector<float> velocities, int num_vehicles,
    int depot_idx, int solver_seconds, BudgetParams const& budgets,
    std::vector<int64_t>& resulting_route_costs) const {
  if ((int)budgets.min_success_prob.size() != num_vehicles ||
      (int)velocities.size() != num_vehicles ||
      (int)cost_matrices.size() != num_vehicles ||
      (int)hazard_matrices.size() != num_vehicles) {
    throw std::invalid_argument("Budget inputs do not match num_vehicles");
  }

  int64_t const kImpossible = IMPOSIBLE_COST * DISTANCE_SCALING;
  int const num_nodes = distance_matrix.size();

  const RoutingIndexManager::NodeIndex depot{depot_idx};
  RoutingIndexManager manager(num_nodes, num_vehicles, depot);

  // Raw matrices: distance in m * DISTANCE_SCALING and safety cost c_safe in
  // DISTANCE_SCALING units. They are kept for the budget dimensions.
  std::vector<std::vector<int64_t>> const raw_distance = distance_matrix;
  std::vector<std::vector<std::vector<int64_t>>> const raw_cost = cost_matrices;

  // Scales applied by normalizeDistanceMatrix_ / normalizeCostMatrices_
  double const d_scale =
      getMaxDistance_(raw_distance) / (double)DISTANCE_SCALING;
  double const c_scale = getMaxCost_(raw_cost) / (double)DISTANCE_SCALING;
  normalizeDistanceMatrix_(distance_matrix);
  normalizeCostMatrices_(cost_matrices);

  // Budgets per vehicle
  // Automatic time budget: slack * balanced mission time. The total work is
  // estimated with a nearest-neighbour tour through all tasks from the depot,
  // and split among the robots in proportion to their velocities.
  double nn_length_m = 0.0;
  {
    std::vector<bool> visited(num_nodes, false);
    int current = depot_idx;
    visited[current] = true;
    for (int step = 1; step < num_nodes; ++step) {
      int next = -1;
      int64_t best = std::numeric_limits<int64_t>::max();
      for (int j = 0; j < num_nodes; ++j) {
        if (!visited[j] && raw_distance[current][j] < best) {
          best = raw_distance[current][j];
          next = j;
        }
      }
      if (next < 0) break;
      if (best < kImpossible) nn_length_m += best / (double)DISTANCE_SCALING;
      visited[next] = true;
      current = next;
    }
  }
  double const sum_velocity =
      std::accumulate(velocities.begin(), velocities.end(), 0.0);
  double const auto_time_s =
      budgets.time_budget_slack * nn_length_m / sum_velocity;
  std::cout << "Automatic time budget: nearest-neighbour tour " << nn_length_m
            << " m, balanced time " << nn_length_m / sum_velocity
            << " s, slack " << budgets.time_budget_slack << std::endl;

  std::vector<double> time_budget(num_vehicles), risk_budget(num_vehicles);
  for (int k = 0; k < num_vehicles; ++k) {
    bool const has_time = k < (int)budgets.time_budget_s.size() &&
                          budgets.time_budget_s[k] > 0.0;
    time_budget[k] = has_time ? budgets.time_budget_s[k] : auto_time_s;
    double const p = budgets.min_success_prob[k];
    if (!(p > 0.0 && p < 1.0)) {
      throw std::invalid_argument("min_success_prob must be in (0, 1)");
    }
    // Risk budget: Lambda_k <= -ln p, i.e. P_success(R_k) >= p
    // (Proposition 1); the accumulated safety cost S_k <= Lambda_k
    risk_budget[k] = -std::log(p);
    std::cout << "Vehicle " << k << ": time budget " << time_budget[k]
              << " s" << (has_time ? "" : " (automatic)")
              << ", min success probability " << p << std::endl;
  }

  // Travel time of an arc for vehicle k [s]
  auto travel_time_s = [&raw_distance, &velocities](int i, int j, int k) {
    return (double(raw_distance[i][j]) / DISTANCE_SCALING) / velocities[k];
  };

  // Span capacity implied by the budgets: sum d_norm / v_k = T_k * DS /
  // d_scale <= T^k * DS / d_scale and sum c_norm = S_k * DS / c_scale <=
  // R^k * DS / c_scale.
  std::vector<int64_t> span_caps(num_vehicles);
  for (int k = 0; k < num_vehicles; ++k) {
    double cap = 0.0;
    if (d_scale > 0.0) cap += time_budget[k] * DISTANCE_SCALING / d_scale;
    if (c_scale > 0.0) {
      cap += cost_scaling * risk_budget[k] * DISTANCE_SCALING / c_scale;
    }
    // Slack for the integer rounding of the transits
    span_caps[k] = (int64_t)std::ceil(1.01 * cap) + num_nodes;
  }

  // Budget dimensions and their capacities per vehicle
  // The integer transits are rounded up and the capacities down, so the
  // integer constraints imply the real ones.
  std::vector<std::string> const budget_dims{"Time", "Risk"};
  std::vector<int64_t> time_caps(num_vehicles), risk_caps(num_vehicles);
  for (int k = 0; k < num_vehicles; ++k) {
    time_caps[k] = (int64_t)std::floor(time_budget[k] * TIME_SCALING);
    risk_caps[k] = (int64_t)std::floor(risk_budget[k] * HAZARD_SCALING);
  }
  std::vector<std::vector<int64_t>> const budget_caps{time_caps, risk_caps};

  // Builds the model on rm: the objective of solveWithMaxSpan (arc costs +
  // global span of the combined cost) and the budget dimensions. With
  // soft = false the budgets are capacities (the formulation). With
  // soft = true they are soft upper bounds with a large penalty per unit of
  // excess; this relaxation is only used to find a first route set within the
  // budgets (see below).
  int64_t const kSoftCap = kImpossible - 1;  // Still forbids impossible arcs
  int64_t const kSoftPenalty = 100000;
  auto build = [&](RoutingModel& rm, bool soft) {
    std::vector<int> combined_cbs;
    addCostHeterogeneous_(rm, manager, distance_matrix, cost_matrices,
                          cost_scaling, velocities, combined_cbs);
    rm.AddDimensionWithVehicleTransitAndCapacity(
        combined_cbs, 0,
        soft ? std::vector<int64_t>(num_vehicles, kSoftCap) : span_caps, true,
        "Distance");
    rm.GetMutableDimension("Distance")->SetGlobalSpanCostCoefficient(100);

    std::vector<std::vector<int>> cbs(budget_dims.size());
    for (int k = 0; k < num_vehicles; ++k) {
      cbs[0].push_back(rm.RegisterTransitCallback(
          [&manager, &raw_distance, travel_time_s, k, kImpossible](
              int64_t const from_index, int64_t const to_index) -> int64_t {
            int const i = manager.IndexToNode(from_index).value();
            int const j = manager.IndexToNode(to_index).value();
            if (raw_distance[i][j] >= kImpossible) return kImpossible;
            return (int64_t)std::ceil(travel_time_s(i, j, k) * TIME_SCALING);
          }));
      cbs[1].push_back(rm.RegisterTransitCallback(
          [&manager, &hazard_matrices, k](int64_t const from_index,
                                          int64_t const to_index) -> int64_t {
            int const i = manager.IndexToNode(from_index).value();
            int const j = manager.IndexToNode(to_index).value();
            return hazard_matrices[k][i][j];
          }));
    }
    for (size_t d = 0; d < budget_dims.size(); ++d) {
      rm.AddDimensionWithVehicleTransitAndCapacity(
          cbs[d], 0,
          soft ? std::vector<int64_t>(num_vehicles, kSoftCap) : budget_caps[d],
          true, budget_dims[d]);
      if (soft) {
        RoutingDimension* dim = rm.GetMutableDimension(budget_dims[d]);
        for (int k = 0; k < num_vehicles; ++k) {
          dim->SetCumulVarSoftUpperBound(rm.End(k), budget_caps[d][k],
                                         kSoftPenalty);
        }
      }
    }
  };

  // Diagnostic only (does not change the model). Every task is entered once
  // by some vehicle, so the team uses, in units of a vehicle's budget, at
  // least the sum over tasks of the cheapest incoming arc (over predecessors
  // and vehicles). If this exceeds the number of vehicles, no route set can
  // satisfy the budgets.
  {
    double lb_time = 0.0, lb_risk = 0.0;
    for (int j = 0; j < num_nodes; ++j) {
      if (j == depot_idx) continue;
      double best_time = HUGE_VAL, best_risk = HUGE_VAL;
      for (int k = 0; k < num_vehicles; ++k) {
        for (int i = 0; i < num_nodes; ++i) {
          if (i == j || raw_distance[i][j] >= kImpossible ||
              raw_cost[k][i][j] >= kImpossible) {
            continue;
          }
          best_time = std::min(best_time,
                               travel_time_s(i, j, k) / time_budget[k]);
          best_risk = std::min(best_risk, hazard_matrices[k][i][j] /
                                              (double)HAZARD_SCALING /
                                              risk_budget[k]);
        }
      }
      lb_time += best_time;
      lb_risk += best_risk;
    }
    std::cout << "BUDGET lower bound: the team needs at least " << lb_time
              << " time budgets and " << lb_risk << " risk budgets (it has "
              << num_vehicles << ")" << std::endl;
  }

  // Reachability (proof of infeasibility). A route that visits task j reaches
  // it from the depot through a sequence of arcs, so its accumulated risk
  // (time) is at least the least-risk (least-time) path cost from the depot
  // to j, with the same integer arc costs as the budget dimensions. If, for
  // every vehicle, the least-risk or the least-time path to j exceeds the
  // vehicle's budget, no route set visits j within the budgets: the mission
  // is infeasible and the solver is not run.
  {
    auto shortest = [&](auto const& arc) {
      int64_t const inf = std::numeric_limits<int64_t>::max() / 4;
      std::vector<int64_t> dist(num_nodes, inf);
      std::vector<bool> done(num_nodes, false);
      dist[depot_idx] = 0;
      for (int it = 0; it < num_nodes; ++it) {
        int u = -1;
        for (int v = 0; v < num_nodes; ++v) {
          if (!done[v] && (u < 0 || dist[v] < dist[u])) u = v;
        }
        if (u < 0 || dist[u] >= inf) break;
        done[u] = true;
        for (int v = 0; v < num_nodes; ++v) {
          if (v == u || v == depot_idx || raw_distance[u][v] >= kImpossible) continue;
          int64_t const w = arc(u, v);
          if (w >= kImpossible) continue;
          dist[v] = std::min(dist[v], dist[u] + w);
        }
      }
      return dist;
    };
    std::vector<bool> reachable(num_nodes, false);
    std::vector<double> best_frac(num_nodes, HUGE_VAL);  // min over vehicles
    for (int k = 0; k < num_vehicles; ++k) {
      auto const dr = shortest([&](int i, int j) { return hazard_matrices[k][i][j]; });
      auto const dt = shortest([&](int i, int j) {
        return (int64_t)std::ceil(travel_time_s(i, j, k) * TIME_SCALING);
      });
      for (int j = 0; j < num_nodes; ++j) {
        if (j == depot_idx) continue;
        double const fr = double(dr[j]) / double(budget_caps[1][k]);
        double const ft = double(dt[j]) / double(budget_caps[0][k]);
        best_frac[j] = std::min(best_frac[j], std::max(fr, ft));
        if (dr[j] <= budget_caps[1][k] && dt[j] <= budget_caps[0][k]) {
          reachable[j] = true;
        }
      }
    }
    int n_unreachable = 0, example = -1;
    for (int j = 0; j < num_nodes; ++j) {
      if (j != depot_idx && !reachable[j]) {
        ++n_unreachable;
        if (example < 0 || best_frac[j] > best_frac[example]) example = j;
      }
    }
    if (n_unreachable > 0) {
      std::cout << "BUDGET reachability: " << n_unreachable
                << " tasks cannot be reached within the budgets of any vehicle"
                << " (e.g. task " << example << " needs at least "
                << best_frac[example] << " budgets)" << std::endl;
      std::cout << "No solution satisfies the budgets! Proven infeasible by "
                   "reachability"
                << std::endl;
      return {};
    }
    std::cout << "BUDGET reachability: every task can be reached within the "
                 "budgets of some vehicle"
              << std::endl;

    // Pairwise conflicts (proof of infeasibility). Tasks j and l conflict if
    // no vehicle can visit both within its budgets: for each vehicle and
    // order (j then l, or l then j), the least-risk (least-time) path from
    // the depot to the first task plus the least-risk (least-time) path
    // between the two tasks exceeds the budget. These are lower bounds on
    // the risk (time) of any route visiting both, so a set of pairwise
    // conflicting tasks needs one vehicle per task. A clique of the conflict
    // graph larger than the number of vehicles proves infeasibility.
    int64_t const inf = std::numeric_limits<int64_t>::max() / 4;
    auto all_pairs = [&](auto const& arc) {
      std::vector<std::vector<int64_t>> d(num_nodes,
                                          std::vector<int64_t>(num_nodes, inf));
      for (int i = 0; i < num_nodes; ++i) {
        if (i == depot_idx) continue;
        d[i][i] = 0;
        for (int j = 0; j < num_nodes; ++j) {
          if (j == i || j == depot_idx || raw_distance[i][j] >= kImpossible) continue;
          int64_t const w = arc(i, j);
          if (w < kImpossible) d[i][j] = w;
        }
      }
      for (int m = 0; m < num_nodes; ++m) {  // Floyd-Warshall without the depot
        if (m == depot_idx) continue;
        for (int i = 0; i < num_nodes; ++i) {
          if (d[i][m] >= inf) continue;
          for (int j = 0; j < num_nodes; ++j) {
            if (d[m][j] < inf && d[i][m] + d[m][j] < d[i][j]) d[i][j] = d[i][m] + d[m][j];
          }
        }
      }
      return d;
    };
    // can_share[j][l]: some vehicle can visit j and l, in some order
    std::vector<std::vector<bool>> can_share(num_nodes, std::vector<bool>(num_nodes, false));
    for (int k = 0; k < num_vehicles; ++k) {
      auto const r_arc = [&](int i, int j) { return hazard_matrices[k][i][j]; };
      auto const t_arc = [&](int i, int j) {
        return (int64_t)std::ceil(travel_time_s(i, j, k) * TIME_SCALING);
      };
      auto const dr = shortest(r_arc), dt = shortest(t_arc);
      auto const rr = all_pairs(r_arc), tt = all_pairs(t_arc);
      int64_t const cap_r = budget_caps[1][k], cap_t = budget_caps[0][k];
      for (int j = 0; j < num_nodes; ++j) {
        if (j == depot_idx) continue;
        for (int l = j + 1; l < num_nodes; ++l) {
          if (l == depot_idx || can_share[j][l]) continue;
          bool const jl = dr[j] + rr[j][l] <= cap_r && dt[j] + tt[j][l] <= cap_t;
          bool const lj = dr[l] + rr[l][j] <= cap_r && dt[l] + tt[l][j] <= cap_t;
          if (jl || lj) can_share[j][l] = can_share[l][j] = true;
        }
      }
    }
    // Largest clique found greedily from every seed (a lower bound on the
    // maximum clique, enough for the proof)
    std::vector<int> degree(num_nodes, 0);
    for (int j = 0; j < num_nodes; ++j) {
      if (j == depot_idx) continue;
      for (int l = 0; l < num_nodes; ++l) {
        if (l != j && l != depot_idx && !can_share[j][l]) ++degree[j];
      }
    }
    std::vector<int> best_clique;
    for (int seed = 0; seed < num_nodes; ++seed) {
      if (seed == depot_idx || degree[seed] + 1 <= (int)best_clique.size()) continue;
      std::vector<int> cand;
      for (int l = 0; l < num_nodes; ++l) {
        if (l != seed && l != depot_idx && !can_share[seed][l]) cand.push_back(l);
      }
      std::sort(cand.begin(), cand.end(), [&](int a, int b) { return degree[a] > degree[b]; });
      std::vector<int> clique = {seed};
      for (int c : cand) {
        bool ok = true;
        for (int q : clique) {
          if (can_share[c][q]) { ok = false; break; }
        }
        if (ok) clique.push_back(c);
      }
      if (clique.size() > best_clique.size()) best_clique = clique;
    }
    std::cout << "BUDGET conflicts: " << best_clique.size()
              << " tasks need one vehicle each (it has " << num_vehicles << ")"
              << std::endl;
    if ((int)best_clique.size() > num_vehicles) {
      std::cout << "No solution satisfies the budgets! Proven infeasible by "
                   "pairwise conflicts"
                << std::endl;
      return {};
    }
  }

  // The first solution heuristics of OR-Tools rarely find a route set within
  // tight budgets, even when one exists (ROUTING_FAIL / FAIL_TIMEOUT, so the
  // local search never starts). Hence two phases sharing the time limit:
  //  1. The relaxation with soft budgets (same objective + penalized excess),
  //     for half of the limit (at most phase1_max_seconds if > 0). If its best
  //     route set has no excess, it satisfies the budgets.
  //  2. The model with hard budgets (the formulation), starting from it, for
  //     the rest of the limit.
  int phase1_s = std::max(1, solver_seconds / 2);
  if (budgets.phase1_max_seconds > 0) {
    phase1_s = std::min(phase1_s, budgets.phase1_max_seconds);
  }
  std::cout << "BUDGET search two_phase: phase 1 up to " << phase1_s << " s"
            << std::endl;
  auto const t_search = std::chrono::steady_clock::now();

  std::vector<std::vector<int64_t>> start_routes;  // Indices, no start/end
  {
    RoutingModel relaxed(manager);
    build(relaxed, true);
    addSearchTrace(relaxed, "phase1");
    RoutingSearchParameters const params =
        addInitialHeuristic_(manager, relaxed, phase1_s);
    Assignment const* sol = relaxed.SolveWithParameters(params);
    if (sol == nullptr) {
      std::cout << "BUDGET phase 1 (soft budgets): no route set found"
                << std::endl;
    } else {
      double max_excess = 0.0;  // Relative to the budget
      for (size_t d = 0; d < budget_dims.size(); ++d) {
        RoutingDimension const& dim = relaxed.GetDimensionOrDie(budget_dims[d]);
        double dim_excess = 0.0;
        for (int k = 0; k < num_vehicles; ++k) {
          int64_t const used = sol->Value(dim.CumulVar(relaxed.End(k)));
          double const e =
              double(used - budget_caps[d][k]) / double(budget_caps[d][k]);
          dim_excess = std::max(dim_excess, e);
          if (e > 0.0) {
            std::cout << "BUDGET phase 1: vehicle " << k << " exceeds the "
                      << budget_dims[d] << " budget by " << e * 100.0 << " %"
                      << std::endl;
          }
        }
        max_excess = std::max(max_excess, dim_excess);
      }
      std::cout << "BUDGET phase 1 (soft budgets): max excess over a budget "
                << max_excess * 100.0 << " %" << std::endl;
      if (max_excess <= 0.0) {
        start_routes.assign(num_vehicles, {});
        for (int k = 0; k < num_vehicles; ++k) {
          int64_t index = sol->Value(relaxed.NextVar(relaxed.Start(k)));
          while (!relaxed.IsEnd(index)) {
            start_routes[k].push_back(index);
            index = sol->Value(relaxed.NextVar(index));
          }
        }
      }
    }
  }

  RoutingModel routing(manager);
  build(routing, false);
  addSearchTrace(routing, "phase2");
  // Phase 2 gets the rest of the time limit (at least 1 s)
  double const phase2_s =
      std::max(1.0, solver_seconds - std::chrono::duration<double>(
                                         std::chrono::steady_clock::now() -
                                         t_search)
                                         .count());
  RoutingSearchParameters search_parameters =
      addInitialHeuristic_(manager, routing, 0);
  search_parameters.mutable_time_limit()->set_seconds(int64_t(phase2_s));
  search_parameters.mutable_time_limit()->set_nanos(
      int32_t((phase2_s - int64_t(phase2_s)) * 1e9));
  std::cout << "BUDGET phase 2: " << phase2_s << " s" << std::endl;
  Assignment const* solution = nullptr;
  if (!start_routes.empty()) {
    routing.CloseModelWithParameters(search_parameters);
    Assignment const* start =
        routing.ReadAssignmentFromRoutes(start_routes, true);
    if (start == nullptr) {
      std::cout << "BUDGET phase 2: phase 1 routes rejected, solving from "
                   "scratch"
                << std::endl;
      solution = routing.SolveWithParameters(search_parameters);
    } else {
      solution =
          routing.SolveFromAssignmentWithParameters(start, search_parameters);
    }
  } else {
    // Phase 1 ended with some excess: the hard model may still find a
    // route set from scratch in the remaining time.
    std::cout << "BUDGET phase 2: solving the hard model from scratch"
              << std::endl;
    solution = routing.SolveWithParameters(search_parameters);
  }
  if (solution == nullptr) {
    std::cout << "No solution satisfies the budgets!" << std::endl;
    return {};
  }

  // Report the use of the budgets
  for (int k = 0; k < num_vehicles; ++k) {
    int64_t const end = routing.End(k);
    double const t =
        solution->Value(routing.GetDimensionOrDie("Time").CumulVar(end)) /
        (double)TIME_SCALING;
    double const lambda =
        solution->Value(routing.GetDimensionOrDie("Risk").CumulVar(end)) /
        (double)HAZARD_SCALING;
    std::cout << "BUDGET vehicle " << k << ": time " << t << " / "
              << time_budget[k] << " s, P_success " << std::exp(-lambda)
              << " >= " << budgets.min_success_prob[k] << std::endl;
  }

  printSolution_(manager, routing, *solution);
  getRouteCosts_(manager, routing, *solution, resulting_route_costs);
  return getSolution_(manager, routing, *solution);
}
