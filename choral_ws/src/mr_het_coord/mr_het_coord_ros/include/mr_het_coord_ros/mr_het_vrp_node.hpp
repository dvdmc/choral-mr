#ifndef MR_HET_COORD_ROS_VRP_NODE_HPP
#define MR_HET_COORD_ROS_VRP_NODE_HPP

#include <cstdint>
#include <memory>
#include <random>
#include <sstream>
#include <vector>

#include "mr_het_coord/map/map.hpp"
#include "mr_het_coord/planners/base_planner.hpp"
#include "mr_het_coord/planners/graph/prm.hpp"
#include "mr_het_coord/planners/map/rrt_star.hpp"
#include "mr_het_coord/utils/csv_writer.hpp"
#include "mr_het_coord/vrpsolver.hpp"
#include "mr_het_coord_ros/msg/vrp_solution.hpp"
#include "mr_het_coord_ros/utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "visualization_msgs/msg/marker_array.hpp"

struct ResultExp {
  int64_t exp_id;
  std::string method;
  std::string map;
  int rnd_seed;
  std::vector<float> route_total_cost;
  std::vector<float> route_cost_distance;
  std::vector<float> route_cost_time;
  std::vector<float> route_cost_traversability;
  std::vector<float> route_cost_collision;
  std::vector<float> route_cost_safety;
  // Model-independent (geometry-only) safety metrics [m], see
  // BasePlanner::computeRouteGeometryMetrics
  std::vector<float> route_difficult_terrain_dist;
  std::vector<float> route_min_clearance;
  std::vector<float> route_mean_clearance;
  std::vector<float> route_close_dist_th1;
  std::vector<float> route_close_dist_th2;
};

class MRVRPNode : public rclcpp::Node {
 public:
  MRVRPNode();
  ~MRVRPNode();

 private:
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_tasks_;
  rclcpp::Publisher<mr_het_coord_ros::msg::VrpSolution>::SharedPtr pub_vrp_sol_;

  rclcpp::TimerBase::SharedPtr pub_timer_;

  int num_vehicles_;
  std::vector<float> velocities_;
  std::vector<std::string> agent_types_str_;
  std::vector<AgentType> agent_types_;
  float step_size_;
  float path_sample_step_ = 0.0f;  // See BasePlanner::setSampleStep (0: map resolution)
  // Integrated accident rates of the last het. cost matrices, reused by the
  // risk budget (one integration per path)
  VRPSolver::RateMatrices rates_;
  float safety_distance_;
  std::string map_name_;
  float cost_scaling_;
  float lambda_good_trav_;
  float lambda_bad_trav_;
  float gamma_collision_;
  float d_05_collision_;
  // Clearance thresholds [m] for the geometry-only "distance with clearance
  // below threshold" metric (params eval_clearance_threshold{,_2}; <= 0 means
  // default: d_05_collision and 2 * d_05_collision respectively)
  float eval_clearance_th1_;
  float eval_clearance_th2_;
  int solver_seconds_;
  bool fixed_random_seed_;
  // Budgets for the Het. method: "two" (time and risk budgets per robot, the
  // formulation of the paper) or "none" (min-max objective without budgets).
  // Per platform type: time budget [s] (<= 0 -> automatic) and min. success
  // probability.
  std::string budget_mode_;
  double time_budget_aerial_s_;
  double time_budget_ground_s_;
  int phase1_max_seconds_ = 0;  // BudgetParams::phase1_max_seconds
  double task_marker_scale_ = 0.015;  // task label size, fraction of the map width
  double time_budget_slack_;  // Slack s of the automatic time budget
  double min_success_prob_aerial_;
  double min_success_prob_ground_;
  // Shut down the node after the experiments (batch runs)
  bool exit_when_done_;
  // Run the Hom. method (set false when only Het. variants are evaluated)
  bool run_hom_;
  int rnd_seed_;
  std::mt19937 rng_;
  int64_t experiment_id_;

  std::string paths_filename_;
  std::string plan_filename_{"none"};
  std::string results_path_;
  std::string tasks_filename_;
  std::vector<double> depot_position_;
  std::shared_ptr<GridMap> map_;
  std::string global_frame_;
  std::vector<std::vector<float>> tasks_;
  std::shared_ptr<BasePlanner> path_planner_;
  std::vector<std::vector<std::vector<float>>> path_, hom_path_, het_path_;
  std::vector<std::vector<std::vector<float>>> astar_tree_;

  void readROSParameters();

  std::vector<std::vector<float>> readTasksFromFile(std::string const &filename) const;

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  // visualization

  visualization_msgs::msg::MarkerArray createTasksMarkers(
      std::vector<std::vector<float>> const &tasks, float const &scale) const;

  visualization_msgs::msg::MarkerArray createPathsMarkers(
      std::vector<std::vector<std::vector<float>>> const &paths,
      float const &scale, std::string const &ns,
      const float &height = 0.1f) const;

  visualization_msgs::msg::MarkerArray createTreeMarkers(
      std::vector<std::vector<std::vector<float>>> const &edges,
      float const &scale, std::string const &ns) const;

  void removeAllMarkers() const;
  void pubTimerCallback();

  void savePath(std::vector<std::vector<std::vector<float>>> const &positions,
                std::string const &filename) const;

  void savePaths(
      const std::vector<std::vector<std::vector<std::vector<float>>>> &paths,
      std::string const &filename) const;

  void readPaths(
      std::string const &filename,
      std::vector<std::vector<std::vector<std::vector<float>>>> &paths);

  void solveVRP(VRPSolver &solver,
                std::vector<std::vector<int64_t>> distance_matrix,
                std::vector<std::vector<std::vector<std::vector<float>>>> paths,
                bool is_use_het, bool publish);

  void logResultsCSV(const ResultExp &result) const;

  // Team worst-case summary (one row per experiment/method) written to
  // results_team.csv and printed to the console
  void logTeamSummary(const ResultExp &result) const;
};

#endif