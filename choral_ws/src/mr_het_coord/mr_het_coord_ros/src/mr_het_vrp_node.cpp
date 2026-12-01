#include "mr_het_coord_ros/mr_het_vrp_node.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>

namespace {
// Milliseconds elapsed since t0 (for the TIMING log lines, Table 1)
double msSince(std::chrono::steady_clock::time_point const& t0) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0)
      .count();
}
}  // namespace

MRVRPNode::MRVRPNode() : Node("mr_coord_node"), rnd_seed_(42) {

  readROSParameters();

  experiment_id_ = std::chrono::system_clock::now().time_since_epoch().count();

  if (!fixed_random_seed_) {
    rnd_seed_ = experiment_id_ % 1000;
  }
  RCLCPP_INFO(this->get_logger(), "Random seed: %d", rnd_seed_);

  // Set random seed
  rng_.seed(rnd_seed_);

  // Save the resolved parameters of this run (config files and launch
  // overrides) as JSON next to the results
  if (results_path_ != "none") {
    json config;
    config["exp_id"] = experiment_id_;
    config["rnd_seed"] = rnd_seed_;
    for (auto const& name : this->list_parameters({}, 0).names) {
      rclcpp::Parameter const p = this->get_parameter(name);
      json value;
      switch (p.get_type()) {
        case rclcpp::ParameterType::PARAMETER_BOOL: value = p.as_bool(); break;
        case rclcpp::ParameterType::PARAMETER_INTEGER: value = p.as_int(); break;
        case rclcpp::ParameterType::PARAMETER_DOUBLE: value = p.as_double(); break;
        case rclcpp::ParameterType::PARAMETER_STRING: value = p.as_string(); break;
        case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY: value = p.as_bool_array(); break;
        case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY: value = p.as_integer_array(); break;
        case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: value = p.as_double_array(); break;
        case rclcpp::ParameterType::PARAMETER_STRING_ARRAY: value = p.as_string_array(); break;
        default: value = p.value_to_string();
      }
      config["parameters"][name] = value;
    }
    std::filesystem::create_directories(results_path_);
    std::string const config_file = results_path_ + "config_" + map_name_ + "_" +
                                    std::to_string(num_vehicles_) + "agents_" +
                                    std::to_string(experiment_id_) + ".json";
    std::ofstream out(config_file);
    out << config.dump(2) << std::endl;
    RCLCPP_INFO(this->get_logger(), "Saved run configuration to %s",
                config_file.c_str());
  }

  pub_tasks_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "tasks_markers", 100);

  pub_vrp_sol_ = this->create_publisher<mr_het_coord_ros::msg::VrpSolution>(
      "vrp_sol", 100);

  sub_map_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "grid_map_in", 100,
      std::bind(&MRVRPNode::mapCallback, this, std::placeholders::_1));
  while (map_ == nullptr) {
    RCLCPP_INFO(this->get_logger(), "Waiting for map to be published on %s",
                sub_map_->get_topic_name());
    rclcpp::spin_some(this->get_node_base_interface());
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  pub_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), std::bind(&MRVRPNode::pubTimerCallback, this));

  // Get tasks
  if(tasks_filename_ != "none") {
    tasks_ = readTasksFromFile(tasks_filename_);
  } else {
    tasks_ = map_->getTasksFromGridMap();
  }
  // Add depot position first if it is not empty
  if (depot_position_.size() > 0) {
    std::vector<float> depot_float(depot_position_.begin(), depot_position_.end());
    tasks_.insert(tasks_.begin(), depot_float);
  }

  RCLCPP_INFO(this->get_logger(), "Found %ld tasks", tasks_.size());
  if(tasks_.size() == 0) {
    RCLCPP_ERROR(this->get_logger(), "No tasks found, shutting down");
    rclcpp::shutdown();
  }
  RCLCPP_INFO(this->get_logger(), "Running PRM");
  auto const t_prm = std::chrono::steady_clock::now();
  path_planner_ = std::make_shared<PRM>(*map_, tasks_, step_size_, 10.0f, rng_);
  RCLCPP_INFO(this->get_logger(), "TIMING prm_ms %.3f (%zu tasks with depot)",
              msSince(t_prm), tasks_.size());
  path_planner_->setSampleStep(path_sample_step_);
  RCLCPP_INFO(this->get_logger(), "Accident integrals sampled every %.3f m",
              path_planner_->sampleStep(*map_));

  if (plan_filename_ != "none") {
    // Replay: show a saved plan, no solving. File format of savePath():
    // {"num_vehicles": N, "agent1": [[x, y], ...], ..., "agentN": [...]}.
    std::ifstream file(plan_filename_);
    if (!file.is_open()) {
      RCLCPP_ERROR(this->get_logger(), "Cannot open plan %s",
                   plan_filename_.c_str());
      rclcpp::shutdown();
      return;
    }
    json j;
    file >> j;
    int const n = j.at("num_vehicles").get<int>();
    het_path_.assign(n, {});
    for (int k = 0; k < n; ++k) {
      j.at("agent" + std::to_string(k + 1)).get_to(het_path_[k]);
    }
    RCLCPP_INFO(this->get_logger(),
                "Replaying plan %s (%d vehicles, namespace hetPath)",
                plan_filename_.c_str(), n);
    return;
  }

  VRPSolver solver;
  std::vector<std::vector<int64_t>> distance_matrix;
  std::vector<std::vector<std::vector<std::vector<float>>>> paths;

  bool use_file_paths = false;
  if (paths_filename_ == "none" || !use_file_paths) {
    RCLCPP_INFO(this->get_logger(), "Generating paths");
    auto start = std::chrono::high_resolution_clock::now();
    auto const t_dist = std::chrono::steady_clock::now();
    solver.distanceFromPathPlanner(tasks_, *path_planner_, distance_matrix,
                                   paths);
    RCLCPP_INFO(this->get_logger(), "TIMING dist_ms %.3f", msSince(t_dist));
    auto end = std::chrono::high_resolution_clock::now();
    auto duration =
        std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    RCLCPP_WARN(this->get_logger(), "Time taken for computing paths: %ld ms",
                duration.count());

    // Save paths to file
    paths_filename_ = "/root/mr_het_ws/paths/" + map_name_ + ".json";
    RCLCPP_WARN(this->get_logger(), "Saving path to file: %s",
                paths_filename_.c_str());
    savePaths(paths, paths_filename_);
  } else {
    RCLCPP_WARN(this->get_logger(), "Opening path from file: %s",
                paths_filename_.c_str());
    readPaths(paths_filename_, paths);
    solver.distanceFromPaths(paths, *path_planner_, distance_matrix);
  }

  // Create a unique
  if (run_hom_) {
    RCLCPP_INFO(this->get_logger(), "Running EXP: homVRP");
    solveVRP(solver, distance_matrix, paths, false, false);
  }
  RCLCPP_INFO(this->get_logger(), "Running EXP: hetVRP");
  solveVRP(solver, distance_matrix, paths, true, true);
  RCLCPP_INFO(this->get_logger(), "Finished experiments");

  // Batched experiments
  if (exit_when_done_) {
    rclcpp::shutdown();
  }
}
MRVRPNode::~MRVRPNode() {}

void MRVRPNode::pubTimerCallback() {
  RCLCPP_INFO(this->get_logger(), "Publishing markers");
  removeAllMarkers();

  if (tasks_.size() > 0) {
    visualization_msgs::msg::MarkerArray markers =
        createTasksMarkers(tasks_, map_->width_m * task_marker_scale_);
    pub_tasks_->publish(markers);
  }
  if (hom_path_.size() > 0) {
    visualization_msgs::msg::MarkerArray markers =
        createPathsMarkers(hom_path_, map_->width_m * 0.002, "homPath");
    pub_tasks_->publish(markers);
  }
  if (het_path_.size() > 0) {
    visualization_msgs::msg::MarkerArray markers =
        createPathsMarkers(het_path_, map_->width_m * 0.002, "hetPath");
    pub_tasks_->publish(markers);
  }
  std::vector<std::vector<std::vector<float>>> edges =
      std::static_pointer_cast<PRM>(path_planner_)->getEdges();
  if (edges.size() > 0) {
    visualization_msgs::msg::MarkerArray markers =
        createTreeMarkers(edges, map_->width_m * 0.001, "PRM");
    pub_tasks_->publish(markers);
  }
}

void MRVRPNode::readROSParameters() {
  // Agent info
  this->declare_parameter("num_vehicles", 0);
  this->declare_parameter("velocities", std::vector<double>({}));
  this->declare_parameter("agent_types", std::vector<std::string>({}));

  // Mission info
  this->declare_parameter("step_size", 0.1f);
  // Arc-length step [m] to sample paths in the accident integrals and the
  // geometry metrics (never coarser than the map resolution; <= 0: map
  // resolution). 0.05 m resolves the collision rate, which changes by a
  // factor e every 1/gamma = 0.1 m of clearance.
  this->declare_parameter("path_sample_step", 0.0f);
  this->declare_parameter("safety_distance", 0.5f);

  this->declare_parameter("map_name", "");
  this->declare_parameter("paths_filename", "none");
  this->declare_parameter("results_path", "none");

  this->declare_parameter("tasks_filename", "none");
  this->declare_parameter("depot_position", std::vector<double>({}));

  // VRP config
  this->declare_parameter("cost_scaling", 5.0f);
  this->declare_parameter("lambda_good_trav", 0.00001);
  this->declare_parameter("lambda_bad_trav", 5.0);
  this->declare_parameter("gamma_collision", 20.0);
  this->declare_parameter("d_05_collision", 0.1);
  this->declare_parameter("min_max_solver", "");

  // Evaluation only (geometry-only safety metrics). <= 0 -> default
  this->declare_parameter("eval_clearance_threshold", -1.0);
  this->declare_parameter("eval_clearance_threshold_2", -1.0);

  this->declare_parameter("solver_seconds", 30);
  this->declare_parameter("fixed_random_seed", true);

  // Budgets for the Het. method (see VRPSolver::solveWithBudgets)
  this->declare_parameter("budget_mode", "two");
  this->declare_parameter("time_budget_aerial_s", -1.0);
  this->declare_parameter("time_budget_ground_s", -1.0);
  this->declare_parameter("time_budget_slack", 3.0);
  this->declare_parameter("task_marker_scale", 0.015);
  this->declare_parameter("phase1_max_seconds", 0);
  this->declare_parameter("min_success_prob_aerial", 0.9);
  this->declare_parameter("min_success_prob_ground", 0.9);
  this->declare_parameter("exit_when_done", false);
  this->declare_parameter("run_hom", true);
  // >= 0 replaces cost_scaling (alpha) from the map config, e.g. 0 for the
  // time-only ablation of Het.
  this->declare_parameter("cost_scaling_override", -1.0);
  // >= 0 replace the accident-rate parameters of the map config (accident-rate
  // experiment). The clearance thresholds of the evaluation metrics keep the
  // values derived from the map config.
  this->declare_parameter("lambda_bad_trav_override", -1.0);
  this->declare_parameter("d_05_collision_override", -1.0);
  this->declare_parameter("lambda_good_trav_override", -1.0);
  this->declare_parameter("solver_seconds_override", -1);
  // If set, skips the solvers: loads a saved plan (plan_*.json) and only
  // publishes the map, tasks, PRM and the plan as markers (figures in RViz).
  this->declare_parameter("plan_filename", "none");

  // ROS config
  this->declare_parameter("global_frame", "map");

  std::vector<double> temp;
  this->get_parameter("num_vehicles", num_vehicles_);
  this->get_parameter("velocities", temp);
  velocities_ = std::vector<float>(temp.begin(), temp.end());
  this->get_parameter("agent_types", agent_types_str_);

  this->get_parameter("step_size", step_size_);
  this->get_parameter("path_sample_step", path_sample_step_);
  this->get_parameter("safety_distance", safety_distance_);

  this->get_parameter("map_name", map_name_);
  this->get_parameter("paths_filename", paths_filename_);
  this->get_parameter("results_path", results_path_);

  this->get_parameter("tasks_filename", tasks_filename_);
  this->get_parameter("depot_position", depot_position_);

  this->get_parameter("cost_scaling", cost_scaling_);
  this->get_parameter("lambda_good_trav", lambda_good_trav_);
  this->get_parameter("lambda_bad_trav", lambda_bad_trav_);
  this->get_parameter("gamma_collision", gamma_collision_);
  this->get_parameter("d_05_collision", d_05_collision_);
  double eval_th1 = -1.0, eval_th2 = -1.0;
  this->get_parameter("eval_clearance_threshold", eval_th1);
  this->get_parameter("eval_clearance_threshold_2", eval_th2);
  eval_clearance_th1_ = eval_th1 > 0.0 ? float(eval_th1) : d_05_collision_;
  eval_clearance_th2_ =
      eval_th2 > 0.0 ? float(eval_th2) : 2.0f * d_05_collision_;
  this->get_parameter("solver_seconds", solver_seconds_);
  this->get_parameter("fixed_random_seed", fixed_random_seed_);
  this->get_parameter("budget_mode", budget_mode_);
  this->get_parameter("time_budget_aerial_s", time_budget_aerial_s_);
  this->get_parameter("time_budget_ground_s", time_budget_ground_s_);
  this->get_parameter("time_budget_slack", time_budget_slack_);
  this->get_parameter("task_marker_scale", task_marker_scale_);
  this->get_parameter("phase1_max_seconds", phase1_max_seconds_);
  this->get_parameter("min_success_prob_aerial", min_success_prob_aerial_);
  this->get_parameter("min_success_prob_ground", min_success_prob_ground_);
  this->get_parameter("exit_when_done", exit_when_done_);
  this->get_parameter("run_hom", run_hom_);
  double cost_scaling_override = -1.0;
  this->get_parameter("cost_scaling_override", cost_scaling_override);
  if (cost_scaling_override >= 0.0) {
    cost_scaling_ = float(cost_scaling_override);
    RCLCPP_WARN(this->get_logger(), "cost_scaling overridden to %.3f",
                cost_scaling_);
  }
  double lambda_bad_override = -1.0, d_05_override = -1.0;
  this->get_parameter("lambda_bad_trav_override", lambda_bad_override);
  this->get_parameter("d_05_collision_override", d_05_override);
  if (lambda_bad_override >= 0.0) {
    lambda_bad_trav_ = lambda_bad_override;
    RCLCPP_WARN(this->get_logger(), "lambda_bad_trav overridden to %.3f",
                lambda_bad_trav_);
  }
  if (d_05_override >= 0.0) {
    d_05_collision_ = d_05_override;
    RCLCPP_WARN(this->get_logger(), "d_05_collision overridden to %.3f",
                d_05_collision_);
  }
  double lambda_good_override = -1.0;
  this->get_parameter("lambda_good_trav_override", lambda_good_override);
  if (lambda_good_override >= 0.0) {
    lambda_good_trav_ = lambda_good_override;
    RCLCPP_WARN(this->get_logger(), "lambda_good_trav overridden to %.6f",
                lambda_good_trav_);
  }
  int solver_seconds_override = -1;
  this->get_parameter("solver_seconds_override", solver_seconds_override);
  if (solver_seconds_override > 0) {
    solver_seconds_ = solver_seconds_override;
    RCLCPP_WARN(this->get_logger(), "solver_seconds overridden to %d",
                solver_seconds_);
  }
  this->get_parameter("plan_filename", plan_filename_);
  if (budget_mode_ != "none" && budget_mode_ != "two") {
    throw std::invalid_argument("budget_mode must be none or two");
  }

  this->get_parameter("global_frame", global_frame_);

  for (auto s : agent_types_str_) {
    agent_types_.push_back(stringToAgentType(s));
  }
  RCLCPP_INFO(this->get_logger(),
              "------------------VRP Node Parameters-----------------");
  RCLCPP_INFO(this->get_logger(), "Num vehicles: %d", num_vehicles_);
  RCLCPP_INFO(this->get_logger(), "Velocities: ");
  for (auto v : velocities_) RCLCPP_INFO(this->get_logger(), "%.2f ", v);
  RCLCPP_INFO(this->get_logger(), "Agent types: ");
  for (auto t : agent_types_) RCLCPP_INFO(this->get_logger(), "%d ", int(t));
  RCLCPP_INFO(this->get_logger(), "Step size: %.2f", step_size_);
  RCLCPP_INFO(this->get_logger(), "Path sample step: %.3f m (0: map resolution)", path_sample_step_);
  RCLCPP_INFO(this->get_logger(), "Safety distance: %.2f", safety_distance_);
  RCLCPP_INFO(this->get_logger(), "Map name: %s", map_name_.c_str());
  RCLCPP_INFO(this->get_logger(), "Paths filename: %s",
              paths_filename_.c_str());
  RCLCPP_INFO(this->get_logger(), "Results path: %s", results_path_.c_str());
  RCLCPP_INFO(this->get_logger(), "Tasks filename: %s", tasks_filename_.c_str());
  RCLCPP_INFO(this->get_logger(), "Depot position: ");
  if (depot_position_.size() > 0) {
    RCLCPP_INFO(this->get_logger(), "%.2f %.2f", depot_position_[0],
                depot_position_[1]);
  } else {
    RCLCPP_INFO(this->get_logger(), "None");
  }
  RCLCPP_INFO(this->get_logger(), "Cost scaling: %.2f", cost_scaling_);
  RCLCPP_INFO(this->get_logger(), "Lambda good trav: %.2f", lambda_good_trav_);
  RCLCPP_INFO(this->get_logger(), "Lambda bad trav: %.2f", lambda_bad_trav_);
  RCLCPP_INFO(this->get_logger(), "Gamma collision: %.2f", gamma_collision_);
  RCLCPP_INFO(this->get_logger(), "D_05 collision: %.2f", d_05_collision_);
  RCLCPP_INFO(this->get_logger(), "Eval clearance thresholds: %.3f, %.3f m",
              eval_clearance_th1_, eval_clearance_th2_);
  RCLCPP_INFO(this->get_logger(), "Solver seconds: %d", solver_seconds_);
  RCLCPP_INFO(this->get_logger(),
              "-----------------------------------------------------");
}

void MRVRPNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  if (map_ != nullptr) {
    RCLCPP_WARN_ONCE(this->get_logger(),
                     "Map already received, ignoring new map");
    return;
  }
  RCLCPP_INFO(this->get_logger(), "Map received");
  float map_resolution = msg->info.resolution;
  auto map_center = std::vector<float>{float(msg->info.origin.position.x),
                                       float(msg->info.origin.position.y)};
  map_ = std::make_shared<GridMap>(map_resolution, map_center, safety_distance_);
  // Build a matrix from the data
  std::vector<std::vector<int>> grid_map(msg->info.height,
                                         std::vector<int>(msg->info.width, 0));
  for (size_t i = 0; i < msg->data.size(); i++) {
    grid_map[i / msg->info.width][i % msg->info.width] = msg->data[i];
  }
  map_->setMap(msg->info.width, msg->info.height, grid_map);
}

visualization_msgs::msg::MarkerArray MRVRPNode::createTasksMarkers(
    std::vector<std::vector<float>> const &tasks, float const &scale) const {
  visualization_msgs::msg::MarkerArray msg;
  for (size_t i = 0; i < tasks.size(); ++i) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = global_frame_;
    marker.header.stamp = this->now();
    marker.ns = "tasks";
    marker.id = i;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::MODIFY;
    marker.pose.position.x = tasks[i][0];
    marker.pose.position.y = tasks[i][1];
    marker.pose.position.z = 0.2;
    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    marker.color.a = 1.0;
    marker.color.r = 0.98;
    marker.color.g = 0.64;
    marker.color.b = 0.168;
    marker.text = std::to_string(i);
    msg.markers.push_back(marker);
  }
  return msg;
}

std::vector<std::vector<float>> MRVRPNode::readTasksFromFile(std::string const &filename) const
{
  // For when task positions are given instead of detected in the map
  std::ifstream file;
  file.open(filename);
  if (!file.is_open()) {
    std::cout << "Couldn't open tasks file at " << filename << "!" << std::endl;
    rclcpp::shutdown();
    return {};
  }
  std::cout << "Reading tasks from file: " << filename << std::endl;
  json j;
  file >> j;
  std::vector<std::vector<float>> tasks = j["tasks"].get<std::vector<std::vector<float>>>();
  file.close();
  return tasks;
}

visualization_msgs::msg::MarkerArray MRVRPNode::createPathsMarkers(
    std::vector<std::vector<std::vector<float>>> const &paths,
    float const &scale, std::string const &ns, const float &height) const {
  std::vector<std::vector<float>> colors{
      {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}, {1.0, 1.0, 0.0}};
  visualization_msgs::msg::MarkerArray msg;
  for (size_t k = 0; k < paths.size(); ++k) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = global_frame_;
    marker.header.stamp = this->now();
    marker.ns = ns;
    marker.id = k;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::MODIFY;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    marker.color.a = 1.0;
    marker.color.r = colors[k][0];
    marker.color.g = colors[k][1];
    marker.color.b = colors[k][2];
    for (size_t i = 0; i < paths[k].size(); ++i) {
      geometry_msgs::msg::Point p;
      p.x = paths[k][i][0];
      p.y = paths[k][i][1];
      p.z = height;
      marker.points.push_back(p);
    }
    msg.markers.push_back(marker);
  }
  return msg;
}

visualization_msgs::msg::MarkerArray MRVRPNode::createTreeMarkers(
    std::vector<std::vector<std::vector<float>>> const &edges,
    float const &scale, std::string const &ns) const {
  visualization_msgs::msg::MarkerArray msg;
  for (size_t i = 0; i < edges.size(); ++i) {
    std::vector<std::vector<float>> edge = edges[i];
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = global_frame_;
    marker.header.stamp = this->now();
    marker.ns = ns;
    marker.id = i;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::MODIFY;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    marker.color.a = 1.0;
    marker.color.r = 0.0;
    marker.color.g = 0.0;
    marker.color.b = 1.0;

    // First point
    geometry_msgs::msg::Point p;
    p.x = edge[0][0];
    p.y = edge[0][1];
    p.z = 0.05;
    marker.points.push_back(p);

    // Second point
    p.x = edge[1][0];
    p.y = edge[1][1];
    p.z = 0.05;
    marker.points.push_back(p);

    msg.markers.push_back(marker);
  }
  return msg;
}

void MRVRPNode::removeAllMarkers() const {
  visualization_msgs::msg::MarkerArray msg;
  visualization_msgs::msg::Marker marker;
  marker.action = visualization_msgs::msg::Marker::DELETEALL;
  msg.markers.push_back(marker);
  pub_tasks_->publish(msg);
}

void MRVRPNode::savePath(
    std::vector<std::vector<std::vector<float>>> const &positions,
    std::string const &filename) const {
  std::ofstream file;
  file.open(filename);
  json j;

  Plan p;
  p.path = positions;
  p.num_vehicles = num_vehicles_;
  j = p;

  file << j.dump(4) << std::endl;
  file.close();
}

void MRVRPNode::savePaths(
    const std::vector<std::vector<std::vector<std::vector<float>>>> &paths,
    std::string const &filename) const {
  std::ofstream file;
  file.open(filename);
  json j;
  Paths p;
  p.paths = paths;
  j = p;

  file << j.dump(4) << std::endl;
  file.close();
}

void MRVRPNode::readPaths(
    std::string const &filename,
    std::vector<std::vector<std::vector<std::vector<float>>>> &paths) {
  std::ifstream file;
  file.open(filename);
  if (!file.is_open()) {
    std::cout << "Couldn't open file!" << std::endl;
    rclcpp::shutdown();
    return;
  }
  json j;
  file >> j;
  Paths p;
  j.get_to(p);
  paths = p.paths;
  file.close();
}

void MRVRPNode::solveVRP(
    VRPSolver &solver, std::vector<std::vector<int64_t>> distance_matrix,
    std::vector<std::vector<std::vector<std::vector<float>>>> paths,
    bool is_use_het, bool publish) {
  std::vector<std::vector<std::vector<int64_t>>> cost_matrices;
  std::vector<float> velocities;
  std::string method_str;
  path_.clear();
  if (!is_use_het) {
    hom_path_.clear();
    solver.uniformCostMatrices(distance_matrix, num_vehicles_, cost_matrices);
    // Use the same velocity for all vehicles
    for (int i = 0; i < num_vehicles_; i++) {
      velocities.push_back(1.0f);
    }
    method_str = "hom";
    std::cout << "VRP with hom:" << std::endl;
  } else {
    het_path_.clear();
    auto const t_cost = std::chrono::steady_clock::now();
    // One integration of the accident rate per path and robot type, shared
    // by the safety cost and the risk budget
    rates_ = solver.accumulatedRateMatrices(*map_, *path_planner_, paths,
                                            lambda_good_trav_, lambda_bad_trav_,
                                            gamma_collision_, d_05_collision_);
    solver.hetPlatformCostMatrices(*path_planner_, rates_, paths,
                                   num_vehicles_, agent_types_, cost_matrices);
    RCLCPP_INFO(this->get_logger(), "TIMING het_cost_ms %.3f", msSince(t_cost));
    velocities = velocities_;
    method_str = "het";
    std::cout << "VRP with het:" << std::endl;
  }

  std::vector<std::vector<int64_t>> solution;
  std::vector<int64_t> resulting_route_cost;

  if (is_use_het && budget_mode_ != "none") {
    std::vector<std::vector<std::vector<int64_t>>> hazard_matrices;
    auto const t_hazard = std::chrono::steady_clock::now();
    solver.hazardMatrices(rates_, paths, num_vehicles_, agent_types_,
                          hazard_matrices);
    RCLCPP_INFO(this->get_logger(), "TIMING hazard_ms %.3f",
                msSince(t_hazard));
    VRPSolver::BudgetParams budgets;
    budgets.time_budget_slack = time_budget_slack_;
    budgets.phase1_max_seconds = phase1_max_seconds_;
    for (int k = 0; k < num_vehicles_; ++k) {
      bool const aerial = agent_types_[k] == AgentType::AERIAL;
      budgets.time_budget_s.push_back(aerial ? time_budget_aerial_s_
                                             : time_budget_ground_s_);
      budgets.min_success_prob.push_back(aerial ? min_success_prob_aerial_
                                                : min_success_prob_ground_);
    }
    method_str = "het_" + budget_mode_;
    std::cout << "Max Span with budgets (" << budget_mode_ << ")" << std::endl;
    solution = solver.solveWithBudgets(
        distance_matrix, cost_matrices, hazard_matrices, cost_scaling_,
        velocities, num_vehicles_, 0, solver_seconds_, budgets,
        resulting_route_cost);

    // RISKCHECK (diagnostic, log only). Lambda of each route as accumulated
    // by the solver (hazard matrix used by the risk budget) vs integrated
    // along the executed path segments paths[from][to]; and the direction
    // dependence of the sampled integral over all pairs.
    auto rate = [&](std::vector<std::vector<float>> const& p, AgentType t) {
      return path_planner_->computeAccumulatedRate(
          *map_, p, t, lambda_good_trav_, lambda_bad_trav_, gamma_collision_,
          d_05_collision_);
    };
    for (size_t k = 0; k < solution.size(); ++k) {
      double lam_matrix = 0.0, lam_route = 0.0, worst = 0.0;
      int worst_f = -1, worst_t = -1, n_rev = 0;
      for (size_t a = 0; a + 1 < solution[k].size(); ++a) {
        int const f = (int)solution[k][a], t = (int)solution[k][a + 1];
        double const hm = hazard_matrices[k][f][t] /
                          double(VRPSolver::hazardScaling());
        double const hr = rate(paths[f][t], agent_types_[k]);
        lam_matrix += hm;
        lam_route += hr;
        if (f < t) ++n_rev;
        if (std::abs(hr - hm) > worst) {
          worst = std::abs(hr - hm);
          worst_f = f;
          worst_t = t;
        }
      }
      RCLCPP_INFO(this->get_logger(),
                  "RISKCHECK vehicle %zu (%s): Lambda in the hazard matrix %.5f, along "
                  "the route %.5f (P %.4f vs %.4f); %d of %zu arcs reversed; "
                  "worst arc %d->%d differs by %.5f",
                  k,
                  agent_types_[k] == AgentType::AERIAL ? "AERIAL" : "GROUND",
                  lam_matrix, lam_route, 1.0 - std::exp(-lam_matrix),
                  1.0 - std::exp(-lam_route), n_rev,
                  solution[k].empty() ? 0 : solution[k].size() - 1, worst_f,
                  worst_t, worst);
    }
    for (AgentType t : {AgentType::AERIAL, AgentType::GROUND}) {
      double max_abs = 0.0, sum_abs = 0.0, sum_fwd = 0.0;
      size_t n_pairs = 0, n_diff = 0;
      for (size_t i = 1; i < paths.size(); ++i) {
        for (size_t j = 0; j < i; ++j) {
          if (paths[i][j].empty()) continue;
          double const fwd = rate(paths[i][j], t);
          double const rev = rate(paths[j][i], t);
          double const d = std::abs(fwd - rev);
          max_abs = std::max(max_abs, d);
          sum_abs += d;
          sum_fwd += fwd;
          ++n_pairs;
          if (d > 0.01 * std::max(fwd, 1e-9) && d > 1e-6) ++n_diff;
        }
      }
      RCLCPP_INFO(this->get_logger(),
                  "RISKCHECK direction (%s): %zu pairs, %zu differ by > 1 %%, "
                  "max |fwd - rev| %.5f, mean %.6f (mean Lambda %.6f)",
                  t == AgentType::AERIAL ? "AERIAL" : "GROUND", n_pairs,
                  n_diff, max_abs, n_pairs ? sum_abs / n_pairs : 0.0,
                  n_pairs ? sum_fwd / n_pairs : 0.0);
    }
  } else {
    std::cout << "Max Span" << std::endl;
    solution = solver.solveWithMaxSpan(distance_matrix, cost_matrices,
                                       cost_scaling_, velocities, num_vehicles_,
                                       0, solver_seconds_, resulting_route_cost);
  }

  // Since we already have the paths, use them
  for (size_t k = 0; k < solution.size(); ++k) {  // For each vehicle
    std::vector<std::vector<float>> agent_path;
    for (size_t i = 0; i < solution[k].size() - 1; ++i) {  // For each node
      int from_task = solution[k][i];
      int to_task = solution[k][i + 1];
      std::vector<std::vector<float>> path_segment = paths[from_task][to_task];
      if (path_segment.empty()) {
        // The PRM is assumed to be fully connected
        throw std::runtime_error("No PRM path between tasks " +
                                 std::to_string(from_task) + " and " +
                                 std::to_string(to_task));
      }
      for (size_t j = 0; j < path_segment.size() - 1; ++j) {
        agent_path.push_back(path_segment[j]);
      }
      // Add the last one
      if (i == solution[k].size() - 2) {
        agent_path.push_back(path_segment[path_segment.size() - 1]);
      }
    }
    path_.push_back(agent_path);
  }
  if (solution.empty()) {
    std::cout << "No solution found for VRP!" << std::endl;
    return;
  }
  std::cout << "Finish computing edge. Publishing and saving results..."
            << std::endl;

  if (!is_use_het) {
    hom_path_ = path_;
  } else {
    het_path_ = path_;
  }

  // OUT Store ResultsEx
  ResultExp result;
  result.exp_id = experiment_id_;
  result.method = "maxSpan_" + method_str;
  result.map = map_name_;
  result.rnd_seed = rnd_seed_;
  result.route_total_cost.resize(num_vehicles_);
  result.route_cost_distance.resize(num_vehicles_);
  result.route_cost_time.resize(num_vehicles_);
  result.route_cost_traversability.resize(num_vehicles_);
  result.route_cost_collision.resize(num_vehicles_);
  result.route_cost_safety.resize(num_vehicles_);
  result.route_difficult_terrain_dist.resize(num_vehicles_);
  result.route_min_clearance.resize(num_vehicles_);
  result.route_mean_clearance.resize(num_vehicles_);
  result.route_close_dist_th1.resize(num_vehicles_);
  result.route_close_dist_th2.resize(num_vehicles_);
  for (int k = 0; k < num_vehicles_; ++k) {
    // Geometry-only safety metrics on the same concatenated PRM path and the
    // same samples (map resolution) used for the accident probabilities below
    RouteGeometryMetrics geom = path_planner_->computeRouteGeometryMetrics(
        *map_, path_[k], {eval_clearance_th1_, eval_clearance_th2_});
    result.route_difficult_terrain_dist[k] = geom.difficult_terrain_dist;
    result.route_min_clearance[k] = geom.min_clearance;
    result.route_mean_clearance[k] = geom.mean_clearance;
    result.route_close_dist_th1[k] = geom.close_dist[0];
    result.route_close_dist_th2[k] = geom.close_dist[1];

    result.route_total_cost[k] = resulting_route_cost[k];
    result.route_cost_distance[k] = path_planner_->computeDistance(path_[k]);
    result.route_cost_time[k] = result.route_cost_distance[k] / velocities_[k];
    result.route_cost_traversability[k] =
        path_planner_->computeTraversabilityCost(
            *map_, path_[k], agent_types_[k], lambda_good_trav_,
            lambda_bad_trav_);
    result.route_cost_collision[k] = path_planner_->computeCollisionCost(
        *map_, path_[k], agent_types_[k], gamma_collision_, d_05_collision_);
    result.route_cost_safety[k] = path_planner_->computeSafetyCost(
        *map_, path_[k], agent_types_[k], lambda_good_trav_, lambda_bad_trav_,
        gamma_collision_, d_05_collision_);
  }

  // Save results as a CSV file
  logResultsCSV(result);
  logTeamSummary(result);

  std::cout << "Finished exp, writing paths" << std::endl;

  std::string filename = results_path_ + "plan_" + method_str + ".json";
  savePath(path_, filename);

  // Send solution msg
  std::cout << "Finished exp, publishing" << std::endl;

  if (publish) {
    auto msg = mr_het_coord_ros::msg::VrpSolution();
    msg.header.stamp = this->now();
    msg.header.frame_id = global_frame_;
    msg.ns = method_str + "VRP";
    msg.num_agents = num_vehicles_;
    for (int k = 0; k < num_vehicles_; ++k) {
      geometry_msgs::msg::PoseArray poses;

      for (size_t i = 0; i < path_[k].size(); ++i) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = path_[k][i][0];
        pose.position.y = path_[k][i][1];
        if (agent_types_[k] == AgentType::GROUND) {
          pose.position.z = 0.0;
        } else if (agent_types_[k] == AgentType::AERIAL) {
          pose.position.z = 1.0;
        }
        // Orient towards next goal
        if (i < path_[k].size() - 1) {
          float dx = path_[k][i + 1][0] - path_[k][i][0];
          float dy = path_[k][i + 1][1] - path_[k][i][1];
          float angle = std::atan2(dy, dx);
          tf2::Quaternion q(0.0, 0.0, 0.0, angle);
          pose.orientation.x = q.x();
          pose.orientation.y = q.y();
          pose.orientation.z = q.z();
          pose.orientation.w = q.w();
        } else {
          float dx = path_[k][i][0] - path_[k][i - 1][0];
          float dy = path_[k][i][1] - path_[k][i - 1][1];
          float angle = std::atan2(dy, dx);
          tf2::Quaternion q(0.0, 0.0, 0.0, angle);
          pose.orientation.x = q.x();
          pose.orientation.y = q.y();
          pose.orientation.z = q.z();
          pose.orientation.w = q.w();
        }

        poses.poses.push_back(pose);
      }
      msg.paths.push_back(poses);
    }
    RCLCPP_INFO(this->get_logger(), "Publishing VRP solution to topic %s",
                pub_vrp_sol_->get_topic_name());
    pub_vrp_sol_->publish(msg);
  }
}

void MRVRPNode::logResultsCSV(const ResultExp &result) const {
  // Prepare CSV path
  std::string folder = results_path_;
  std::filesystem::create_directories(folder);
  std::string filename = folder + "results.csv";

  // Header in long format
  std::vector<std::string> header = {"exp_id",
                                     "method",
                                     "map",
                                     "rnd_seed",
                                     "agent_id",
                                     "agent_type",
                                     "velocity",
                                     "total_cost",
                                     "distance",
                                     "time",
                                     "traversability",
                                     "collision",
                                     "safety",
                                     "step_size",
                                     "cost_scaling",
                                     "lambda_good_trav",
                                     "lambda_bad_trav",
                                     "gamma_collision",
                                     "d_05_collision",
                                     "solver_seconds",
                                     // Geometry-only safety metrics [m]
                                     // (appended; earlier columns unchanged)
                                     "difficult_terrain_dist_m",
                                     "min_clearance_m",
                                     "mean_clearance_m",
                                     "clearance_th1_m",
                                     "close_dist_th1_m",
                                     "clearance_th2_m",
                                     "close_dist_th2_m"};

  // Do not append rows with the new columns to a results.csv written with the
  // old header: use a separate file instead
  if (!CSVWriter::isHeaderCompatible(filename, header)) {
    std::string old_filename = filename;
    filename = folder + "results_geom.csv";
    RCLCPP_WARN(this->get_logger(),
                "%s has a different header (older version). Writing to %s",
                old_filename.c_str(), filename.c_str());
  }

  // Initialize writer (will only write header if file does not exist)
  CSVWriter writer(filename, header);

  // Loop over agents
  for (int k = 0; k < num_vehicles_; ++k) {
    writer.writeRow(
        // Experiment metadata
        result.exp_id, result.method, result.map, result.rnd_seed,

        // Agent info
        k + 1, // agent_id
        agent_types_str_[k],
        velocities_[k],

        // Performance metrics
        result.route_total_cost[k], result.route_cost_distance[k],
        result.route_cost_time[k], result.route_cost_traversability[k],
        result.route_cost_collision[k], result.route_cost_safety[k],

        // Solver parameters
        step_size_, cost_scaling_, lambda_good_trav_, lambda_bad_trav_,
        gamma_collision_, d_05_collision_, solver_seconds_,

        // Geometry-only safety metrics [m]
        result.route_difficult_terrain_dist[k], result.route_min_clearance[k],
        result.route_mean_clearance[k], eval_clearance_th1_,
        result.route_close_dist_th1[k], eval_clearance_th2_,
        result.route_close_dist_th2[k]);

    RCLCPP_INFO(this->get_logger(),
                "[%s] agent %d (%s): dist %.2f m, time %.2f s, P_trav %.4f, "
                "P_coll %.4f | difficult terrain %.2f m, clearance min %.3f "
                "m / mean %.3f m, dist clearance<%.3f m: %.2f m, "
                "<%.3f m: %.2f m",
                result.method.c_str(), k + 1, agent_types_str_[k].c_str(),
                result.route_cost_distance[k], result.route_cost_time[k],
                result.route_cost_traversability[k],
                result.route_cost_collision[k],
                result.route_difficult_terrain_dist[k],
                result.route_min_clearance[k], result.route_mean_clearance[k],
                eval_clearance_th1_, result.route_close_dist_th1[k],
                eval_clearance_th2_, result.route_close_dist_th2[k]);
  }

  RCLCPP_INFO(this->get_logger(), "Logged results for experiment %ld to %s",
              result.exp_id, filename.c_str());
}

void MRVRPNode::logTeamSummary(const ResultExp &result) const {
  // Team worst case (as in Table 2): max over robots of distance, time and
  // accident probabilities; geometry-only metrics: max difficult-terrain
  // distance over GROUND robots, min of min/mean clearance and max close
  // distance over AERIAL robots. Robots with an empty route (unused) are
  // skipped. NaN if the team has no robot of the relevant type.
  float const nan = std::numeric_limits<float>::quiet_NaN();
  float max_dist = nan, max_time = nan, max_trav = nan, max_coll = nan;
  float max_terrain = nan, min_min_clear = nan, min_mean_clear = nan;
  float max_close1 = nan, max_close2 = nan;
  int n_ground = 0, n_aerial = 0;

  // NaN-aware max/min (std::fmax/fmin return the non-NaN argument)
  auto upd_max = [](float &acc, float v) { acc = std::fmax(acc, v); };
  auto upd_min = [](float &acc, float v) { acc = std::fmin(acc, v); };

  for (int k = 0; k < num_vehicles_; ++k) {
    bool const is_ground = agent_types_[k] == AgentType::GROUND;
    (is_ground ? n_ground : n_aerial)++;
    if (path_[k].empty()) continue;  // Unused robot
    upd_max(max_dist, result.route_cost_distance[k]);
    upd_max(max_time, result.route_cost_time[k]);
    upd_max(max_trav, result.route_cost_traversability[k]);
    upd_max(max_coll, result.route_cost_collision[k]);
    if (is_ground) {
      upd_max(max_terrain, result.route_difficult_terrain_dist[k]);
    } else {
      upd_min(min_min_clear, result.route_min_clearance[k]);
      upd_min(min_mean_clear, result.route_mean_clearance[k]);
      upd_max(max_close1, result.route_close_dist_th1[k]);
      upd_max(max_close2, result.route_close_dist_th2[k]);
    }
  }

  std::string filename = results_path_ + "results_team.csv";
  std::vector<std::string> header = {"exp_id",
                                     "method",
                                     "map",
                                     "rnd_seed",
                                     "n_ground",
                                     "n_aerial",
                                     "max_distance_m",
                                     "max_time_s",
                                     "max_traversability_prob",
                                     "max_collision_prob",
                                     "max_difficult_terrain_dist_m",
                                     "min_min_clearance_m",
                                     "min_mean_clearance_m",
                                     "clearance_th1_m",
                                     "max_close_dist_th1_m",
                                     "clearance_th2_m",
                                     "max_close_dist_th2_m",
                                     "step_size",
                                     "cost_scaling",
                                     "lambda_good_trav",
                                     "lambda_bad_trav",
                                     "gamma_collision",
                                     "d_05_collision",
                                     "solver_seconds"};
  CSVWriter writer(filename, header);
  writer.writeRow(result.exp_id, result.method, result.map, result.rnd_seed,
                  n_ground, n_aerial, max_dist, max_time, max_trav, max_coll,
                  max_terrain, min_min_clear, min_mean_clear,
                  eval_clearance_th1_, max_close1, eval_clearance_th2_,
                  max_close2, step_size_, cost_scaling_, lambda_good_trav_,
                  lambda_bad_trav_, gamma_collision_, d_05_collision_,
                  solver_seconds_);

  RCLCPP_INFO(this->get_logger(),
              "[%s] TEAM (%dG,%dA) worst case: max dist %.2f m, max time %.2f "
              "s, max P_trav %.4f, max P_coll %.4f | GROUND max difficult "
              "terrain %.2f m | AERIAL min clearance %.3f m, min mean "
              "clearance %.3f m, max dist clearance<%.3f m: %.2f m, <%.3f m: "
              "%.2f m. Logged to %s",
              result.method.c_str(), n_ground, n_aerial, max_dist, max_time,
              max_trav, max_coll, max_terrain, min_min_clear, min_mean_clear,
              eval_clearance_th1_, max_close1, eval_clearance_th2_, max_close2,
              filename.c_str());
}

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MRVRPNode>();
  // With exit_when_done the constructor already shut down the context, and
  // spinning on an invalid context throws
  if (rclcpp::ok()) {
    rclcpp::spin(node);
    rclcpp::shutdown();
  }
  return 0;
}
