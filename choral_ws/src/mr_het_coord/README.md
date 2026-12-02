# mr_het_coord

Heterogeneous multi-robot task allocation and routing of CHORAL.

- `mr_het_coord`: C++ library with the maps, the PRM and A* planners, and the VRP solver (`VRPSolver`, OR-Tools) with the traversal-aware costs, the time and risk budgets per robot and the infeasibility checks.
- `mr_het_coord_ros`: ROS 2 nodes (`mr_het_map_node` publishes the map, `mr_het_vrp_node` plans the routes), launch files, robot-team and map configurations, and the experiment scripts in `scripts/`.
- `maps`: the virtual maps (0 obstacle, 125 difficult terrain, 200 task, 255 free) and their editable sources in `maps/edits`.

See the Planner section of the repository README for the formulation and `paper/README.md` for the experiments of the paper.
