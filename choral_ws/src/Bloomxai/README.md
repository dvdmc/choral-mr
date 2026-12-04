# Bloomxai

3D semantic voxel map of CHORAL.

![Bloomxai](doc/bloomxai.png)

- `bloomxai_map`: C++ library with the voxel map (occupancy and semantics per voxel) and the 2D grid map for the planner, with cells marked as obstacle, task, difficult terrain or free (in this order of precedence).
- `bloomxai_ros`: ROS 2 node that builds the map from the semantic point clouds and publishes it as markers and as the 2D grid map (`grid_map`).

See the repository README for how it is used in the system.
