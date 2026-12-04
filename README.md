
# CHORAL: Traversal-Aware Planning for Safe and Efficient Heterogeneous Multi-Robot Routing
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.20778613.svg)](https://doi.org/10.5281/zenodo.20778613)

<p align="center">
  <img src="media/teaser.png" alt="Main image" height="250" style="margin-right: 40px;">
  <img src="media/vision.png" alt="Main image" height="250">
</p>

This repository includes the code for the paper _"CHORAL: Traversal-Aware Planning for Safe and Efficient Heterogeneous Multi-Robot Routing"_ under review in Robotics and Autonomous Systems.

The system is composed of: a heterogeneous planning, routing and coordination module; modules for metric-semantic map construction, and the individual robot navigation modules for conducting the mission. The system is fully containerized to allow easy deployment in a general and practical manner. This repository allows the execution of all the software components to further validate our contributions, and provide instructions and deployment configurations for the hardware components, which we believe will be useful for multi-robot deployment settings. 

## Repository structure

This repository contains:
- `docker-compose{-tb2/-as2}.yaml` are the entrypoints for running the system on the ground station, ground robot, or aerial platform. They define the Dockerfiles to be used to run the system in each platform, define environmental variables and map volumes to the host machine.
- `docker_gs/` folder including the ground station Dockerfile.
- `docker_tb2/`folder including the Turtlebot Dockerfile and the ROS 2 packages `tb2_system` and `optitrack_pose_broadcaster` required to run navigation on the ground robot.
- `docker_as2/` folder including the Surveyor Dockerfile and the ROS 2 package `as2_system` required to run navigation on the surveyor drone.
- `bags`, `maps`, and `results` are folders mapped as volumes inside the ground station Docker to collect persistent data. `results/paper_20261202/` holds the results of the virtual experiments of the paper.
- `paper/` scripts to run the virtual experiments of the paper and generate its tables and figures (see `paper/README.md`), with the analysis scripts in `analysis/`.
- `choral_ws` workspace including different packages used in the ground station. Specifically:
  - `sensors_tools` our package used for semantic inference on images. It is a general module including bridges for simulators, datasets and ROS 2, multiple semantic inference methods (e.g. `Trident` and `NARADIO` used in the paper), and a general interface for initializing configurations.
  - `Bloomxai` our 3D semantic voxel-based map package.
  - `mr_het_coord` the planning and coordination package implementing our heterogeneous VRP formulation, the cost computation, PRM construction, and nodes for coordination of the system (see [Planner](#planner)).

## Installation

All the system has been dockerized to ease the installation process. However, any user could follow the installation steps in the Dockerfiles to install the whole system natively. The Docker setup has been tested and is supported on Ubuntu 24.04 and 20.04 for the ground station and the companion computers.

For configuring Docker, follow the [official installation procedure](
https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository) for Ubuntu. Make sure to finish the post-installation steps for running Docker without `sudo` or add it to the commands from here. See below for configuring GPU compatibility (optional).

Once Docker (and optionally NVIDIA Container Toolkit) is installed and validated, you can build the different containers with `docker compose`, which will use the `docker-compose.yaml` file by default. Docker compose is installed by default in modern Docker versions. Thus, you can simply do:

```bash
docker compose build
```


The other `docker-compose-{tb/as2}.yaml` files are built inside the Turtlebot and Surveyor drone companion computers' respectively using:

```bash
docker compose -f docker-compose-{tb/as2}.yaml build
```

The Turtlebot's companion computer is an Intel NUC connected to the base via USB. The Surveyor drone's companion computer is an Nvidia Jetson Orin Nano set up with JetPack 6.2 [L4T >36.0] and a PX4 with firmware version v1.14.

### Configuring GPU usage (optional)

If you want to run the semantic inference module, you need to install CUDA and the NVIDIA Container Toolkit. 

#### Nvidia drivers

First, **only** if nvidia drivers are not installed, we recommend installing with:

```bash
sudo ubuntu-drivers autoinstall
```

#### CUDA

Next, if you also have to install CUDA, we recommend CUDA `12.8` (other `>12` might also work). Follow the official guide for [installing CUDA](https://developer.nvidia.com/cuda-12-8-1-download-archive?target_os=Linux&target_arch=x86_64&Distribution=Ubuntu&target_version=24.04&target_type=deb_local). Add the following to your `~/.bashrc`:

```bash
export PATH=/usr/local/cuda/bin${PATH:+:${PATH}}
export LD_LIBRARY_PATH=/usr/local/cuda/lib64${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}
```

#### Nvidia Container Toolkit

Finally, install the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html#with-apt-ubuntu-debian) to enable the use of GPU inside Docker. Remember to validate the installation by importing Pytorch and checking the compute capabilities with `print(torch.cuda.is_available())` within some virtual environment where torch is installed (see Ground Station if required).

## Running demo

To run the virtual example after building the Dockerfile for the ground station, you can run:

```bash
xhost +
docker compose up -d
docker exec -it choral_system /bin/bash
```

Once you are inside the Docker, run:
```bash
cd choral_ws
colcon build --symlink-install
source install/setup.bash
tmuxinator start -p launch-gs_virtual.yaml
# On the terminal that appears
ros2 launch mr_het_coord_ros mr_coord_virtual.launch num_agents:=2 map:=forest
```

You can set `num_agents` to 1, 2 or 4, or to `g<G>a<A>` for a team of G ground and A aerial robots (0 to 6 each). Other teams require creating specific config files in `choral_ws/src/mr_het_coord/mr_het_coord_ros/config`. You can also specify other map names. Furthermore, you can check `choral_ws/src/mr_het_coord/maps/edits` to create your own maps. The launch arguments are described in `mr_coord_virtual.launch`; the main ones are `budget_mode` (`two` or `none`), `min_success_prob` and `time_budget_slack`.

To shut everything down, you can use:

```bash
./stop_tmuxinator.bash
exit
docker compose down
```

## Planner

The planner (`mr_het_coord`, ROS 2 node `mr_het_vrp_node`) builds a PRM over the map, computes the paths between all tasks with A*, and solves a heterogeneous vehicle routing problem with OR-Tools:
- **Costs.** The accident rate of each robot type (difficult terrain for ground robots, clearance to obstacles for aerial robots) is integrated along every path, per direction of travel, sampled at the map resolution. It gives the safety cost of each arc and its integrated hazard.
- **Objective.** Weighted sum of travel time and safety cost, with a min-max term over the robots.
- **Budgets per robot.** A time budget and a risk budget R = -ln(p_min), so each route completes without accident with probability at least p_min. The time budget is computed from the length of a nearest-neighbour tour through all tasks, split among the robots in proportion to their velocities, times a slack s (`time_budget_slack`, default 3.0). The hazard is rounded up and the budgets down when converted to integers, so an integer solution satisfies the real budgets.
- **Infeasibility checks.** Before solving, the planner proves that no route set satisfies the budgets when a task cannot be reached from the depot within the budgets of any robot, or when more tasks than robots are pairwise in conflict (no robot can visit both tasks of a pair within its budgets). It also logs a lower bound on the time and risk budgets that the tasks need.
- **Two-phase search.** The first phase solves the model with the budgets as penalized soft bounds (half of the time limit, at most `phase1_max_seconds`), so the search finds a route set within the budgets; the second phase continues from it with hard budgets.

The node writes the routes of each method (`plan_hom.json`, `plan_het_two.json`), the per-robot and team results (`results.csv`, `results_team.csv`) and the resolved parameters of the run (`config_*.json`) to `results_path`.

## Reproducing the paper experiments

See `paper/README.md`. The results of the paper are in `results/paper_20261202/`; `bash paper/make_outputs.bash results/paper_20261202` regenerates the tables and figures from them.

## Real robots deployment

The real robot deployment highly depends on the specific lab setup and configurations. In the following we offer a comprehensive configuration guide for our different components. Even though specific steps might be required in other systems, we believe that this guide will ease the adoption of our multi-robot system.

### Ground Station

The ground station will run the positioning system for the motion capture system. This should be replaced by individual robot positioning systems in other scenarios. For the motion capture system, adjust the `config/ground_station/mocap4r2_optitrack.yaml` file to set the correct IPs for connecting to the Optitrack system. The ground station also runs semantic segmentation inference on images received from the Surveyor drone. Configure the open-vocabulary terms to detect in `src/sensors_tools/sensors_tools_ros/config/sensor_rs_open_trident.yaml`. Aside from building the main source code, you will have to create a virtual environment and install the `sensors_tools` package. Inside the docker, move to `choral_ws` and do:

```bash
cd choral_ws
python3 -m venv .env-sem --system-site-packages
source .env-sem/bin/activate
pip install torch torchvision torchaudio # Make sure the CUDA version is installed
cd src/sensors_tools
pip install -e .
```

Now, make sure to being sourced in the venv and rebuild the ws:

```bash
source .env-sem/bin/activate
python3 -m pip install colcon-common-extensions
python3 -m colcon build --symlink-install
source install/setup.bash
```

NOTE: the last step is a [known issue](https://github.com/ros2/ros2/issues/1094#issuecomment-2897480048) in colcon & ROS 2 when running venvs and we hope to solve it in the future.

### Tello

The Tello drone will be controlled from the ground station since it lacks any companion computer. Please, configure the `config/tello/config.yaml` to set the IP to connect to and set `rigid_body_name` to the rigid body ID.

### Mavlink

The drone used as a Surveyor is commanded through mavlink using a companion computer. It uses Aerostack2 following the [project_mavlink](https://github.com/aerostack2/project_mavlink) approach. Please, configure inside your drone the `config/config.yaml` to modify the following:
- Since we are using Optitrack, set `rigid_body_name` to the rigid body ID.
- Match your specific PX4 / Mavros configuration.

## Citation

Please, if you use the code in this repository, cite the original source.

## Acknowledgements

We would like to thank the work of Nav2 and Aerostack2 ROS 2 packages. We would also like to thank Trident and RayFronts authors for open-sourcing their semantic inference implementations.
