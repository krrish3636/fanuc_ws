# FANUC pick-and-place cell (ROS 2 Humble + MoveIt 2 + MTC + Gazebo Fortress)
 
A simulated factory cell: a 6-axis FANUC-style arm (M-10iA dimensions) with a 2-finger gripper
picks 3 parts from a fixture and places them on a pallet. MoveIt Task Constructor (MTC) plans
every cycle; Gazebo Fortress simulates the physics.
 
Built step by step from the *FANUC Pick-and-Place Learning Guide* (written for Ubuntu 24.04 / Jazzy /
Gazebo Harmonic) and adapted to **Ubuntu 22.04**.
 
## Stack
 
| Piece | Version used |
|---|---|
| OS | Ubuntu 22.04 |
| ROS 2 | Humble |
| MoveIt 2 | Humble (apt) |
| MoveIt Task Constructor | `humble` branch, built from source |
| Simulator | Gazebo Fortress (`ign gazebo`) + `gz_ros2_control` |
| Python | 3.10 |
 
## Packages (`src/`)
 
| Package | Type | What it is |
|---|---|---|
| `fanuc_description` | URDF | Robot body: 6 revolute joints + 2 prismatic fingers, simple box/cylinder shapes |
| `fanuc_moveit_config` | config + launch | SRDF, KDL IK, OMPL, controllers, mock and Gazebo launch files, generated world |
| `fanuc_pick_place` | config + script | `workcell.yaml` (the ONE description of the cell) and `generate_world.py` |
| `fanuc_gripper_control` | Python | `gazebo_grasp_bridge`: keeps Gazebo's grasp joints in step with MoveIt |
| `fanuc_mtc` | C++ | `task_manager`: MTC pick-and-place, services, status, `fanuc_cell.launch.py` |
 
## How it works (one line each)
 
- **task_manager** decides what to do and plans each part with MTC:
  open -> move -> approach -> attach -> close -> lift -> move -> lower -> open -> detach -> retreat.
- **move_group** (MoveIt) plans collision-free motion and executes the MTC solution
  (`ExecuteTaskSolutionCapability`).
- **ros2_control** controllers (`fanuc_controller`, `gripper_controller`) move the joints in Gazebo.
- **gazebo_grasp_bridge** watches MoveIt's attached objects and sends attach/detach to Gazebo
  DetachableJoints, so a held part is glued to the gripper in simulation.
 
## Install dependencies
 
```bash
sudo apt install ros-humble-desktop ros-humble-moveit ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-xacro python3-colcon-common-extensions python3-yaml
```
 
MoveIt Task Constructor (humble branch) from source, in its own workspace:
 
```bash
mkdir -p ~/mtc_ws/src && cd ~/mtc_ws/src
git clone -b humble https://github.com/moveit/moveit_task_constructor.git
cd ~/mtc_ws && source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "source ~/mtc_ws/install/setup.bash" >> ~/.bashrc
```
 
## Build
 
```bash
git clone git@github.com:krrish3636/fanuc_ws.git ~/fanuc_ws
cd ~/fanuc_ws
source /opt/ros/humble/setup.bash && source ~/mtc_ws/install/setup.bash
python3 src/fanuc_pick_place/scripts/generate_world.py   # writes the Gazebo world from workcell.yaml
MAKEFLAGS=-j2 colcon build --symlink-install
source install/setup.bash
```
 
## Environment (put in `~/.bashrc`, then open NEW terminals)
 
```bash
source ~/fanuc_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1     # every terminal must have the same value
export IGN_IP=127.0.0.1         # Gazebo transport stays on this computer
```
 
Gazebo/ROS discovery needs multicast on the loopback interface. Check with `ip link show lo`
(it must say `MULTICAST`). To turn it on at every boot:
 
```bash
sudo tee /etc/systemd/system/lo-multicast.service > /dev/null << 'UNIT'
[Unit]
Description=Multicast on loopback for ROS 2 and Gazebo
After=network-pre.target
[Service]
Type=oneshot
ExecStart=/usr/sbin/ip link set lo multicast on
RemainAfterExit=yes
[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload && sudo systemctl enable --now lo-multicast.service
```
 
Optional helper to stop every leftover process before a launch:
 
```bash
fanuc_clean() { pkill -9 -f /opt/ros/humble; pkill -9 -f fanuc_ws; pkill -9 -f "ign gazebo"; rm -f /dev/shm/fastrtps_*; ros2 daemon stop > /dev/null 2>&1; echo "clean"; }
```
 
## Run
 
```bash
fanuc_clean   # only BEFORE a launch, never while one runs
ros2 launch fanuc_mtc fanuc_cell.launch.py auto_start:=true
```
 
| Option | Meaning |
|---|---|
| `auto_start:=true` | run one cycle by itself ~10 s after start-up |
| `gazebo_gui:=false` | Gazebo without its window (faster) |
| `gazebo:=false` | no Gazebo: mock robot (MoveIt + RViz only) |
 
Step by step instead of one launch:
 
```bash
ros2 launch fanuc_moveit_config gazebo_moveit.launch.py   # terminal 1
ros2 launch fanuc_mtc task_manager.launch.py              # terminal 2
```
 
### Services (`std_srvs/srv/Trigger`)
 
```bash
ros2 service call /fanuc/start_pick_place std_srvs/srv/Trigger   # one cycle, all parts
ros2 service call /fanuc/reset_scene      std_srvs/srv/Trigger   # parts back to their nests (MoveIt + Gazebo)
ros2 service call /fanuc/home             std_srvs/srv/Trigger
ros2 service call /fanuc/open_gripper     std_srvs/srv/Trigger
ros2 service call /fanuc/close_gripper    std_srvs/srv/Trigger
ros2 service call /fanuc/stop             std_srvs/srv/Trigger   # stop planning and motion now
```
 
### Topics to watch
 
```bash
ros2 topic echo /fanuc/status        # IDLE / RUNNING part 1/3 socket_box: moving / ...
ros2 topic echo /fanuc/grasp_state   # MoveIt vs Gazebo attach state of each part
```
 
## Change the cell
 
1. Edit `src/fanuc_pick_place/config/workcell.yaml` (objects, parts, pick/place poses, grasp sizes).
2. `python3 src/fanuc_pick_place/scripts/generate_world.py`
3. `colcon build --symlink-install`, then launch again.
 
Tuning (speeds, approach/lift distances, finger clearance, planning): `src/fanuc_mtc/config/task.yaml`.
 
## Troubleshooting
 
| Symptom | Fix |
|---|---|
| `service '/get_planning_scene' not advertised yet` forever | terminals have different `ROS_LOCALHOST_ONLY`: open new terminals |
| `Controller already loaded` / `Failed to configure` | an old Gazebo is still running: `fanuc_clean`, launch again |
| `jump back in time`, RViz crashes | two `/clock` publishers (leftover bridge): `fanuc_clean` |
| `Network is unreachable` floods | `IGN_IP=127.0.0.1` and loopback multicast (see above) |
| `already on the pallet: skipped` | call `/fanuc/reset_scene` first |
| `busy, try again when /fanuc/status says IDLE` | wait for the current job, or call `/fanuc/stop` |
| `no plan found. Stages that failed: ...` | the named stage failed: check reach and poses in `workcell.yaml` |
