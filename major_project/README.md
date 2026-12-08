# Tour Guide TurtleBot: CS 4023/5023 Major Project -- Jayce Easter, Masiko Mamba

A tour guide for the OU TurtleBot 4 that plans the tour for you. You tell it how much time you
have, and it picks which stops to show, finds the shortest order to visit them, and leads you
around REPF B4. If something blocks a stop, it skips it and replans the rest of the tour on the fly.

This folder started as a copy of our Project 2 folder. The `reactive_tb4` package (Projects 1 and 2)
is still here and still runs on its own. The new package, `tour_guide_tb4`, builds on top of it.
Our write-up is in [docs/major_project/Tour_Guide_TurtleBot_Project_Report.pdf](docs/major_project/Tour_Guide_TurtleBot_Project_Report.pdf)
and the code is explained in [docs/major_project/Tour_Guide_Code_Documentation.pdf](docs/major_project/Tour_Guide_Code_Documentation.pdf).

## How it works: a hybrid robot with three layers

| Layer | What it does | Where |
|---|---|---|
| Top: tour planner (deliberative) | Picks the stops that fit the time limit, the shortest order (Held-Karp), and long or short scripts | `planner.py`, `tsp.py`, `grid_map.py` |
| Middle: tour controller | State machine: undock, drive to each stop, check the AprilTag, present, check the visitor is following, go home, dock | `tour_logic.py`, `tour_controller.py` |
| Bottom: Nav2 + Project 1 safety layer (reactive) | Nav2 drives and dodges people and chairs; our Project 1 behaviors stop and back up on a bump and let a held key take over | `safety.py`, `safety_layer.py`, `config/nav2.yaml` |

How the planner keeps the tour smooth:

1. **Measure real distances.** Grow the walls and furniture by the robot's radius, then run Dijkstra
   from every stop. Distance / 0.2 m/s + 5 s per leg for turning = travel time.
2. **Find the best order.** Exact Held-Karp for 12 stops or fewer, nearest neighbor + 2-opt above that.
3. **Fit the time limit.** Switch the least important stops to their short scripts first. If it still
   doesn't fit, drop the stop with the lowest priority per second saved and re-solve. Required stops
   (the welcome stop) are never dropped.
4. **Recover from problems.** Each leg has a timeout from its expected time. A failed or timed-out stop
   gets one more try, then it is skipped and the rest is replanned with only the time that's left.
5. **Replan at every stop**, not just on failure, and **switch to the short script** at a stop if the
   tour is running late.

On our sim map the full 6-stop tour plans to about 4.4 minutes:

```
$ ros2 run tour_guide_tb4 plan_tour
6 stops, 4.4 min: welcome -> turtlebot_fleet -> workbench -> project_showcase -> poster_boards -> lab_corner
$ ros2 run tour_guide_tb4 plan_tour --limit 150 --png route.png
4 stops, 2.5 min: welcome -> poster_boards (short) -> project_showcase (short) -> turtlebot_fleet (short) | dropped lab_corner, workbench
```

## What we reuse from Projects 1 and 2

| From | Reused as |
|---|---|
| P1 `HaltOnBump` | Stops on contact. Hardware uses the Create 3 bump reflex and can pass a bounded, straight Nav2 reverse during sustained front contact. |
| P1 `KeyboardTeleop` | Safety layer priority 2: hold a key to take over from the tour, let go to hand it back |
| P1 obstacle avoidance | Check the smoothed Nav2 drive command against the front scan and request a Nav2 waypoint in an observed opening when the current drive is obstructed. |
| P1 `PriorityArbiter` | Runs the safety layer. The same "higher priority always wins" idea is why operator commands (pause, skip, end) always beat the plan |
| P1 left/right front clearance | The tour computes clearance from the body using the LiDAR mounting transform and checks whether the obstacle lies in the commanded arc. |
| P1 Gazebo world + launch (GZ_IP / world path fix, RViz) | `b4_sim.launch.py` loads our own REPF B4 world the same way |
| P2 `use_sim_time` follows `sim` | Same switch in `tour_guide.launch.py`, so `sim:=false` runs on the real robot |
| P1 occupancy mapper | **Replaced**: the planner needs a fixed map, so we use a saved map with AMCL |

## Front LiDAR avoidance during a tour

During a tour, Nav2 keeps the current exhibit goal and updates its path at 1 Hz.
The filter passes a clear drive command and checks an obstructed drive for
a continuous opening in the front scan. The default opening must fit a
0.35 m robot plus 0.03 m clearance on each side. The filter checks the
approach to a point 0.85 m away and can request an in-place turn for up to
two seconds. Nav2's collision monitor checks the steering command.

During an active leg the tour controller gives Nav2 a temporary goal in the
opening, fixed in the map at the scan time. Look for `Planning through LiDAR
opening` and watch the Nav2 Plan in RViz move toward that point. Once Nav2
reaches the waypoint, it plans back to the original destination. If Nav2
cannot reach the waypoint, it retries the original destination under the
existing leg timeout. Pause, skip and end supersede an active detour.
If the scan shows no suitable opening the filter holds the obstructed drive.

To check this on the robot, observe the path in RViz and the `LiDAR steering`
messages in the launch terminal. With a chair partly blocking the path on the
left, look for a Nav2 detour or `avoid right`, then `nav` as the path clears.
Repeat on the opposite side and with both sides obstructed. For a hold, compare
`ros2 topic echo /tour_cmd_vel` (requested steering) with
`ros2 topic echo /nav_cmd_vel` (after collision monitoring).

## Layout

```
reactive_tb4/                     Projects 1 and 2 (unchanged except trailing whitespace in the launch file)
tour_guide_tb4/
  config/b4_layout.yaml           REPF B4 walls, boards, tables, dock -> makes the world AND the map
  config/stops.yaml               stops: pose, priority, required, long/short script, AprilTag id
  config/tour_params.yaml         our nodes' settings
  config/nav2.yaml                Nav2 (AMCL, Regulated Pure Pursuit, costmaps); output -> nav_cmd_vel
  config/slam.yaml                SLAM Toolbox, for making the real B4 map
  config/apriltag.yaml            apriltag_ros (tag36h11, 10 cm)
  launch/tour_guide.launch.py     everything: sim or real robot, Nav2, tour nodes, RViz
  launch/b4_sim.launch.py         Gazebo + TurtleBot 4 on its dock in REPF B4
  launch/slam_mapping.launch.py   make the real map
  maps/repf_b4.pgm/.yaml          generated sim map
  worlds/repf_b4.sdf              generated Gazebo world
  web/index.html                  the button page
  tour_guide_tb4/
    planner.py      tour planner (no ROS)           tsp.py         Held-Karp, NN + 2-opt (no ROS)
    grid_map.py     map loading, inflation, Dijkstra layout.py     layout -> world + map (no ROS)
    tour_logic.py   tour state machine (no ROS)     stops.py       stops file (no ROS)
    commands.py     "start all 180" parsing         speech_parse.py "I have five minutes" -> start all 300
    follower.py     person behind the robot?        safety.py      safety layer arbiter (no ROS)
    speed_log.py    leg times -> measured speed     speaker.py     espeak
    plan_tour.py    plan + draw a route without the robot
    tour_controller.py  ROS node: planner + state machine + Nav2/Create 3 actions
    safety_layer.py     ROS node: Project 1 behaviors between Nav2 and cmd_vel
    voice_command.py    ROS node: Vosk speech -> /tour/command
    web_panel.py        ROS node: Start/Pause/Resume/Skip/End web page
  test/             unit tests (fake robot on a fake clock) + flake8 / pep257
docs/major_project/ project report, code documentation, route figures
docs/project2/      Project 2 documents (moved here from the top of the folder)
tools/gen_world.py  Project 1's room_hall world generator
```

## Install (Ubuntu 24.04, ROS 2 Jazzy)

On top of the Project 1 setup (ROS 2 Jazzy + TurtleBot 4 simulator, see `SETUP_WINDOWS_PC.md`):

```bash
sudo apt install -y ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard espeak
# optional extras
sudo apt install -y ros-jazzy-apriltag-ros ros-jazzy-apriltag-msgs     # AprilTag check
pip3 install --user --break-system-packages vosk sounddevice             # voice commands
wget https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip && unzip vosk-model-small-en-us-0.15.zip -d ~/
```

From the directory containing `major_project/`, copy it into a new workspace as shown
below. For an existing lab workspace, update the package sources there and keep your
measured map and stops. The explicit build paths select the tour's copy of `reactive_tb4`.

```bash
mkdir -p ~/ros2_ws/src && cp -r major_project ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --base-paths src/major_project/reactive_tb4 src/major_project/tour_guide_tb4
source install/setup.bash
```

## Run it in Gazebo

```bash
export ROS_DOMAIN_ID=42
ros2 launch tour_guide_tb4 tour_guide.launch.py
```

Wait for Nav2 to come up (RViz shows the map and the robot on its dock), then start a tour:

```bash
ros2 topic pub --once /tour/command std_msgs/String "data: 'start all 180'"   # all stops that fit in 3 min
ros2 topic pub --once /tour/command std_msgs/String "data: 'start welcome,lab_corner'"
ros2 topic pub --once /tour/command std_msgs/String "data: 'plan all 120'"    # preview only, no driving
ros2 topic pub --once /tour/command std_msgs/String "data: 'pause'"           # also resume, skip, end
ros2 service call /tour/skip std_srvs/srv/Trigger                             # services work too
ros2 topic echo /tour/status
```

Keyboard override (goes through the safety layer, same as Project 1):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=keyboard/cmd_vel
```

Extras, all off by default:

```bash
ros2 launch tour_guide_tb4 tour_guide.launch.py voice:=true     # say "I have five minutes"
ros2 launch tour_guide_tb4 tour_guide.launch.py web:=true       # buttons at http://<laptop-ip>:8080
ros2 launch tour_guide_tb4 tour_guide.launch.py tags:=true      # AprilTag check (real robot)
ros2 launch tour_guide_tb4 tour_guide.launch.py follower:=true  # "Please follow me" check (real robot)
```

## Moving to the real robot in REPF B4

1. Connect to the robot the same way as Project 2 (same `ROS_DOMAIN_ID` as the robot; add
   `namespace:=/<name>` if the lab robot uses a namespace).
2. The package includes the saved B4 SLAM map and its matching `config/stops_real.yaml`.
   To map a changed room, run `ros2 launch tour_guide_tb4 slam_mapping.launch.py` and save the new map.
3. The included exhibit poses were selected on the map. The dock and home poses are estimates.
   Check them against the physical room in RViz before driving. For different positions, copy
   the real stops file and update the poses in that map's frame.
4. Print tags 0 to 5 (tag36h11, 10 cm) and put them on stands at the stops.
5. Start with the packaged real map and stops. For your own measured files, pass
   `map:=` and `stops:=` with their actual paths.
   ```bash
   ros2 launch tour_guide_tb4 tour_guide.launch.py sim:=false \
       web:=true web_port:=8000
   ```
6. Wait for the map server and AMCL to report `active`. In RViz use **2D Pose Estimate**
   at the robot's actual position and heading. Check that the scan lines up with the walls.
   The controller starts the navigation lifecycle manager's activation sequence once it
   sees the map-to-base transform. The web panel shows progress and accepts Start after
   activation succeeds. If the robot reports that it is docked, Start can send the
   Create 3 undock action before localization. Allow space to undock, set its pose if needed,
   and the requested tour proceeds after Nav2 activates. End cancels a tour waiting for Nav2.
   If you know the dock pose in this map, `set_initial_pose:=true`
   enables automatic seeding while the robot reports that it is docked.
7. After a few tours, `ros2 run tour_guide_tb4 leg_stats` shows the real average speed; set
   `use_logged_speed: true` in `config/tour_params.yaml` to plan with it instead of 0.2 m/s.

### Checking the lab launch

On hardware, native bump recovery depends on the Create 3 bump reflex. The Jazzy
Raspberry Pi republisher exposes selected base interfaces. The lab PC can receive
hazards and odometry even when it cannot query the base's motion-control parameters.
Discover the public node and topic names in the same ROS environment as the tour:

```bash
ros2 node list | grep -E '/(safety_layer|create3_republisher|motion_control)$'
ros2 topic list -t | grep -E '/(hazard_detection|safety/active_behavior|nav_cmd_vel|cmd_vel|odom) '
```

Use the namespace of your robot. If the public motion-control node is listed, query
`reflexes_enabled` and `reflexes.REFLEX_BUMP` on that node. Otherwise the base settings
remain unknown from this check. See the
[TurtleBot 4 Create 3 republisher documentation](https://turtlebot.github.io/turtlebot4-user-manual/software/create3.html).

While the robot is stopped, compare `safety/active_behavior`, `hazard_detection`,
and the linear x components of `nav_cmd_vel` (collision-monitor output) and `cmd_vel`
(command to the base). With the current hardware launch, the safety layer's
`base_bump_reflex` parameter is true. This parameter selects project behavior and
does not report the firmware setting. During sustained contact the tour can pass a straight reverse from
Nav2's collision monitor if recent odometry and hazard reports show only a bumper event.
After 0.35 s of eligible held contact during an active tour leg, the controller
cancels the current Nav2 goal, waits for the cancellation result and checks contact
again. If the same contact persists, it requests one Nav2 BackUp (0.10 m at
0.08 m/s with a three-second allowance). Nav2 checks the maneuver and passes
its velocity through the collision monitor. The tour resumes the interrupted
waypoint, exhibit or home target when the backup ends. The final contact
gate caps reverse at 0.10 m/s, 0.15 m and three seconds with the default settings.
Hardware adds no fixed reverse after release. A `BACKUP_LIMIT` warning identifies a
base restriction on reverse travel. The simulator retains its distance-limited backup
after release with a timeout if odometry shows no progress.

With the packaged Nav2 configuration, `Failed to make progress` means the path
follower missed its 0.30 m movement requirement over 15 seconds. Its first recovery
for this error requests a 0.10 m Nav2 backup at 0.08 m/s with a three-second
allowance. After the backup succeeds, Nav2 requests a collision-checked 45-degree
left turn. If Nav2 predicts a collision on that turn, it tries right. After a
successful turn it retries path following. If this recovery fails, Nav2 clears
the local costmap and retries. The request still goes through Nav2's collision
checks and the hardware safety layer. The tour supplies the installed XML path
in each NavigateToPose goal, including retries and the return home. Run
`ros2 param get /tour_controller tour_behavior_tree` to check the selected path
before moving. Each goal logs `Requesting NavigateToPose with behavior tree:`
followed by that path. Nav2 reports a load error if it cannot open or parse the
requested tree. A custom `tour_behavior_tree` path must be readable on the Nav2
host. An empty string delegates tree selection to Nav2.

During a sustained stop, the safety layer prints `Bumper hold` with its reason.
If the reason is stale hazard data, run `ros2 topic hz /hazard_detection` on the
lab PC while the robot is idle. This project needs reports at intervals shorter
than 0.5 s during contact. On Create 3 firmware supporting change-only reporting,
check the base's **Application → Configuration → Application ROS 2 Parameters
File**. If configured for change-only reporting, set
`hazards_pub_fixed_period_ms: 100` and `publish_hazard_msgs: true` in the existing
`robot_state` node's `ros__parameters` section. Preserve its namespace and the
other parameters. Save and restart the base application while the tour is stopped,
then check for about 10 Hz from the public hazard topic before relaunching.
See the [Create 3 hazard publication settings](https://iroboteducation.github.io/create3_docs/releases/h_2_5/)
and the [base configuration instructions](https://iroboteducation.github.io/create3_docs/webserver/application/).

Run these in a second terminal with the same ROS environment and domain. The examples
assume the robot has an empty namespace. For a namespaced robot, prefix the node and
topic names and remap `/tf` and `/tf_static` in the TF command.

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 topic echo /map --once --qos-durability transient_local --field info
ros2 topic hz /scan                       # Ctrl+C after collecting samples
ros2 run tf2_ros tf2_echo map base_link   # wait for repeated Translation values
ros2 lifecycle get /bt_navigator          # active after navigation startup
```

If both localization nodes stay unconfigured, check the **launch terminal** for the
first lifecycle manager error. A `symbol lookup error` naming
`libnav2_lifecycle_manager_core.so` and `diagnostic_updater` means the manager could
not load a compatible shared library. On the lab host, these read-only commands show
the selected package prefix, installed versions, and unresolved relocations for the
original system library. Run the library check in the environment that produced the error.

```bash
ros2 pkg prefix nav2_lifecycle_manager
apt-cache policy ros-jazzy-nav2-lifecycle-manager ros-jazzy-diagnostic-updater
ldd -r /opt/ros/jazzy/lib/libnav2_lifecycle_manager_core.so 2>&1 | grep -E 'diagnostic_updater|undefined symbol|not found'
```

Have the lab administrator align Nav2 and its dependencies from the same Jazzy
repository snapshot. Check again from a shell sourced with the repaired system and
workspace, with any temporary library overlays removed from that shell.

To verify the web panel without moving the robot, request a plan through the same
HTTP and ROS command path used by the Start button.

```bash
curl -fsS http://localhost:8000/status
curl -fsS --data 'plan all 180' http://localhost:8000/command
```

The first response should contain the controller's `state`. The second should give a
route summary. An empty `{}` or a no-reply message means the panel has yet to receive
the corresponding controller message. If the panel reports an occupied port, use
`ss -ltnp 'sport = :8000'` to identify the listener, or choose an unused `web_port`.

## Tests and tools

```bash
colcon test --packages-select reactive_tb4 tour_guide_tb4 && colcon test-result --verbose
```

The tests run full tours against a fake robot on a fake clock: blocked stops, a stop that fails once,
goals that hang (timeouts), pauses, skip and end, time limits, running late (short scripts), replanning
after slow driving, the AprilTag search and re-localize, the follower check, teleop freezing the leg
timer, and a failed undock. Plus the planner (Held-Karp vs brute force, 2-opt, time limits, unreachable
stops), the layout (the committed world and map match the layout file), the voice parser, the follower
check, the safety layer priorities and the leg log.

The planner and layout code have no ROS imports, so they also run straight from the source folder:

```bash
cd tour_guide_tb4
PYTHONPATH=../reactive_tb4 python3 -m tour_guide_tb4.plan_tour --limit 180 --png route.png
python3 -m tour_guide_tb4.layout          # after editing config/b4_layout.yaml
```

Voice accuracy on recorded clips (a CSV with `file,expected` columns, e.g. `five_min.wav,start all 300`):

```bash
ros2 run tour_guide_tb4 voice_eval clips/labels.csv
```

## Status

- Done and tested without ROS: planner, tour state machine, safety layer logic, voice parser,
  follower check, layout -> world + map, leg log (79 unit tests, flake8 and pep257 clean).
- Written but not run yet: the ROS nodes and launch files have not been run in Gazebo or on the
  robot. No ROS install was available while writing them, so expect some fixes on the first Gazebo run
  (that's step 1 of our plan in the report).
- Still to do on hardware: confirm the dock, home and exhibit poses on the saved map, tuning, testing
  with people walking around, and practicing the demo.
