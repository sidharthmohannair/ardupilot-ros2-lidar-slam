# ArduPilot Indoor Flight Without GPS: Lidar SLAM with ROS2

![Map of the building made by the drone, with the true flight path and the path according to SLAM](docs/images/map_and_path.png)

A simulated ArduPilot drone flies through a building without GPS and without a compass. It has never seen the building before. A 360 degree lidar and SLAM tell it where it is, and a small Python planner finds the way through the doors to the goal.

It uses ROS2 Humble, Cartographer, MAVROS, Gazebo Harmonic and ArduPilot.

In simulation it reached the goal in all 16 test flights, in 12 different buildings. The SLAM position was usually about 5 cm off, and 26 cm at worst.

**SLAM** means doing two things at once: drawing a map, and using that map to know your own position. Here it takes the place of GPS.

This is a simulation for learning. It does not work in every building, see [Limits](#limits).

---

## What you need

- Ubuntu 22.04
- ArduPilot Copter 4.5.7: [SimToFly 1.3](https://simtofly.github.io/simtofly-guide/phase-1-simulation/1.3-ardupilot-sitl/)
- Gazebo Harmonic and the `ardupilot_gazebo` plugin: [SimToFly 1.5](https://simtofly.github.io/simtofly-guide/phase-1-simulation/1.5-gazebo-simulation/)
- ROS2 Humble and MAVROS: [SimToFly 2.1](https://simtofly.github.io/simtofly-guide/phase-2-ros2/2.1-ros2-installation/) and [2.2](https://simtofly.github.io/simtofly-guide/phase-2-ros2/2.2-mavros-setup/)

Install Cartographer, the Gazebo bridge and the extra MAVROS plugins:

```bash
sudo apt install ros-humble-cartographer-ros ros-humble-ros-gzharmonic-bridge ros-humble-mavros-extras
```

**Note:** `ros-humble-ros-gz` is for the older Gazebo Fortress and conflicts with this bridge.

## Build

<!-- build -->
```bash
mkdir -p ~/indoor_ws/src
cd ~/indoor_ws/src
git clone https://github.com/sidharthmohannair/ardupilot-ros2-lidar-slam.git
cd ~/indoor_ws
source /opt/ros/humble/setup.bash
colcon build
```

## Run

**Terminal 1**, Gazebo:

<!-- gazebo -->
```bash
source ~/indoor_ws/install/setup.bash
SHARE=$(ros2 pkg prefix --share indoor_slam)
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$SHARE/models
gz sim -v4 -r $SHARE/worlds/office.sdf
```

**Terminal 2**, ArduPilot:

<!-- ardupilot -->
```bash
cd ~/indoor_ws
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --add-param-file=$HOME/indoor_ws/src/ardupilot-ros2-lidar-slam/indoor_slam/config/indoor.parm
```

**Terminal 3**, Gazebo bridge, MAVROS, Cartographer and the helper programs:

<!-- launch -->
```bash
source ~/indoor_ws/install/setup.bash
ros2 launch indoor_slam indoor.launch.py
```

**Terminal 4**, the flight:

<!-- fly -->
```bash
source ~/indoor_ws/install/setup.bash
ros2 run indoor_slam fly_indoor
```

The flight prints (times removed, some lines left out):

```
[INFO] [fly_indoor]: Mode GUIDED
[INFO] [fly_indoor]: Waiting for ArduPilot to be ready
[INFO] [fly_indoor]: Armed
[INFO] [fly_indoor]: Taking off to 1.5 m
[INFO] [fly_indoor]: Goal: 21.0 m forward, -5.0 m left
[INFO] [fly_indoor]: Goal 21.6 m, nearest wall 1.9 m
[INFO] [fly_indoor]: Goal 18.0 m, nearest wall 1.0 m
[INFO] [fly_indoor]: Goal 8.1 m, nearest wall 0.6 m
[INFO] [fly_indoor]: Goal 7.2 m, nearest wall 1.1 m
[INFO] [fly_indoor]: Goal 3.3 m, nearest wall 2.4 m
[INFO] [fly_indoor]: Goal reached
[INFO] [fly_indoor]: Mode LAND
[INFO] [fly_indoor]: Landed and disarmed
```

`Goal reached` and then `Landed and disarmed` means it worked.

**Start all four terminals again for every flight.** SLAM begins its map at the place where the drone stands.

## Watch the map grow

In terminal 3, use this command in place of the other one. It also opens RViz:

<!-- launch_rviz -->
```bash
source ~/indoor_ws/install/setup.bash
ros2 launch indoor_slam indoor.launch.py rviz:=true
```

![RViz during a flight: at first only one room is on the map, at the end all four rooms](docs/images/rviz_map.png)

| In RViz | Meaning |
|---|---|
| Black | Walls that Cartographer has found |
| White | Empty space |
| Grey-green | Not seen yet |
| Red points | What the lidar sees now |
| Purple line | The path of the drone, according to SLAM |
| Small red and green cross | The drone. Red points forward, green points left |

This is Cartographer's own map, with squares of 5 cm. `fly_indoor` keeps a second, simpler map with squares of 25 cm to find the way. RViz is only for looking: the flight does not need it.

## Try another goal

```bash
ros2 run indoor_slam fly_indoor --ros-args -p forward:=9.0 -p left:=5.0
```

| Parameter | Default | Meaning |
|---|---|---|
| `forward`, `left` | 21, -5 | The goal in metres, seen from the drone at the start. A minus means right |
| `altitude` | 1.5 | Flight height in metres. Only 1.5 is tested |
| `stuck_time` | 30 | Lands after this many seconds without moving |

---

## Why it needs all these parts

| Problem | What we use |
|---|---|
| There is no GPS inside a building | A lidar and Cartographer, which find the position from the walls |
| The lidar tilts with the drone, so walls seem too far away | `flat_scan` corrects every scan |
| The drone sees walls, but does not know which way to go | A map and the A* search in `fly_indoor` |
| SLAM can get lost, and then the position is wrong | Two checks that land the drone |
| A program can crash during the flight | `land_if_silent` lands the drone |

## How it works

![Block diagram: the lidar scan goes through flat_scan to Cartographer, and its position goes through MAVROS to ArduPilot in place of GPS](docs/images/block_diagram.svg)

Green boxes are the programs in this repo.

1. `flat_scan` removes the drone's tilt from the lidar scan. A tilted drone sees the walls too far away, and sometimes the ground.
2. **Cartographer** compares every scan with the map so far. If a wall was 5 m away and is now 4 m away, the drone has moved 1 m.
3. `slam_to_ardupilot` sends this position to ArduPilot, which uses it in place of GPS. The height comes from the barometer.
4. `fly_indoor` keeps its own simple map of small squares, finds the way with [A*](#how-it-finds-the-way) twice per second and tells ArduPilot how fast to fly.
5. `land_if_silent` lands the drone if `fly_indoor` stops working.

### How it finds the way

**The problem:** flying straight to the goal ends at a wall. Turning away from every wall is not enough either: in a dead end, the drone can turn back and forth and never get out.

**The solution:** look for the whole way on the map first, then fly it. `grid_map.py` does this with **A\*** (say "A star"), a search method that is also used in games and navigation:

1. Start at the drone's square and look at the squares around it.
2. For each one, add two numbers: the cost to get there, and the straight distance that is still left to the goal.
3. Always continue from the square with the lowest sum. So the search goes towards the goal first, and turns to other ways only when it must.
4. Squares near a wall cost up to 4 times more, so the drone stays in the open when it can. Squares too close to a wall are not allowed.
5. When it reaches the goal, follow the squares back. That is the way.

The drone does not know the building at the start, so it treats unknown squares as empty. When it sees a new wall in its way, the next search finds another way.

### The setting that made it work

Cartographer guesses that the drone moves on as before, then corrects this guess with the lidar. With the default settings it trusted the guess too much. When our drone changed direction, the SLAM position went on without it, and the drone hit a wall.

This line in `config/cartographer.lua` makes it trust the lidar more:

```lua
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 20.
```

On a recorded flight, the typical error went from 283 cm to 3 cm.

### How the drone notices that SLAM is lost

A wrong position is more dangerous than no position, because the drone then flies into a wall and thinks it is safe. There are two checks:

- **Can the lidar see movement?** Between two long bare walls every scan looks the same, so SLAM cannot tell how far the drone has flown. `fly_indoor` checks if the walls point in more than one direction.
- **Do SLAM and ArduPilot agree?** ArduPilot also feels every movement with its motion sensors. If the two positions are more than 0.4 m apart, the drone stops using SLAM and lands.

## When something goes wrong

| What happened | What the drone did in our tests |
|---|---|
| Long bare corridor | Noticed that SLAM cannot work there and landed |
| SLAM lost, forced with Cartographer's default setting | Noticed it and landed, in 6 of 6 flights |
| Cartographer stopped | Landed after 1 second without a position |
| Lidar data stopped | Landed after 1 second without data |
| MAVROS stopped | ArduPilot landed by itself |
| `fly_indoor` was killed | `land_if_silent` landed the drone |
| No way to the goal | Looked around, gave up and landed |
| Ctrl+C in flight | Landed |

The drone touched no wall in any of these tests.

## Results

Each flight in a fresh simulator.

| Building | Flights | Goal reached | Path (m) | Closest to a wall (m) | SLAM error, typical (cm) | SLAM error, worst (cm) |
|---|---|---|---|---|---|---|
| `office.sdf`, four rooms | 5 | 5 | 51 | 0.26 | 4 to 5 | 21 |
| 10 random buildings with four rooms | 10 | 10 | 28 to 44 | 0.31 | 4 to 20 | 26 |
| One big hall, 24 x 20 m | 1 | 1 | 19 | 1.22 | 4 | 9 |

"Closest" is measured from the propeller tips. The errors are the distance between the SLAM position and the true position in Gazebo. "Typical" is the middle value of a flight. In one random building it was 20 cm, in all others 7 cm or less.

**Tested with:** Ubuntu 22.04, ROS2 Humble, Cartographer 2.0.9002, MAVROS 2.14.0, ArduPilot Copter 4.5.7, Gazebo Harmonic 8.15. Newer MAVROS versions are not tested here.

## Limits

- **It needs walls or objects in different directions.** In a long bare corridor it lands.
- **Doors were 1.8 m wide** in all tests. Normal doors are narrower, and are not tested.
- Walls must be vertical. The lidar is flat: it sees nothing above or below the drone.
- Nothing may move in the building.
- No stairs or different floors.
- The barometer gives the height. In a real building, a distance sensor to the ground is better.
- Simulation only. Real lidars see glass and mirrors badly.

**Do not use this on a real drone as it is.** It has only been flown in simulation.

## Related

- [ardupilot-ros2-obstacle-avoidance](https://github.com/sidharthmohannair/ardupilot-ros2-obstacle-avoidance): the same lidar drone outdoors, with GPS
- [ArduPilot: Cartographer SLAM](https://ardupilot.org/dev/docs/ros2-cartographer-slam.html): the official guide, which uses DDS in place of MAVROS

## Author

[Sidharth Mohan Nair](https://github.com/sidharthmohannair)

Part of the [SimToFly](https://simtofly.github.io/simtofly-guide/) tutorial series.

## License

[MIT](LICENSE)
