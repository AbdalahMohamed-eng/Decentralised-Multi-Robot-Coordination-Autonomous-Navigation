# LangRobot: seven car-like robots that explore together

Seven small Ackermann robots (they steer like cars) drive in formation, divide a hall among themselves and build one common map.
ROS 2 Humble, Gazebo Fortress, Nav2, SLAM Toolbox. Final-year project.

![Seven robots divide the warehouse and map it, replay of a Gazebo run](docs/images/mission.gif)

*Replay of the Gazebo run `n7_rel_r19`: 99.4 % of the warehouse in 194 s of simulated time, no collision.*

| The common map after the mission | Seven robots assembled as a wedge |
|---|---|
| ![Common map with the areas and the ways of the robots](docs/images/final_map.jpg) | ![Seven robots in a wedge in the simulated warehouse](docs/images/formation_wedge.jpg) |

**Everything here is simulation.** What ran in Gazebo and what was only calculated is marked in every document.

| What the team can do | State | Guide |
|---|---|---|
| Explore a hall with sector division and build one map | ran in Gazebo, 2 to 7 robots, in the warehouse and factory | [sector division](docs/features/sector-division.md) |
| Leader decides: cut the hall vertically or horizontally | tested offline; horizontal ran once in Gazebo and hit the time limit | [direction choice](docs/features/direction-choice.md) |
| Merge the maps of all robots | ran in Gazebo | [map merging](docs/features/map-merging.md) |
| Drive into a formation from scattered places | ran in Gazebo, 7 robots | [formations](docs/features/formations.md) |
| Leader with LiDAR, six followers without | ran in Gazebo | [leader and followers](docs/features/leader-followers.md) |
| Depth cameras instead of LiDARs | ran in Gazebo, up to 4 robots; slower | [sector division](docs/features/sector-division.md#sensors) |
| Make a 3D model of the hall from photos | in the branch `feature/2d-to-3d`; photos from Gazebo runs with 7 robots, the 3D part was calculated afterwards | [2D to 3D](https://github.com/AbdalahMohamed-eng/Decentralised-Multi-Robot-Coordination-Autonomous-Navigation/blob/feature/2d-to-3d/docs/features/2d-to-3d.md) |
| Physical robots | **never run on a robot** | [readiness](docs/hardware/LANGROBOT_REAL_ROBOT_READINESS.md) |

## The hall in 3D, from photos

Seven robots drive through the factory and take photos with their front camera. A depth camera or a neural network says how far away every pixel is, and all photos together become
one 3D model of the hall.

![Six photos the robots took in the simulated factory](docs/images/factory_photos.jpg)

*The factory, seen by the robots (Gazebo run `n7_pictures_real2`).*

![3D model of the factory, made from 499 photos](docs/images/factory_3d_fast3.jpg)

*3D model from only 499 photos (Gazebo run `n7_fast3`, seven robots, 565 s of simulated time). Distances from the simulated depth camera, with the measuring errors of a real one added:
99 % of the points are within 10 cm of the true hall, 95 % of the hall is found.*

![Right wall of the factory in two runs](docs/images/right_wall_before_after.jpg)

*The right wall in two runs. Above: no robot had driven behind the last rack. Below: one has.*

![3D model of the factory, made from 3414 photos](docs/images/factory_3d_from_photos.jpg)

*The same hall from 3414 photos of another run, distances from the network: 82 % of the points are within 10 cm of the true hall, 93 % of the hall is found. The network had learned most of this
hall; in a part it had not learned, 67 % are right and 77 % found.*

| From a photo to distances (red near, blue far) | A part of the hall with the distances of a depth camera |
|---|---|
| ![Photo, true distance, network before and after training](docs/images/photo_to_distance.jpg) | ![Racks, machines and gates in 3D](docs/images/factory_3d_depth_camera.jpg) |

*Right: 880 photos, with the measuring errors of a real camera added: 95 % of the points are right, 94 % found.*

The code is in the branch `feature/2d-to-3d`, not in `main`: [how to use it](https://github.com/AbdalahMohamed-eng/Decentralised-Multi-Robot-Coordination-Autonomous-Navigation/blob/feature/2d-to-3d/docs/branches/2d-to-3d.md), [how it works](https://github.com/AbdalahMohamed-eng/Decentralised-Multi-Robot-Coordination-Autonomous-Navigation/blob/feature/2d-to-3d/docs/features/2d-to-3d.md).

## Install

Ubuntu 22.04 with the [ROS 2 Humble repository](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).

```bash
./install.sh
```

It lists what is missing, asks, installs it and builds. Details and problems: [docs/install.md](docs/install.md).

## Use

```bash
./langrobot
```

asks for the number of robots, the distance between them, the formation and the world, and starts. The same without questions:

```bash
./langrobot explore --robots 7 --distance 0.8 --formation wedge --world warehouse --watch
```

Every command: [docs/features/terminal.md](docs/features/terminal.md).

## Folders

```
langrobot            the command            install.sh    installer          docs/     documentation
langrobot.bash       for a second terminal  tools/        writes the node reference
src/langrobot_mapscale     exploring, mapping, sector division, worlds, offline simulator, scoring
src/langrobot_formation    formations, followers, assembly planner, ultrasonic safety
src/langrobot_bringup      launch and run scripts of the leader-follower simulation
src/langrobot_msgs         messages and services
src/langrobot_cli          the ./langrobot command
src/ackermann_*            the robot itself: model, controllers, motor driver, voice agent (upstream project)
runs/                      results of your runs (not in git)
```

Documentation index: [docs/README.md](docs/README.md). The single robot this project is built on, with its voice agent: [docs/single-robot.md](docs/single-robot.md).

## Branches

| Branch | Content |
|---|---|
| `main` | the newest version with all features, except the ones marked "not yet in `main`" |
| `feature/formation` | leader and followers, driving into a formation |
| `feature/sector-division` | dividing the hall, exploring, merging the maps |
| `feature/leader-direction` | the leader chooses a vertical or horizontal division |
| `feature/depth-camera` | robots with a depth camera instead of the LiDAR |
| `feature/2d-to-3d` | not yet in `main`: photos of the robots become a 3D model of the hall; camera of the real robot |
| `feature/terminal` | the `./langrobot` command, installer, automatic checks |

## Credits and licence

Author: Abdalah Mohamed Saad. The robot itself (`src/ackermann_*`: model, controllers, motor driver, voice agent) comes from
[ackermann_robot](https://github.com/sseifsalama/ackermann_robot) by sseifsalama. Licence: [Apache 2.0](LICENSE).
