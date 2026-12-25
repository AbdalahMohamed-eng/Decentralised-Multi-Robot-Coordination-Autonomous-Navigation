# The camera on a real robot

How to put the depth camera on a robot, check it, take pictures and make the 3D hall.

> **Never done with a real camera.** Tested in Gazebo: the start of a robot as below, one robot, with a stand-in for the camera driver (millimetres, lens data, another picture size,
> errors in the depth): it drove and mapped ([5bs](../TEST_RESULTS.md)). That was with the assumed camera `rgbd_mast`. The numbers of the D455 (`d455_mast`) come from its data sheet;
> with them seven simulated robots mapped the warehouse once ([5bw](../TEST_RESULTS.md): no collision, 4 near-collisions).
>
> First read [LANGROBOT_REAL_ROBOT_READINESS.md](LANGROBOT_REAL_ROBOT_READINESS.md). **Without an emergency stop and without working ultrasonic sensors the robot must not drive.**

## 1. The camera: Intel RealSense D455

Chosen by the owner on 2026-12-24. Values of the [data sheet](https://docs.clearpathrobotics.com/assets/files/clearpath_robotics_017103-TDS2-80efb31ac3e573ef412db1cbfe285e63.pdf)
(337029-013), used in `src/langrobot_mapscale/config/sensors.yaml`, profile `d455_mast`:

| | D455 | What it means for us |
|---|---|---|
| Field of view, depth | 87 x 58 degrees | as assumed in width; in height 5 degrees less than the camera simulated so far |
| Nearest distance | 0.35 m at 848 x 480; 0.52 m at 1280 x 720 | **use 848 x 480**. Closer, only the ultrasonic sensors help |
| Farthest | "ideal" from 0.6 to 6 m | the software uses 6 m |
| Error of the depth | within 2 % up to 4 m | the simulation uses 1 % plus noise |
| Where the depth is measured from | the **left lens**, 47.5 mm beside the tripod screw | the software knows it, if the screw is on the middle line of the robot |
| Left edge of the depth picture | a strip without depth: 5 % of the width at 1 m, 10 % at 0.5 m | "not seen", never "free" |
| Colour | 90 x 65 degrees, 1280 x 800, global shutter | wider than needed; the software cuts out the part the network was trained with |
| Size, weight | 124 x 29 x 26 mm, 116 g | fits the robot, which is 155 mm wide |
| Cable | USB 3 | over USB 2 it sends 848 x 480 only 10 times a second |

## 2. Mount

- In front. **The tripod screw exactly on the middle line of the robot**, the camera not turned to the side.
- The lenses 0.10 m ahead of the robot's centre and **0.35 m above the floor, tilted 15 degrees up**. The lenses sit 14.5 mm above the underside of the camera.
- Stiff. The software leaves room for 1 degree of error. A camera that shakes more makes obstacles where there are none, or misses low ones.
- Nothing of the robot may be in the picture.

## 3. Start the driver and look at its topics

From the [documentation of the driver](https://github.com/realsenseai/realsense-ros), not tried here. Install it once on the robot:

```bash
sudo apt install 'ros-humble-librealsense2*' 'ros-humble-realsense2-*'
```

Start it, here for robot 1:

```bash
ros2 launch realsense2_camera rs_launch.py camera_namespace:=robot1 camera_name:=camera depth_module.depth_profile:=848x480x15 rgb_camera.color_profile:=1280x800x15 enable_sync:=true align_depth.enable:=true publish_tf:=false
```

| Setting | Why |
|---|---|
| `camera_namespace:=robot1` | every robot its own names. Without it all drivers use the same ones, and the robots would see through each other's cameras |
| `depth_profile:=848x480x15` | the nearest distance above belongs to this size. An unknown size is ignored by the driver without stopping: look at the log |
| `enable_sync:=true` | colour and depth get the same time. The software saves a pair only when they are at most 20 ms apart; at 15 pictures a second they could be 33 ms apart |
| `align_depth.enable:=true` | depth that fits the colour picture, needed for training and for the 3D hall |
| `publish_tf:=false` | the software has its own frames; those of several drivers would have the same names |

```bash
ros2 topic list | grep camera
```

You need three pictures, each with its lens data (`camera_info`) beside it:

| What | Launch argument | Name for robot 1 |
|---|---|---|
| Depth picture, for driving | `depth_topic` | `/robot1/camera/depth/image_rect_raw` |
| Colour picture | `color_topic` | `/robot1/camera/color/image_raw` |
| Depth that fits the colour picture pixel by pixel | `color_depth_topic` | `/robot1/camera/aligned_depth_to_color/image_raw` |

The software uses at most 10 depth pictures a second for driving and looks at 5 colour pictures a second for saving.

## 4. Check the mount, before the first drive

Put the robot on a flat floor with 3 m of free floor ahead. It does not move.

```bash
python3 src/langrobot_mapscale/eval/camera_check.py --sensor d455_mast --depth-topic /robot1/camera/depth/image_rect_raw
```

It measures height, tilt and roll from the floor and compares them with `src/langrobot_mapscale/config/sensors.yaml`, profile `d455_mast`:

| Answer | What to do |
|---|---|
| 0, all `ok` | go on |
| 1, `CORRECT IT` | turn the mount, or write the measured numbers into the profile, then build again |
| 2 | too little floor, the robot moves, or no picture |

It cannot measure how far the lenses are ahead of the robot's centre and beside its middle line: use a ruler.

## 5. Start the robot with the camera

```bash
ros2 launch langrobot_mapscale mapscale.launch.py mode:=robot robot:=robot1 n:=1 sensor:=d455_mast strategy:=sector_division planning_map:=true pictures:=true picture_depth:=true nav_speed:=0.2 out_dir:=$HOME/first_real_run depth_topic:=/robot1/camera/depth/image_rect_raw color_topic:=/robot1/camera/color/image_raw color_depth_topic:=/robot1/camera/aligned_depth_to_color/image_raw
```

The start place, the ultrasonic port and the team computer (`mode:=station`) are explained in the [package guide](../../src/langrobot_mapscale/README.md).

**Look before it drives:** in RViz the scan must show the walls where they are, and a free floor must stay free. No scan means: no lens data, no depth or no time stamp.
The log says which, with the name of the topic. The robot then stands still; that is on purpose:

| The log says | Cause |
|---|---|
| `no depth picture on ... for 5 s` | wrong `depth_topic`, or the driver does not run |
| `no lens data on ...` | the driver sends no `camera_info` beside the picture |
| `lens data are for ... the picture has ...` | the driver sends lens data of another picture size |
| `no colour picture on ... for 10 s`, `no depth picture within 20 ms` | wrong `color_topic` or `color_depth_topic`, or `enable_sync` is off: it drives, but saves nothing |

**Try the same start without a robot** (Gazebo, one simulated robot, a stand-in for the driver, about 7 minutes):

```bash
SPLIT=1 CAMERA_DRIVER=1 N=1 WORLD=factory_real LAYOUT='formation:column:0.8@3,5,0' SENSOR=d455_mast RTF=0.6 ARGS='pictures:=true nav_speed:=0.2' TESTS=0 VIDEO=0 bash src/langrobot_mapscale/eval/division_go.sh my_start_check 240
```

## 6. From the pictures to the 3D hall

The folder `~/first_real_run/pictures` has the same form as the one from the simulation:

```bash
./langrobot to-3d ~/first_real_run --source sensor
```

```bash
./langrobot to-3d ~/first_real_run
```

The first uses the depth that the camera measured. The second uses only the colour pictures and the neural network. **Expect the second to be bad at first:** the network has seen only
pictures from the simulation. Train it with yours: [2D pictures to 3D](../features/2d-to-3d.md#train-with-your-own-pictures).

## What the software does with a real camera

| Problem of real cameras | What happens |
|---|---|
| Lens distortion, other picture size, other field of view | every picture is brought into the shape the software and the network expect; what the camera does not see is marked as not seen |
| Depth in millimetres instead of metres | both are understood |
| Single wrong pixels | an obstacle needs two pixels in a column |
| Camera not exactly as written | 1 degree of room. Without it, a camera 1 degree too low made 75 % of all directions an obstacle; with it 0 % |
| No lens data, or a lens model that is not supported (fisheye) | no scan, no pictures, an error in the log |

**The price of the room:** a box 10 cm high is seen from 1.5 m, one 15 cm high from 3 m. Anything lower than 4 cm is never seen by the camera.
And because the D455 looks up from its mast, low things leave the picture again when the robot comes close: 10 cm high nearer than 1.15 m, 15 cm nearer than 0.9 m, 25 cm nearer
than 0.45 m (calculated). The map keeps them, and there the ultrasonic sensors must work.

Try the D455 in the simulation, with these errors switched on (`--sensor rgbd` is the camera of the runs so far):

```bash
./langrobot explore --robots 7 --sensor d455 --pictures --camera-errors --world factory --formation double_column --distance 1.0 --time 1500
```

## Not solved

- Sunlight, glass, mirrors and shiny steel: a depth camera sees them badly. There was no test.
- Blur when the robot turns in poor light.
- The computer on the robot: scan, SLAM, navigation and saving pictures at the same time were never measured on small hardware.
- Position: the robots of the simulation have ideal wheels and a good gyro. A real robot drifts more, and the 3D hall is only as exact as the positions.
