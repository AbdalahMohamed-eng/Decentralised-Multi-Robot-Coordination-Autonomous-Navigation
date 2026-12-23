# Installing LangRobot

## You need

- Ubuntu 22.04 and the [ROS 2 Humble package repository](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- 8 processor cores for 7 robots (they were run on 8). Fewer cores: use fewer robots
- about 10 GB for ROS, Gazebo and the build

## Install

```bash
./install.sh --check
```

shows what is missing and changes nothing. Then:

```bash
./install.sh
```

asks before it installs, builds everything and checks the result.

If you already have Nav2 built from source, use it instead of the Ubuntu packages:

```bash
./install.sh --underlay ~/my_ws/install
```

> The Gazebo results in this project were made with Nav2 built from source (branch `humble`). The Ubuntu package of Nav2 (1.1.20) has
> **not** been tried with this project.

## Check

```bash
./langrobot doctor
```

```bash
./langrobot test
```

`test` runs every offline test (about 6 minutes; no Gazebo).

## Settings of this computer

`.langrobot.env` in the main folder (not in git). Two lines, both optional:

```
LANGROBOT_UNDERLAY=/home/me/my_ws/install     Nav2 from this workspace
LANGROBOT_RUNS=/data/runs                     where results go (default: runs/)
```

## A second terminal

`ros2 topic list`, RViz or `formation_cli` in another terminal need the same settings first:

```bash
source langrobot.bash
```

Exploration runs use `ROS_DOMAIN_ID=77`, the leader-follower simulation uses 0.

## Problems

| You see | Reason | Do |
|---|---|---|
| `not built yet` | no `install/` folder | `./langrobot build` |
| `Another LangRobot simulation is running` | one simulation at a time | wait, or stop the other one with Ctrl-C |
| `A Gazebo is still running` | left over from a crash, or somebody else's | the message shows its number; stop it yourself if it is yours |
| the team never starts, `participant index` in the log | CycloneDDS runs out of indices with 7 robots | start with `./langrobot`; it selects FastRTPS |
| the run refuses to start: load too high | other programs would falsify the times | close them and try again |
| `installed build differs from the source` | code changed after the build | `./langrobot build` |
