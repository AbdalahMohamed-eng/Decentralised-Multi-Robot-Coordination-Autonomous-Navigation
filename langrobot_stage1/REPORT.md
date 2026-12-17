# Stage 1 report: run NOT performed (Step 0 feasibility failed)

Date: 2026-12-17. Environment: Claude Code cloud sandbox, Ubuntu 24.04.5, 4 CPU, 15 GB RAM, uid 0, user namespaces available (`unshare -Urn true` works).

**No Stage 1 run was made. There are no maps, metrics or numbers in this report, and none were estimated.**
The code on this branch is unchanged (`git diff 2c9875e --stat -- . ':!langrobot_stage1'` is empty; this commit only adds this file).

## What was missing
ROS 2 Humble and Ignition Fortress need Ubuntu 22.04. The sandbox is 24.04, with no ROS, `ign`/`gz` or Nav2. Only a jammy chroot could provide them.

## What I tried
1. Network. `packages.ros.org` and `packages.osrfoundation.org` were refused (HTTP 403 from the egress proxy). I created the personal environment `langrobot-stage1-ros-humble` (you approved it), which allows `packages.ros.org`, `packages.osrfoundation.org`, `raw.githubusercontent.com`, `github.com`.
2. `packages.osrfoundation.org` then worked. `packages.ros.org` still failed TLS verification: it presented a `*.osuosl.org` certificate (hostname mismatch). I did not disable verification.
3. I added `repo.ros2.org` (the official ROS build-farm apt repo, same signed Humble packages) to the allow-list. `https://repo.ros2.org/ubuntu/main/dists/jammy/Release` then returned 200 with a valid certificate.
4. `apt-get install debootstrap` and `debootstrap --variant=minbase jammy /opt/jammy http://archive.ubuntu.com/ubuntu` (archive reachable). It failed: `chroot /opt/jammy /bin/true` gave Permission denied.
   Cause: this sandbox's `/usr/local/bin/tar` is a wrapper that saves symlinks pointing outside the extraction directory as plain files. jammy's usr-merge links (`/bin`, `/lib`, ...) are such links, so the chroot has no working `/bin`. Log: `/opt/jammy/debootstrap/debootstrap.log`.
5. The workaround is to run debootstrap with the real `/usr/bin/tar`. That would bypass a sandbox safety guard, so I asked first. The answer did not say yes or no ("continue here in local"), so I did not bypass it. Docker is installed, but Docker Hub is not on the allow-list.

## Not attempted
Nav2 Humble source build, gz_ros2_control, slam_toolbox, rosbag2, the unit tests (`langrobot_stage1/test`, `langrobot_formation`), and the headless `gz sim -s` + GPU-less `gpu_lidar` check. Whether the last one works here is unknown.

## To continue
Reply "allow real tar" (use `/usr/bin/tar` only for the `/opt/jammy` debootstrap), or provide an Ubuntu 22.04 environment/image. Network allow-list needs: `packages.osrfoundation.org`, `repo.ros2.org`, `github.com`, `raw.githubusercontent.com`.

Also not done: ROS packages were updated 2026-12-16, so any later results will not be comparable with earlier December results, nor with local-machine results (different machine and package set).
