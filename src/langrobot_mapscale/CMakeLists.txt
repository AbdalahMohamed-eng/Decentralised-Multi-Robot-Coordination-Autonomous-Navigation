cmake_minimum_required(VERSION 3.8)
project(langrobot_mapscale)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(nav2_planner REQUIRED)
find_package(nav2_lifecycle_manager REQUIRED)

add_executable(nav_stack src/nav_stack.cpp)
ament_target_dependencies(nav_stack rclcpp nav2_controller nav2_planner nav2_lifecycle_manager)
install(TARGETS nav_stack DESTINATION lib/${PROJECT_NAME})

# eval/ is deliberately NOT installed: it reads ground truth and is used for scoring only.
install(DIRECTORY launch rviz config DESTINATION share/${PROJECT_NAME})
# world files only: worlds/ground_truth is scoring data and stays out of the install tree, like eval/
install(DIRECTORY worlds DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.sdf" PATTERN "ground_truth" EXCLUDE)
install(DIRECTORY worlds/factory_real worlds/factory_plant DESTINATION share/${PROJECT_NAME}/worlds)      # meshes and textures of these worlds
install(PROGRAMS scripts/explorer.py scripts/merger.py scripts/coordinator.py scripts/team_awareness.py
  scripts/allocator.py scripts/separation_guard.py scripts/reservation.py langrobot_mapscale/logic.py
  langrobot_mapscale/alloc.py langrobot_mapscale/interrobot.py langrobot_mapscale/layouts.py
  scripts/sector_leader.py langrobot_mapscale/sectors.py langrobot_mapscale/sector_bias.py
  scripts/band_leader.py langrobot_mapscale/bands.py eval/video_feed.py
  langrobot_mapscale/sector_division.py langrobot_mapscale/direction.py langrobot_mapscale/measure.py scripts/free_extent.py scripts/division_leader.py
  scripts/ultrasonic_serial.py langrobot_mapscale/usonic.py scripts/imu_bias.py scripts/wheel_gyro_odometry.py langrobot_mapscale/deadreckon.py
  langrobot_mapscale/wallheading.py langrobot_mapscale/wallplace.py langrobot_mapscale/gyrobias.py langrobot_mapscale/slip.py langrobot_mapscale/arrival.py langrobot_mapscale/legs.py langrobot_mapscale/curves.py scripts/depth_scan.py scripts/static_frames.py langrobot_mapscale/depthscan.py langrobot_mapscale/calibration.py langrobot_mapscale/camera_noise.py langrobot_mapscale/health.py
  scripts/picture_recorder.py langrobot_mapscale/pictures.py scripts/view_planner.py langrobot_mapscale/views.py
  scripts/slam_guard.py langrobot_mapscale/slam_watch.py langrobot_mapscale/tours.py langrobot_mapscale/dds_numbers.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
