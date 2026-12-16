cmake_minimum_required(VERSION 3.8)
project(langrobot_stage1)

find_package(ament_cmake REQUIRED)

# eval/ is deliberately NOT installed: it reads ground truth and is used for scoring only.
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/explorer.py langrobot_stage1/logic.py DESTINATION lib/${PROJECT_NAME})

ament_package()
