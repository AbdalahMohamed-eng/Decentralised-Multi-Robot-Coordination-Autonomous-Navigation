# shellcheck shell=bash
# source langrobot.bash : ROS 2, this workspace and the settings of a running LangRobot simulation, for a second terminal.
source "$(dirname "${BASH_SOURCE[0]}")/src/langrobot_bringup/scripts/env.sh" && langrobot_source
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}      # 77: missions of ./langrobot; the formation demo uses 0
