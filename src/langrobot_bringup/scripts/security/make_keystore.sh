#!/usr/bin/env bash
# make_keystore.sh <keystore dir> [robot ...]   (default: leader follower_1..6)
# Creates keys and signed permissions. Keys are SECRETS: never commit them.
set -e
KS=$1; shift || { echo "usage: $0 <keystore> [robot ...]"; exit 2; }
ROBOTS=${*:-leader follower_1 follower_2 follower_3 follower_4 follower_5 follower_6}
HERE=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}      # permissions are bound to the DDS domain
case "$(realpath -m "$KS")" in "$HERE"/*|*/ackermann_robot/*) echo "keystore must be outside the repository"; exit 2;; esac
ros2 security create_keystore "$KS" >/dev/null
python3 "$HERE/drive_policy.py" "$KS/drive.policy.xml" $ROBOTS
ENC="/langrobot/general /langrobot/drive"; for r in $ROBOTS; do ENC="$ENC /langrobot/supervisor/$r"; done
ros2 security generate_artifacts -k "$KS" -e $ENC -p "$KS/drive.policy.xml" >/dev/null
chmod -R go-rwx "$KS"
echo "keystore $KS: $(echo $ENC | wc -w) enclaves"
