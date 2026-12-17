#!/bin/bash
# usage: ns_chroot.sh <script-in-chroot> : enters private net+pid+user ns on host, then chroots (adaptation for sandbox)
exec unshare -Urn --fork --pid --mount-proc=/opt/jammy/proc --kill-child chroot /opt/jammy env LANGROBOT_IN_NS=1 bash "$@"
