#!/bin/bash
# rosdep_update.sh [ARG..]: `rosdep update ARG..` from a git clone of rosdistro.
# GitHub's raw file server, which rosdep reads by default, answers 503 at times. One
# such file fails the whole update, and the next try fetches all of them again.
set -euo pipefail
raw=https://raw.githubusercontent.com/ros/rosdistro/master
dir=$(mktemp -d)/rosdistro
export ROSDISTRO_INDEX_URL=file://$dir/index-v4.yaml

retry() {
  local n=1
  until "$@"; do
    [ "$n" -lt 6 ] || return 1
    sleep $((n * 15))
    n=$((n + 1))
  done
}

fetch() {
  rm -rf "$dir"
  git clone -q --depth 1 https://github.com/ros/rosdistro.git "$dir"
}

retry fetch
# The entry of ROS Fuerte (2012) reads another file from that server; nothing here needs it.
sed -i -e "/^gbpdistro/d" -e "s#$raw#file://$dir#" /etc/ros/rosdep/sources.list.d/*.list
retry rosdep update "$@"
