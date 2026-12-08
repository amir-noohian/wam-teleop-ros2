#!/usr/bin/env bash

default_config_dir="$(dirname "${BASH_SOURCE[0]}")/../config"
teleop_config_dir="$(cd -- "${TELEOP_CONFIG_DIR:-$default_config_dir}" && pwd)" || return 1
export TELEOP_CONFIG_DIR="$teleop_config_dir"
export BARRETT_CONFIG_FILE="$teleop_config_dir/follower-slax-robotiq/follower.conf"
unset default_config_dir teleop_config_dir
