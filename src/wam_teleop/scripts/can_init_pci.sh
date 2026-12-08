#!/bin/bash
set -e

sudo modprobe peak_pci

for interface in can0 can1; do
    sudo ip link set "$interface" down
    sudo ip link set "$interface" type can bitrate 1000000
    sudo ip link set "$interface" up
done
