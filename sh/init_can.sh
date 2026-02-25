#!/usr/bin/env bash

if [[ "$1" == "--help" || "$1" == "-h" ]]; then
    echo "Usage: $0 [interface ...]"
    echo "Initialize CAN interfaces with 1Mbps bitrate and 5Mbps data bitrate (CAN FD)."
    echo "Defaults to can0 if no interfaces specified."
    exit 0
fi

interfaces=("${@:-can0}")

for iface in "${interfaces[@]}"; do
    echo "Initializing $iface..."
    sudo ip link set "$iface" type can bitrate 1000000 dbitrate 5000000 fd on
    sudo ip link set "$iface" txqueuelen 1000
    sudo ip link set "$iface" up
done
