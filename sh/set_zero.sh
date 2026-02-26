#!/usr/bin/env bash
set -euo pipefail

# Set the current physical position as zero for Damiao motors via CAN bus.
# Protocol per motor: DISABLE (0xFD) -> SET_ZERO (0xFE) -> DISABLE (0xFD)

usage() {
    echo "Usage: $0 <CAN_IF> <CAN_ID | --all>"
    echo "  CAN_IF:  CAN interface (e.g., can0)"
    echo "  CAN_ID:  Motor CAN ID in hex (e.g., 001)"
    echo "  --all:   Zero all motors (IDs 001-008)"
    echo ""
    echo "Examples:"
    echo "  $0 can0 001        # Zero motor 1"
    echo "  $0 can0 --all      # Zero all motors"
    exit 1
}

if [[ $# -lt 2 || "$1" == "--help" || "$1" == "-h" ]]; then
    usage
fi

CAN_IF="$1"
CAN_ID_OR_FLAG="$2"

# Validate cansend is available
if ! command -v cansend &>/dev/null; then
    echo "Error: cansend not found. Install can-utils: sudo apt install can-utils"
    exit 1
fi

# Validate CAN interface is UP
if ! ip link show "$CAN_IF" &>/dev/null; then
    echo "Error: CAN interface $CAN_IF does not exist"
    exit 1
fi
state=$(ip link show "$CAN_IF" | grep -o "state [A-Z]*" | cut -d' ' -f2)
if [[ "$state" != "UP" ]]; then
    echo "Error: $CAN_IF is not UP (state: $state). Run sh/init_can.sh first."
    exit 1
fi

send_zero() {
    local id="$1"
    echo "Zeroing motor $id on $CAN_IF..."
    cansend "$CAN_IF" "${id}#FFFFFFFFFFFFFFFD"  # Disable
    sleep 0.1
    cansend "$CAN_IF" "${id}#FFFFFFFFFFFFFFFE"  # Set zero
    sleep 0.1
    cansend "$CAN_IF" "${id}#FFFFFFFFFFFFFFFD"  # Disable
    sleep 0.1
    echo "  Motor $id zeroed."
}

if [[ "$CAN_ID_OR_FLAG" == "--all" ]]; then
    echo "Zeroing all motors (001-008) on $CAN_IF"
    for i in {1..8}; do
        send_zero "$(printf "%03d" "$i")"
    done
else
    send_zero "$CAN_ID_OR_FLAG"
fi

echo "Done."
