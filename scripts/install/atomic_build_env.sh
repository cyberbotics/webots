#!/bin/bash
# Sets up a Distrobox container in which Webots can be built and run on immutable
# Linux distributions (Fedora Atomic desktops, Bazzite, SteamOS, ...).
# Run as a regular user, not with sudo.

set -e

if [[ $EUID -eq 0 ]]; then
    echo "Please run this script as a regular user, not as root."
    exit 1
fi

if ! command -v distrobox &> /dev/null; then
    echo "distrobox is required, see https://distrobox.it/#installation"
    exit 1
fi

# Derive WEBOTS_HOME from script location, works from any directory
WEBOTS_HOME="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CONTAINER_NAME="${WEBOTS_CONTAINER_NAME:-webots-dev}"
IMAGE="${WEBOTS_CONTAINER_IMAGE:-docker.io/library/ubuntu:26.04}"

if [[ -f /etc/os-release ]]; then
    . /etc/os-release
else
    echo "Cannot determine the operating system."
    exit 1
fi

# Detect atomic/immutable OS without hardcoded ID lists.
# /run/ostree-booted exists on all rpm-ostree/bootc systems.
# SteamOS is Arch-based so it won't have that file, check ID separately.
if [[ ! -e /run/ostree-booted && "$ID" != "steamos" ]]; then
    echo "This script is intended for atomic/immutable OSes only."
    echo "For standard distros, run scripts/install/linux_compilation_dependencies.sh directly."
    exit 1
fi

# Exact name match to avoid matching e.g. webots-dev-old
if ! distrobox list | grep -qE "\| *${CONTAINER_NAME} *\|"; then
    echo "Creating distrobox container: $CONTAINER_NAME"
    distrobox create --yes --name "$CONTAINER_NAME" --image "$IMAGE"
else
    echo "Container $CONTAINER_NAME already exists, skipping creation"
fi

echo "Installing compilation dependencies..."
distrobox enter "$CONTAINER_NAME" -- sudo "$WEBOTS_HOME/scripts/install/linux_compilation_dependencies.sh"

echo ""
echo "Done. To build and run Webots inside the container:"
echo "  cd \"$WEBOTS_HOME\""
echo "  distrobox enter $CONTAINER_NAME -- make -j\$(nproc)"
echo "  distrobox enter $CONTAINER_NAME -- ./webots"
