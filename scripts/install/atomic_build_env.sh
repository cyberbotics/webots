#!/bin/bash

# Setup and reason behind this file:
# 	An immutable desktop environment such as Bazzite, SteamOS or Silverblue (Fedora),
#	will be unable to install the required dependencies for webots. As a fellow user
#	of an immutable desktop environment, I wanted to be able to build the application
#	and run locally without having to rely on Ubuntu or a standard version of Fedora.
#
#	This setup requires distrobox - most of the immutable desktop environments should
#	have this installed but added to the file is a failsafe to request the user to
#	install distrobox. Using a distrobox container, we are able to install a copy of
#	Fedora to build on and then allow the user to run the application on their copy
#	of which-ever operating system they are running.

set -e

. /etc/os-release

CONTAINER_NAME="webots-dev"	# create a container for webots compilation
IMAGE="fedora:latest"		# get latest Fedora build

is_atomic_os() {
    # Check if we are on one of the following atomic-os builds.
    case "$ID" in
        bazzite|steamos) return 0 ;;
        fedora)
            case "$VARIANT_ID" in
                silverblue|kinoite|sericea|onyx|cosmic-atomic) return 0 ;;
            esac
    esac
    return 1
}

if is_atomic_os; then
    echo "Detected atomic/immutable OS ($ID ${VARIANT_ID:-}) - setting up Distrobox container..."

    # If we do not have distrobox, report back in error / request.
    if ! command -v distrobox &> /dev/null; then
        echo "Error: distrobox is not installed. Please install it first."
        echo "  Bazzite/Silverblue/Kinoite: rpm-ostree install distrobox"
        echo "  SteamOS: refer to https://distrobox.it/#installation"
        exit 1
    fi

    # Get the actual user even when run via sudo
    ACTUAL_USER=${SUDO_USER:-$USER}

    # Ensure we do not have a build container, otherwise use it.
    if ! sudo -u "$ACTUAL_USER" distrobox list | grep -q "$CONTAINER_NAME"; then
        echo "Creating distrobox container: $CONTAINER_NAME"
        sudo -u "$ACTUAL_USER" distrobox create --name "$CONTAINER_NAME" --image "$IMAGE"
    else
        echo "Container $CONTAINER_NAME already exists, skipping creation"
    fi

    echo "Installing dependencies..."
    sudo -u "$ACTUAL_USER" distrobox enter "$CONTAINER_NAME" -- bash -c "cd $(pwd) && sudo scripts/install/linux_compilation_dependencies.sh"

    echo "Building Webots..."
    sudo -u "$ACTUAL_USER" distrobox enter "$CONTAINER_NAME" -- bash -c "cd $(pwd) && make -j$(nproc)"

    echo "Installing runtime dependencies..."
    sudo -u "$ACTUAL_USER" distrobox enter "$CONTAINER_NAME" -- bash -c "cd $(pwd) && sudo scripts/install/linux_runtime_dependencies.sh"

elif [[ "$ID" == "fedora" ]]; then
    echo "Detected plain Fedora; building Webots directly..."
    sudo scripts/install/linux_compilation_dependencies.sh
    make -j$(nproc)

else
    # TODO: Any other systems should be developed here or in a new elif with build-requirements in mind.
    echo "Unsupported OS: $ID. Only atomic desktops and plain Fedora are supported by this script."
    exit 1
fi
