#!/bin/bash

# Exit when any command fails on CI
if [[ ! -z "$CI" ]]; then
    set -e
fi

if [[ $EUID -ne 0 ]]; then
    echo "This script must be run as root"
    exit 1
fi

# Detect the operating system
if [ -f /etc/os-release ]; then
    . /etc/os-release
    OS=$ID
    VERSION_ID=$VERSION_ID
else
    echo "Cannot determine the operating system."
    exit 1
fi

# Function to install packages on Ubuntu
install_ubuntu_packages() {
    alias apt='apt --option="APT::Acquire::Retries=3"'
    apt update
    apt install --yes git cmake swig libglu1-mesa-dev libglib2.0-dev libfreeimage3 libxml2-dev libboost-dev libzip-dev libfreetype-dev libssh-dev openssl libreadline-dev pbzip2 wget zip unzip python3 python3-pip python3.14-venv python3-dev libopenal-dev libglm-dev libstb-dev

    ln -s /usr/include/stb/stb_image.h /usr/include/stb_image.h
    ln -s /usr/include/stb/stb_image_write.h /usr/include/stb_image_write.h

    if [[ $VERSION_ID != "22.04" && $VERSION_ID != "24.04" && $VERSION_ID != "26.04" ]]; then
        echo "Unsupported Ubuntu version: dependencies may not be completely installed. Only the latest Ubuntu LTS releases are supported."
    fi
}

# Function to install packages on Fedora
install_fedora_packages() {
    dnf install -y git cmake swig mesa-libGLU-devel glib2-devel freeimage freetype-devel.x86_64 freetype-devel.i686 glibc-devel.x86_64 glibc-devel.i686 libxml2-devel boost-devel libssh-devel libzip-devel readline-devel pbzip2 wget zip unzip python3 python3-pip python3-devel openal-soft-devel glm-devel stb-devel
}

# Determine the operating system and call the appropriate function
case "$OS" in
    ubuntu)
        install_ubuntu_packages
        ;;
    fedora)
        # Check if Fedora variant
        if [[ -e /run/ostree-booted ]]; then
            echo "Detected atomic Fedora variant ($VARIANT_ID)..."
            echo "Instead, run 'scripts/install/atomic_build_env.sh' directly."
            exit 1
        fi
        install_fedora_packages
        ;;
    bazzite|steamos)
        echo "Detected atomic/immutable OS ($OS)..."
        echo "Instead, run 'scripts/install/atomic_build_env.sh' directly."
        exit 1
        ;;
    *)
        echo "Unsupported operating system: $OS"
        exit 1
        ;;
esac

script_full_path=$(dirname "$0")
$script_full_path/linux_runtime_dependencies.sh
