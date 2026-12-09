#!/bin/bash

# Step 1: Define Variables
VERSION="v1.17.0"
BRANCH="$VERSION-mod"
FORK_URL="https://github.com/YevheniiKovryzhenko/PX4-Autopilot.git"
INSTALL_DIR="$HOME/PX4/$BRANCH"

# Step 2: Check for Existing Installation Directory
echo "Checking if installation directory '$INSTALL_DIR' already exists..."

if [[ -d "$INSTALL_DIR" ]]; then
    echo "Directory '$INSTALL_DIR' already exists."
    read -p "Do you want to remove it and proceed with a fresh installation? (y/n): " choice
    if [[ "$choice" == "y" || "$choice" == "Y" ]]; then
        echo "Removing existing directory '$INSTALL_DIR'..."
        rm -rf "$INSTALL_DIR"
        if [[ $? -ne 0 ]]; then
            echo "Error: Failed to remove the directory. Exiting."
            exit 1
        fi
        echo "Directory removed successfully."
    else
        echo "Installation aborted by the user."
        exit 0
    fi
fi

# Step 3: Clone the modified branch and its pinned submodules
echo "Cloning '$BRANCH' from '$FORK_URL' into '$INSTALL_DIR'..."
if ! git clone --branch "$BRANCH" --recurse-submodules "$FORK_URL" "$INSTALL_DIR"; then
    echo "Error: Failed to clone the modified branch or initialize its submodules." >&2
    exit 1
fi

cd "$INSTALL_DIR" || { echo "Error: Failed to navigate to '$INSTALL_DIR'. Exiting."; exit 1; }

# Step 4: Install Dependencies
echo "Installing PX4 dependencies..."
bash "$INSTALL_DIR/Tools/setup/ubuntu.sh"
if [[ $? -ne 0 ]]; then
    echo "Error: Failed to install PX4 dependencies. Exiting."
    exit 1
fi
echo "Dependencies installed successfully."

# Step 5: Test-Build the Modded SITL Firmware
echo "Building the modded SITL firmware..."
[ -f "$HOME/.profile" ] && source "$HOME/.profile"
[ -f "$HOME/.bashrc" ] && source "$HOME/.bashrc"

sg dialout -c "make px4_sitl_default"
if [[ $? -ne 0 ]]; then
    echo "Error: Build process failed. Exiting."
    exit 1
fi

echo "Build completed successfully."

echo "PX4 installation and test-build completed successfully!"
