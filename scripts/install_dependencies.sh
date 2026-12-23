#!/usr/bin/env bash
# Installs GLIM (CPU build) from the official koide3 PPA. Requires sudo. Verified 2026-12-16 with apt-get -s:
# adds exactly 6 packages (libmetis5, libgtsam-notbb-dev 4.3.0, libgtsam-points-dev 1.2.2, libiridescence-dev 1.1.3,
# ros-jazzy-glim 1.2.2, ros-jazzy-glim-ros 1.2.2), removes/upgrades nothing, overwrites no existing file.
# Libraries land in /usr/local/lib; ros-jazzy-gtsam 4.2 (rtabmap) stays untouched in /opt/ros/jazzy.
# NOT installed: any *-cuda* variant, Livox SDK2 (already in /usr/local), Livox driver (quad.repos).
set -euo pipefail
# PPA setup: "Manually setup PPA" from https://github.com/koide3/glim/blob/master/docs/installation.md
# (the upstream libboost-all-dev / libglfw3-dev / libmetis-dev line is for source builds and is skipped).
key=/etc/apt/trusted.gpg.d/koide3_ppa.gpg
curl -fsS --compressed https://koide3.github.io/ppa/ubuntu2404/KEY.gpg | gpg --dearmor | sudo tee "$key" >/dev/null
echo "deb [signed-by=$key] https://koide3.github.io/ppa/ubuntu2404 ./" | sudo tee /etc/apt/sources.list.d/koide3_ppa.list
sudo apt-get update
sudo apt-get install -y --no-install-recommends ros-jazzy-glim-ros=1.2.2-0noble ros-jazzy-glim=1.2.2-0noble \
    libgtsam-points-dev=1.2.2 libgtsam-notbb-dev=4.3.0 libiridescence-dev=1.1.3
sudo ldconfig
