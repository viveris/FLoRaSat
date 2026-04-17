#!/usr/bin/env bash

set -e  # Stop script on first error
set -o pipefail

echo "======== Updating packages ========"
sudo apt update

OMNETPP_VERSION="6.3.0"
OMNETPP_ARCHIVE="omnetpp-${OMNETPP_VERSION}-linux-x86_64.tgz"
OMNETPP_URL="https://github.com/omnetpp/omnetpp/releases/download/omnetpp-${OMNETPP_VERSION}/${OMNETPP_ARCHIVE}"
OMNETPP_DIR="$HOME/omnetpp-${OMNETPP_VERSION}"

echo "======== Downloading OMNeT++ ${OMNETPP_VERSION} ========"
wget -c "${OMNETPP_URL}"

echo "======== Extracting archive ========"
tar xvfz "${OMNETPP_ARCHIVE}"

echo "======== Cleaning up archive ========"
rm "${OMNETPP_ARCHIVE}"

echo "======== Entering OMNeT++ directory ========"
cd "${OMNETPP_DIR}"

echo "======== Installing main dependencies ========"
sudo apt install -y \
  make diffutils pkg-config ccache clang lld gdb lldb \
  bison flex perl sed gawk python3 python3-pip python3-venv python3-dev \
  libxml2-dev zlib1g-dev doxygen graphviz xdg-utils libdw-dev

echo "======== Installing Qt6 dependencies ========"
sudo apt install -y \
  qt6-base-dev qt6-base-dev-tools qmake6 libqt6svg6 \
  qt6-wayland libwebkit2gtk-4.1-0

echo "======== Installing additional dependencies ========"
sudo apt install -y libopenscenegraph-dev libssl-dev

echo "======== Setting up Python environment ========"
python3 -m venv venv
source venv/bin/activate

python3 -m pip install --upgrade pip
python3 -m pip install -r python/requirements.txt
python3 -m pip install numpy scipy pandas matplotlib posix_ipc

echo "======== Loading OMNeT++ environment ========"
source setenv

echo "======== Configuring OMNeT++ ========"
./configure

echo "======== Compiling OMNeT++ (release mode) ========"
make -j"$(nproc)"


echo "======== Setting up FLoRaSat ========"
mkdir -p workspace
cd workspace
git clone https://gitlab.inria.fr/jfraire/florasat florasat

echo "======== Install python dependencies for FLoRaSat ========"
python3 -m pip install -r florasat/requirements.txt

echo "======== Installation and compilation completed successfully! ========"