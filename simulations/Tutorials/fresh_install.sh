#!/usr/bin/env bash

set -e  # Arrêter le script à la première erreur
set -o pipefail

OMNETPP_VERSION="6.3.0"
OMNETPP_ARCHIVE="omnetpp-${OMNETPP_VERSION}-linux-x86_64.tgz"
OMNETPP_URL="https://github.com/omnetpp/omnetpp/releases/download/omnetpp-${OMNETPP_VERSION}/${OMNETPP_ARCHIVE}"
OMNETPP_DIR="$HOME/omnetpp-${OMNETPP_VERSION}"

echo "=== Téléchargement d'OMNeT++ ${OMNETPP_VERSION} ==="
wget -c "${OMNETPP_URL}"

echo "=== Extraction de l'archive ==="
tar xvfz "${OMNETPP_ARCHIVE}"

echo "=== CD OMNETT ==="
cd "${OMNETPP_DIR}"

echo "=== Mise à jour des paquets ==="
sudo apt update

echo "=== Installation des dépendances principales ==="
sudo apt install -y \
  make diffutils pkg-config ccache clang lld gdb lldb \
  bison flex perl sed gawk python3 python3-pip python3-venv python3-dev \
  libxml2-dev zlib1g-dev doxygen graphviz xdg-utils libdw-dev

echo "=== Installation des dépendances Qt6 ==="
sudo apt install -y \
  qt6-base-dev qt6-base-dev-tools qmake6 libqt6svg6 \
  qt6-wayland libwebkit2gtk-4.1-0

echo "=== Installation des dépendances supplémentaires ==="
sudo apt install -y libopenscenegraph-dev libssl-dev




echo "=== Configuration de l'environnement Python ==="
python3 -m venv venv
source venv/bin/activate

python3 -m pip install --upgrade pip
python3 -m pip install -r python/requirements.txt
pip install numpy scipy pandas matplotlib posix_ipc

echo "=== Chargement de l'environnement OMNeT++ ==="
source setenv

echo "=== Configuration ==="
./configure

echo "=== Compilation (mode release) ==="
make -j"$(nproc)"


echo "=== Ajout de Florasat ==="
git clone https://gitlab.inria.fr/jfraire/florasat florasat
python3 -m pip install -r florasat/requirements.txt



echo "=== Installation et compilation terminées avec succès ! Youpi ==="