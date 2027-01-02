#!/usr/bin/env bash
# Run as root on Ubuntu 26.04. Source dependencies install into /usr/local.
set -euo pipefail

source /etc/os-release
if [[ $ID != ubuntu || $VERSION_CODENAME != resolute ]]; then
  echo "This installer targets Ubuntu 26.04 (Resolute)." >&2
  exit 1
fi

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"

if ! dpkg-query -W ros2-apt-source >/dev/null 2>&1; then
  apt-get update
  apt-get install -y --no-install-recommends jq
  asset=$(curl -fsSL --retry 3 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
    jq -e '.assets[] | select(.name | startswith("ros2-apt-source_") and endswith(".resolute_all.deb"))')
  digest=$(jq -r .digest <<< "$asset")
  [[ $digest =~ ^sha256:[a-f0-9]{64}$ ]]
  curl -fsSL --retry 3 -o ros2-apt-source.deb "$(jq -r .browser_download_url <<< "$asset")"
  echo "${digest#sha256:}  ros2-apt-source.deb" | sha256sum -c -
  dpkg -i ros2-apt-source.deb
fi

apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
  build-essential ccache cmake git ninja-build ros-lyrical-ros-base \
  libboost-dev libeigen3-dev libfmt-dev libgraphviz-dev libgtest-dev \
  libmagicenum-dev libopen3d-dev libspdlog-dev libyaml-cpp-dev \
  python3-dev python3-matplotlib python3-numpy

install_cmake_dependency() {
  local repo=$1
  shift
  local dir=${repo##*/}
  git clone --depth 1 "https://github.com/$repo.git" "$dir"
  cmake -S "$dir" -B "$dir/build" -G Ninja "$@"
  cmake --build "$dir/build" --target install
}

install_cmake_dependency autodiff/autodiff \
  -DAUTODIFF_BUILD_EXAMPLES=OFF -DAUTODIFF_BUILD_DOCS=OFF \
  -DAUTODIFF_BUILD_TESTS=OFF -DAUTODIFF_BUILD_PYTHON=OFF
install_cmake_dependency pettni/smooth
install_cmake_dependency pettni/ezconfig
