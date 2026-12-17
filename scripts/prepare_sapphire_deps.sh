#!/usr/bin/env bash
# Ubuntu 22.04, ROS Humble. No sudo or system package changes.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /etc/os-release
[[ "${VERSION_CODENAME:-}" == jammy ]] || { echo "Requires Ubuntu jammy" >&2; exit 1; }
arch=$(dpkg --print-architecture)
case "$arch" in
  amd64)
    dev=25bfc2ac0fde16508390a51ae4a3a698848d0d2ad9655fc557537c118f1e7a63
    runtime=312dd18056bee35f9dce574afd9cbd0a40db549a46d53f654382b6197b38348c ;;
  arm64)
    dev=fb3215cfe49ef8290714cb9b8d94b1bd0329a7b8817e3e9722227fc3853c5faf
    runtime=0faca74e6349ded98187208d1240f4dab30e715e75dcf6fb85a786f932ae4331 ;;
  *) echo "Unsupported architecture: $arch" >&2; exit 1 ;;
esac
mkdir -p .migration
touch .migration/COLCON_IGNORE
work=$(mktemp -d "$PWD/.migration/deps-build.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
prefix="$PWD/.migration/deps/usr"
cd "$work"
for pkg in libgtsam-dev libgtsam4; do
  deb="${pkg}_4.3.0-0ubuntu12_${arch}.deb"
  curl -fSL --retry 3 "https://ppa.launchpadcontent.net/borglab/gtsam-release-4.3/ubuntu/pool/main/g/gtsam/$deb" -o "$deb"
  hash=$runtime
  if [[ $pkg == libgtsam-dev ]]; then hash=$dev; fi
  printf '%s  %s\n' "$hash" "$deb" | sha256sum -c -
  dpkg-deb -x "$deb" stage
done
libdir=/usr/lib/$(gcc -print-multiarch)
if [[ ! -f "$libdir/libmetis.so" ]]; then
  [[ -f "$libdir/libmetis.so.5" ]] || { echo "Install libmetis5 first" >&2; exit 1; }
  sed -i 's@libmetis.so"@libmetis.so.5"@' stage/usr/lib/cmake/GTSAM/GTSAM-exports.cmake
fi
git clone --depth 1 --branch v1.0.1 https://github.com/koide3/small_gicp.git small
git clone --depth 1 --branch v3.4.0 https://github.com/marzer/tomlplusplus.git toml
[[ $(git -C small rev-parse HEAD) == 57c1106daf83c2c79ee0c58a9c7ed0032298ff4e ]]
[[ $(git -C toml rev-parse HEAD) == 30172438cee64926dc41fdd9c11fb3ba5b2ba9de ]]
for project in small toml; do
  cmake -S "$project" -B "$project-build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$work/stage/usr" -DBUILD_WITH_MARCH_NATIVE=OFF -DBUILD_TESTING=OFF
  cmake --build "$project-build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
  cmake --install "$project-build"
done
mkdir -p "$prefix"
cp -a stage/usr/. "$prefix/"
