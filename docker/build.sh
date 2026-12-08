#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
barrett_src="${LIBBARRETT_DIR:-/home/dylanmiller/libbarrett}"
gripper_src="${LIBGRIPPER_DIR:-$workspace/../libgripper/libgripper}"
context="$(mktemp -d)"
trap 'rm -rf "$context"' EXIT
mkdir -p "$context/deps/libbarrett" "$context/deps/libgripper" "$context/docker"
cp "$workspace/docker/Dockerfile" "$workspace/docker/wam-teleop" "$workspace/docker/colcon-defaults.yaml" "$context/docker/"

# Stage only source and build inputs. The existing checkouts stay outside the Docker context.
barrett_entries=(CMakeLists.txt COPYING.txt Doxyfile.in cmake config examples include programs sandbox src tests)
barrett_git=(git -c "safe.directory=$(realpath "$barrett_src")" -C "$barrett_src")
if "${barrett_git[@]}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    # Copy tracked paths from the working tree, including any local source edits.
    "${barrett_git[@]}" ls-files -z -- "${barrett_entries[@]}" |
        tar -C "$barrett_src" --no-recursion --null -T - -cf - |
        tar -C "$context/deps/libbarrett" -xf -
else
    tar -C "$barrett_src" --exclude=CMakeFiles --exclude=CMakeCache.txt \
        --exclude=Makefile --exclude=cmake_install.cmake --exclude='*.so*' -cf - "${barrett_entries[@]}" |
        tar -C "$context/deps/libbarrett" -xf -
fi

# ROS 2's compiler rejects the legacy driver's dynamic exception declarations.
# Adapt the staged declarations and definitions while leaving actual throw expressions intact.
find "$context/deps/libbarrett/include" "$context/deps/libbarrett/src" -type f \
    \( -name '*.h' -o -name '*.cpp' \) -exec sed -Ei \
    's/throw\(std::[a-z_]+(, *std::[a-z_]+)*\)//g' {} +
# The interpolator is defined in interp.c. Keep only its declaration in the header.
sed -i 's/^const gsl_interp_type \* bt_interp;$/extern const gsl_interp_type * bt_interp;/' \
    "$context/deps/libbarrett/include/barrett/cdlbt/interp.h"

for entry in CMakeLists.txt cmake examples include src; do
    cp -r "$gripper_src/$entry" "$context/deps/libgripper/"
done

docker build --file "$context/docker/Dockerfile" --tag wam-teleop-ros2 \
    --build-arg "BASE_IMAGE=${WAM_BASE_IMAGE:-wam-ros2-docker:coled}" \
    --build-arg "BUILD_JOBS=${WAM_BUILD_JOBS:-2}" "$context"
