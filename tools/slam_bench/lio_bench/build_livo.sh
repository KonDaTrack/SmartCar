#!/bin/bash
# Build rpg_vikit + FAST-LIVO2 against the ROS-packaged Sophus.
#
# ros-noetic-sophus is header-only and newer than the version FAST-LIVO2
# targets, so the following source-level adjustments are applied to our local
# copies:
#   * se3.h/so3.h -> forwarding headers for se3.hpp/so3.hpp
#   * `SE3` / `Sophus::SE3` (old concrete type) -> `Sophus::SE3d`
#   * `rotation_matrix()` -> `rotationMatrix()`
#   * `Vector6d` (Sophus alias, no Eigen equivalent) -> `Sophus::Vector6d`
#   * drop `using namespace Sophus;` where it clashes with `using namespace
#     Eigen;` (Sophus now aliases Matrix/Vector too)
set +u
source /opt/ros/noetic/setup.bash

WS=/livo_ws
rm -rf "$WS"
mkdir -p "$WS/src" "$WS/shim/sophus"

cat > "$WS/shim/sophus/se3.h" <<'EOF'
#pragma once
#include <sophus/se3.hpp>
EOF
cat > "$WS/shim/sophus/so3.h" <<'EOF'
#pragma once
#include <sophus/so3.hpp>
EOF

cp -a /src/rpg_vikit-master "$WS/src/rpg_vikit"
cp -a /src/FAST-LIVO2-main "$WS/src/FAST-LIVO2"

SOPHUS_INC=/opt/ros/noetic/include

# 1) remove the Sophus using-directive (keeps Eigen names unambiguous)
for f in "$WS/src/FAST-LIVO2/include/common_lib.h" \
         "$WS/src/rpg_vikit/vikit_common/include/vikit/math_utils.h" \
         "$WS/src/rpg_vikit/vikit_common/include/vikit/img_align.h"; do
  sed -i '/^using namespace Sophus;$/d' "$f"
done

# 2) old Sophus API -> packaged Sophus
find "$WS/src/FAST-LIVO2/include" "$WS/src/FAST-LIVO2/src" \
     "$WS/src/rpg_vikit/vikit_common" "$WS/src/rpg_vikit/vikit_ros" \
     -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.cpp' \) -print0 |
  xargs -0 perl -pi -e '
    s/(?<!::)\bSE3\b(?!d\b|f\b|<)/Sophus::SE3d/g;
    s/(?<!::)\bSE2\b(?!d\b|f\b|<)/Sophus::SE2d/g;
    s/\bSophus::SE3\b(?!d\b|f\b|<)/Sophus::SE3d/g;
    s/\bSophus::SE2\b(?!d\b|f\b|<)/Sophus::SE2d/g;
    s/\brotation_matrix\b/rotationMatrix/g;
    s/(?<!::)\bVector6d\b/Sophus::Vector6d/g;
    s/(?<!::)\bVector7d\b/Sophus::Vector7d/g;
  '

# 3) header-only Sophus: drop the hard-coded libSophus.so link, add includes
sed -i 's|^set(Sophus_LIBRARIES libSophus.so)$|set(Sophus_LIBRARIES "")|' \
  "$WS/src/FAST-LIVO2/CMakeLists.txt"
sed -i "s|^  include\$|  include\n  $WS/shim\n  $SOPHUS_INC|" \
  "$WS/src/FAST-LIVO2/CMakeLists.txt"
for pkg in vikit_common vikit_ros; do
  f="$WS/src/rpg_vikit/$pkg/CMakeLists.txt"
  [ -f "$f" ] || continue
  sed -i "s|^  \${Sophus_INCLUDE_DIRS}\$|  \${Sophus_INCLUDE_DIRS}\n  $WS/shim\n  $SOPHUS_INC|" "$f"
done

cd "$WS"
catkin_make -DCMAKE_BUILD_TYPE=Release -j8 > "$WS/build.log" 2>&1
echo "catkin_make exit=$?"
grep -h "error:" "$WS/build.log" | sed 's/.*error: //' | sort | uniq -c | sort -rn | head -15
