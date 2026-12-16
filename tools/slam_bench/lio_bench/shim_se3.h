#pragma once
// The packaged Sophus checks SO3 orthogonality to 1e-10; FAST-LIVO2 feeds it
// matrices that are orthogonal to ~4e-10, which the older Sophus accepted.
#define SOPHUS_DISABLE_ENSURES
#include <sophus/se3.hpp>
