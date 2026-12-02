#ifndef TEX_COLMAP_CAMERA_HEADER
#define TEX_COLMAP_CAMERA_HEADER

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <mve/camera.h>

#include "defines.h"

TEX_NAMESPACE_BEGIN

struct ColmapCamera {
    int model;
    std::uint64_t width, height;
    std::vector<double> params;
};

int colmap_model_id(std::string const & name);
std::size_t colmap_model_num_params(int model);

// Set the pinhole intrinsics, preserving the caller's world-to-camera pose.
// Return either the input filename or the matching undistorted RGB image.
std::string prepare_colmap_image(ColmapCamera const & camera,
    std::string const & image_path, std::string const & tmp_dir,
    std::uint32_t image_id, mve::CameraInfo * info);

TEX_NAMESPACE_END

#endif
