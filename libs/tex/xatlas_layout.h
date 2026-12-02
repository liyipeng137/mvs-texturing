#ifndef TEX_XATLAS_LAYOUT_HEADER
#define TEX_XATLAS_LAYOUT_HEADER

#include <cstddef>
#include <cstdint>
#include <vector>

#include <math/vector.h>
#include <mve/mesh.h>

#include "defines.h"

TEX_NAMESPACE_BEGIN

struct XatlasFace {
    int page;
    int chart;
    math::Vec2f uv[3]; // Pixel-edge coordinates in the target page.
};

struct XatlasLayout {
    unsigned int width = 0;
    unsigned int height = 0;
    unsigned int page_count = 0;
    unsigned int chart_count = 0;
    std::vector<XatlasFace> faces; // Same order as the supplied mesh face IDs.
    std::vector<std::uint32_t> image; // xatlas chart/coverage bits, page-major.
};

XatlasLayout generate_xatlas_layout(mve::TriangleMesh::ConstPtr mesh,
    std::vector<std::size_t> const & face_ids, unsigned int resolution,
    float texels_per_unit, unsigned int padding = 2, unsigned int max_pages = 1,
    unsigned int group_face_limit = 0,
    std::vector<unsigned char> const & low_density_faces = {},
    float fill_density_scale = 1.0f);

TEX_NAMESPACE_END

#endif
