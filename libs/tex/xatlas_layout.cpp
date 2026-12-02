#include "xatlas_layout.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>

#include <xatlas.h>
#include <util/timer.h>

TEX_NAMESPACE_BEGIN
namespace {

// xatlas schedules separate face materials as independent chart groups.
// Median splits bound the work per group even for unevenly sampled surfaces.
std::vector<std::uint32_t> spatial_face_groups(std::vector<math::Vec3f> const & positions,
    std::vector<std::uint32_t> const & indices, unsigned int limit) {
    std::size_t const count = indices.size() / 3;
    std::vector<math::Vec3f> centers(count);
    for (std::size_t f = 0; f < count; ++f) {
        math::Vec3d sum(positions[indices[3*f]]);
        sum += math::Vec3d(positions[indices[3*f+1]]);
        sum += math::Vec3d(positions[indices[3*f+2]]);
        centers[f] = math::Vec3f(sum / 3.0);
    }
    std::vector<std::uint32_t> order(count), groups(count);
    std::iota(order.begin(), order.end(), 0u);
    struct Range { std::size_t begin, end; };
    std::vector<Range> pending{{0, count}};
    std::uint32_t group = 0;
    while (!pending.empty()) {
        Range range = pending.back();
        pending.pop_back();
        if (range.end - range.begin <= limit) {
            for (auto i = range.begin; i < range.end; ++i) groups[order[i]] = group;
            ++group;
            continue;
        }
        math::Vec3f low = centers[order[range.begin]], high = low;
        for (auto i = range.begin + 1; i < range.end; ++i) {
            auto const & point = centers[order[i]];
            for (int k = 0; k < 3; ++k) {
                low[k] = std::min(low[k], point[k]);
                high[k] = std::max(high[k], point[k]);
            }
        }
        auto span = high - low;
        int axis = std::max_element(span.begin(), span.end()) - span.begin();
        auto mid = range.begin + (range.end - range.begin) / 2;
        std::nth_element(order.begin() + range.begin, order.begin() + mid,
            order.begin() + range.end, [&](std::uint32_t a, std::uint32_t b) {
                if (centers[a][axis] == centers[b][axis]) return a < b;
                return centers[a][axis] < centers[b][axis];
            });
        pending.push_back({mid, range.end});
        pending.push_back({range.begin, mid});
    }
    std::cout << "\tUsing " << group << " spatial groups for UV charting (at most "
              << limit << " faces each)." << std::endl;
    return groups;
}

} // namespace

XatlasLayout generate_xatlas_layout(mve::TriangleMesh::ConstPtr mesh,
    std::vector<std::size_t> const & face_ids, unsigned int resolution,
    float texels_per_unit, unsigned int padding, unsigned int max_pages,
    unsigned int group_face_limit, std::vector<unsigned char> const & low_density_faces,
    float fill_density_scale) {
    if (resolution < 16 || resolution > std::sqrt(std::numeric_limits<int>::max() / 3.0) ||
        padding > 4 || max_pages == 0 ||
        !std::isfinite(texels_per_unit) || texels_per_unit < 0.0f)
        throw std::invalid_argument("Invalid xatlas packing settings");
    if (!low_density_faces.empty() && low_density_faces.size() != face_ids.size())
        throw std::invalid_argument("Each output face must have one density flag");
    if (!(fill_density_scale > 0.0f && fill_density_scale <= 1.0f))
        throw std::invalid_argument("The xatlas fill density scale must be in (0, 1]");
    if (face_ids.empty()) return XatlasLayout();
    if (face_ids.size() > std::numeric_limits<std::uint32_t>::max() / 3)
        throw std::runtime_error("Mesh exceeds the xatlas index limit");

    auto const & vertices = mesh->get_vertices();
    auto const & faces = mesh->get_faces();
    std::vector<math::Vec3f> positions;
    std::vector<std::uint32_t> indices;
    indices.reserve(face_ids.size() * 3);
    double area = 0.0, fill_area = 0.0, weighted_area = 0.0;
    const double fill_area_scale = double(fill_density_scale) * fill_density_scale;
    {
        // Exclude unreferenced vertices and faces the caller is not exporting.
        std::uint32_t const unused = std::numeric_limits<std::uint32_t>::max();
        std::vector<std::uint32_t> remap(vertices.size(), unused);
        for (std::size_t i = 0; i < face_ids.size(); ++i) {
            std::size_t f = face_ids[i];
            math::Vec3d corners[3];
            for (int k = 0; k < 3; ++k) {
                auto const vi = faces.at(f * 3 + k);
                auto & local = remap.at(vi);
                if (local == unused) {
                    local = static_cast<std::uint32_t>(positions.size());
                    positions.push_back(vertices[vi]);
                }
                indices.push_back(local);
                corners[k] = math::Vec3d(vertices[vi]);
            }
            double face_area = 0.5 * (corners[1] - corners[0]).cross(corners[2] - corners[0]).norm();
            area += face_area;
            if (!low_density_faces.empty() && low_density_faces[i]) {
                fill_area += face_area;
                weighted_area += face_area * fill_area_scale;
            } else {
                weighted_area += face_area;
            }
        }
    }
    if (!(area > 0.0) || !std::isfinite(area))
        throw std::runtime_error("xatlas requires finite mesh surface area");
    // xatlas has an absolute triangle-area epsilon. Change units for the
    // layout only, using a power of two to preserve the float coordinates.
    double const mean_edge_scale = std::sqrt(face_ids.size() / area);
    double const geometry_scale = std::exp2(std::round(std::log2(mean_edge_scale)));
    for (auto & p : positions)
        for (int k = 0; k < 3; ++k) p[k] = static_cast<float>(p[k] * geometry_scale);

    std::unique_ptr<xatlas::Atlas, decltype(&xatlas::Destroy)> atlas(xatlas::Create(), &xatlas::Destroy);
    xatlas::MeshDecl input;
    input.vertexCount = static_cast<std::uint32_t>(positions.size());
    input.vertexPositionData = positions.data();
    input.vertexPositionStride = sizeof(math::Vec3f);
    input.indexFormat = xatlas::IndexFormat::UInt32;
    input.indexCount = static_cast<std::uint32_t>(indices.size());
    input.indexData = indices.data();
    input.epsilon = 0.0f; // Only weld exactly coincident positions.
    std::vector<std::uint32_t> groups;
    if (group_face_limit && face_ids.size() > group_face_limit)
        groups = spatial_face_groups(positions, indices, group_face_limit);
    std::vector<float> material_scales;
    if (fill_density_scale < 1.0f && fill_area > 0.0) {
        if (groups.empty()) groups.resize(face_ids.size(), 0);
        std::size_t group_count = 1u + *std::max_element(groups.begin(), groups.end());
        // A chart must use a single density. Intersect the density boundary
        // with the optional spatial groups, then pack all groups together.
        material_scales.resize(group_count * 2, 1.0f);
        for (std::size_t g = 0; g < group_count; ++g)
            material_scales[2 * g + 1] = fill_density_scale;
        for (std::size_t i = 0; i < groups.size(); ++i)
            groups[i] = 2 * groups[i] + (low_density_faces[i] != 0);
        std::cout << "\tLow-density fill surface area " << fill_area << " of " << area
                  << ", linear texel scale " << fill_density_scale << "." << std::endl;
    }
    if (!groups.empty()) input.faceMaterialData = groups.data();
    auto const error = xatlas::AddMesh(atlas.get(), input);
    if (error != xatlas::AddMeshError::Success)
        throw std::runtime_error(std::string("xatlas AddMesh: ") + xatlas::StringForEnum(error));
    std::cout << "\tComputing geometric UV charts for " << face_ids.size() << " faces..." << std::endl;
    util::WallTimer chart_timer;
    xatlas::ComputeCharts(atlas.get());
    std::cout << "\tGeometric charting took " << chart_timer.get_elapsed_sec() << " s." << std::endl;

    // Passing zero directly to xatlas gives a variable-sized rectangle.
    // Estimate density, then repack the same charts into the requested pages.
    double const initial_density = texels_per_unit > 0.0f ? texels_per_unit :
        resolution * std::sqrt(0.75 * max_pages / weighted_area);
    xatlas::PackOptions options;
    options.resolution = resolution;
    options.padding = padding;
    options.createImage = true;
    options.texelsPerUnit = static_cast<float>(initial_density / geometry_scale);
    for (int attempt = 0; ; ++attempt) {
        std::cout << "\tPacking xatlas charts at " << options.texelsPerUnit * geometry_scale
                  << " texels per mesh unit..." << std::endl;
        xatlas::PackCharts(atlas.get(), options, material_scales.data(),
            static_cast<std::uint32_t>(material_scales.size()));
        if (!atlas->atlasCount || !atlas->image || atlas->meshCount != 1)
            throw std::runtime_error("xatlas produced no usable geometry atlas");
        if (texels_per_unit > 0.0f || atlas->atlasCount <= max_pages) break;
        if (attempt == 12)
            throw std::runtime_error("The charts and their padding could not fit the requested xatlas pages");
        double occupied = 0.0;
        for (std::uint32_t p = 0; p < atlas->atlasCount; ++p)
            occupied += atlas->utilization[p];
        // Estimate the reduction from measured fill across pages, including
        // a little room for fixed-width gutters and packing fragmentation.
        options.texelsPerUnit *= static_cast<float>(std::min(0.90,
            std::sqrt(0.90 * max_pages * atlas->utilization[0] / occupied)));
    }

    XatlasLayout layout;
    layout.width = atlas->width;
    layout.height = atlas->height;
    layout.page_count = atlas->atlasCount;
    layout.chart_count = atlas->chartCount;
    auto const & result = atlas->meshes[0];
    if (result.indexCount != indices.size())
        throw std::runtime_error("xatlas returned an inconsistent face count");
    layout.faces.resize(face_ids.size());
    std::size_t ignored = 0;
    for (std::size_t f = 0; f < layout.faces.size(); ++f) {
        XatlasFace & mapped = layout.faces[f];
        for (int k = 0; k < 3; ++k) {
            auto const & v = result.vertexArray[result.indexArray[3 * f + k]];
            if (v.xref != indices[3 * f + k])
                throw std::runtime_error("xatlas returned an inconsistent face corner");
            if (k == 0) {
                mapped.page = std::max(0, v.atlasIndex);
                mapped.chart = v.chartIndex;
                if (mapped.chart < 0) ++ignored;
            }
            // Ignored (degenerate) faces are exported with a collapsed UV.
            mapped.uv[k] = v.atlasIndex < 0 ? math::Vec2f(0.5f, 0.5f) :
                math::Vec2f(v.uv[0], v.uv[1]);
        }
    }
    std::size_t const pixels = std::size_t(layout.width) * layout.height * layout.page_count;
    layout.image.assign(atlas->image, atlas->image + pixels);
    std::cout << "\txatlas: " << layout.chart_count << " charts, "
              << layout.page_count << " page(s) of " << layout.width << "x" << layout.height
              << ", " << ignored << " ignored degenerate faces." << std::endl;
    return layout;
}

TEX_NAMESPACE_END
