#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>

#include <mve/image_tools.h>
#include <xatlas.h>

#include "texturing.h"
#include "unseen_fill.h"
#include "xatlas_layout.h"

TEX_NAMESPACE_BEGIN
namespace {

constexpr int tile_size = 64;
constexpr unsigned int chart_padding = 2;

struct SourcePatch {
    mve::ByteImage::Ptr image;
    mve::ByteImage::ConstPtr mask;
    TexturePatch::Texcoords uv;
    bool fallback;
};

struct SourceFace {
    std::size_t patch;
    std::size_t uv_offset;
};

// The native exporter divides patch-local UVs by the atlas size without adding
// a half-pixel. Reproduce that OBJ's bilinear sampling at texel centres.
math::Vec3f sample_patch(SourcePatch const & patch, math::Vec2f uv) {
    int const width = patch.image->width(), height = patch.image->height();
    float x = std::max(0.0f, std::min(uv[0] - 0.5f, float(width - 1)));
    float y = std::max(0.0f, std::min(uv[1] - 0.5f, float(height - 1)));
    int x0 = int(x), y0 = int(y);
    int x1 = std::min(x0 + 1, width - 1), y1 = std::min(y0 + 1, height - 1);
    int pixels[] = {y0 * width + x0, y0 * width + x1, y1 * width + x0, y1 * width + x1};
    float fx = x - x0, fy = y - y0;
    float weights[] = {(1-fx)*(1-fy), fx*(1-fy), (1-fx)*fy, fx*fy};
    math::Vec3f color(0.0f);
    float total = 0.0f;
    for (int i = 0; i < 4; ++i) {
        if (patch.mask->at(pixels[i]) == 0) continue;
        total += weights[i];
        for (int c = 0; c < 3; ++c)
            color[c] += weights[i] * patch.image->at(pixels[i], c);
    }
    if (total > 0.0f) return color / total;

    // Tiny projected faces can contain no valid texel centre after blending.
    // Their original stored RGB is still used by the native atlas.
    for (int i = 0; i < 4; ++i)
        for (int c = 0; c < 3; ++c)
            color[c] += weights[i] * patch.image->at(pixels[i], c);
    return color;
}

struct FaceColor {
    SourcePatch const & patch;
    math::Vec2f const * uv;
    UnseenFill const * fill;
    std::size_t face_id;

    math::Vec3f sample(math::Vec3f const & bary) const {
        if (fill) return fill->sample(face_id, bary);
        return sample_patch(patch, bary[0]*uv[0] + bary[1]*uv[1] + bary[2]*uv[2]);
    }
};

struct BakePixel {
    math::Vec3f sum = math::Vec3f(0.0f);
    unsigned int samples = 0;
    float nearest_sq = std::numeric_limits<float>::infinity();
};

struct Bounds {
    int x0, y0, x1, y1; // Inclusive pixel range.
};

Bounds bounds_of(Tri const & triangle, int width, int height) {
    Rect<float> box = triangle.get_aabb();
    return {std::max(0, int(std::floor(box.min_x))), std::max(0, int(std::floor(box.min_y))),
            std::min(width - 1, int(std::floor(box.max_x))),
            std::min(height - 1, int(std::floor(box.max_y)))};
}

// Supply a colour for a thin or subpixel chart that falls between the four
// sample positions. Only the nearest point in this chart can supply this texel.
void seed_edge(XatlasFace const & face, FaceColor const & source,
    math::Vec2f centre, BakePixel * pixel) {
    for (int a = 0; a < 3; ++a) {
        int b = (a + 1) % 3;
        math::Vec2f edge = face.uv[b] - face.uv[a];
        float length_sq = edge.square_norm();
        if (length_sq == 0.0f) continue;
        float t = std::max(0.0f, std::min(1.0f, (centre - face.uv[a]).dot(edge) / length_sq));
        float dist_sq = (centre - (face.uv[a] + t * edge)).square_norm();
        if (dist_sq <= 0.500001f && dist_sq < pixel->nearest_sq) {
            pixel->nearest_sq = dist_sq;
            if (source.fill) {
                math::Vec3f bary(0.0f);
                bary[a] = 1.0f - t;
                bary[b] = t;
                pixel->sum = source.sample(bary);
            } else {
                pixel->sum = sample_patch(source.patch, source.uv[a] + t * (source.uv[b] - source.uv[a]));
            }
        }
    }
}

void rasterize_face(XatlasFace const & face, FaceColor const & source,
    std::uint32_t const * owners, int page_width,
    int page_height, Bounds tile, BakePixel * pixels) {
    Tri tri(face.uv[0], face.uv[1], face.uv[2]);
    if (tri.get_area() <= 0.0f) return;
    Bounds box = bounds_of(tri, page_width, page_height);
    int stride = tile.x1 - tile.x0 + 1;
    for (int y = std::max(tile.y0, box.y0); y <= std::min(tile.y1, box.y1); ++y) {
        for (int x = std::max(tile.x0, box.x0); x <= std::min(tile.x1, box.x1); ++x) {
            std::uint32_t owner = owners[std::size_t(y) * page_width + x];
            if (!(owner & xatlas::kImageHasChartIndexBit)
                || (owner & xatlas::kImageChartIndexMask) != std::uint32_t(face.chart)) continue;
            BakePixel & pixel = pixels[(y - tile.y0) * stride + x - tile.x0];
            if (pixel.samples == 15) continue;
            for (int i = 0; i < 4; ++i) {
                unsigned int bit = 1u << i;
                if (pixel.samples & bit) continue;
                float dx = (i & 1) ? 0.75f : 0.25f;
                float dy = (i & 2) ? 0.75f : 0.25f;
                math::Vec3f bary = tri.get_barycentric_coords(x + dx, y + dy);
                if (bary.minimum() < 0.0f) continue;
                if (pixel.samples == 0) pixel.sum = math::Vec3f(0.0f);
                pixel.sum += source.sample(bary);
                pixel.samples |= bit;
            }
            if (pixel.samples == 0)
                seed_edge(face, source, math::Vec2f(x + 0.5f, y + 0.5f), &pixel);
        }
    }
}

void pad_charts(mve::ByteImage::Ptr image, std::vector<unsigned char> const & valid,
    std::uint32_t const * owners) {
    int width = image->width(), height = image->height();
    // Read original seeds only. A gutter never propagates another chart's RGB.
    #pragma omp parallel for
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int target = y * width + x;
            std::uint32_t owner = owners[target];
            if (valid[target] || !(owner & xatlas::kImageHasChartIndexBit)) continue;
            for (int radius = 1; radius <= int(chart_padding) + 2; ++radius) {
                int sum[3] = {0, 0, 0}, count = 0;
                for (int sy = std::max(0, y-radius); sy <= std::min(height-1, y+radius); ++sy) {
                    for (int sx = std::max(0, x-radius); sx <= std::min(width-1, x+radius); ++sx) {
                        int source = sy * width + sx;
                        if (!valid[source] || ((owners[source] ^ owner) & xatlas::kImageChartIndexMask))
                            continue;
                        for (int c = 0; c < 3; ++c) sum[c] += image->at(source, c);
                        ++count;
                    }
                }
                if (count == 0) continue;
                for (int c = 0; c < 3; ++c) image->at(target, c) = (sum[c] + count/2) / count;
                break;
            }
        }
    }
}

} // namespace

void generate_xatlas_texture_atlases(mve::TriangleMesh::ConstPtr mesh,
    TexturePatches * texture_patches, Settings const & settings, TextureAtlases * texture_atlases,
    bool view_selection_model) {
    std::vector<SourcePatch> patches;
    patches.reserve(texture_patches->size());
    std::size_t const missing = std::numeric_limits<std::size_t>::max();
    std::vector<SourceFace> sources(mesh->get_faces().size() / 3, SourceFace{missing, 0});
    bool const fill_enabled = settings.xatlas_fill_scale > 0.0f;
    std::vector<std::size_t> fallback_faces;
    std::vector<unsigned char> is_photo(fill_enabled ? sources.size() : 0, 0);
    std::size_t photo_patches = 0, photo_faces = 0;
    for (TexturePatch::Ptr & patch : *texture_patches) {
        if (patch->get_label() != 0) {
            ++photo_patches;
            photo_faces += patch->get_faces().size();
        }
        for (std::size_t i = 0; i < patch->get_faces().size(); ++i) {
            auto const face = patch->get_faces()[i];
            sources.at(face) = {patches.size(), i * 3};
            if (fill_enabled) {
                is_photo[face] = patch->get_label() != 0;
                if (patch->get_label() == 0) fallback_faces.push_back(face);
            }
        }
        if (settings.tone_mapping != TONE_MAPPING_NONE)
            mve::image::gamma_correct(patch->get_image(), 1.0f / 2.2f);
        SourcePatch source;
        source.fallback = patch->get_label() == 0;
        source.image = mve::image::float_to_byte_image(patch->get_image(), 0.0f, 1.0f);
        source.mask = patch->get_validity_mask();
        source.uv.swap(patch->get_texcoords());
        patches.emplace_back(std::move(source));
        patch.reset();
    }
    texture_patches->clear();
    std::vector<std::size_t> face_ids;
    for (std::size_t i = 0; i < sources.size(); ++i)
        if (sources[i].patch != missing) face_ids.push_back(i);
    if (face_ids.empty()) return;
    std::cout << "\tBaking " << photo_faces << " faces from " << photo_patches
              << " photo patches and " << face_ids.size() - photo_faces << " faces from "
              << patches.size() - photo_patches << " unseen patches." << std::endl;

    std::unique_ptr<UnseenFill> fill;
    std::vector<unsigned char> low_density;
    if (!fallback_faces.empty()) {
        auto photo_color = [&](std::size_t id, math::Vec3f const & bary) {
            auto const & face = sources[id];
            auto const & patch = patches[face.patch];
            return FaceColor{patch, patch.uv.data() + face.uv_offset, nullptr, id}.sample(bary);
        };
        auto const & rgb = settings.xatlas_fill_color;
        fill.reset(new UnseenFill(mesh, fallback_faces, is_photo, photo_color,
            math::Vec3f(rgb[0], rgb[1], rgb[2])));
        if (settings.xatlas_fill_scale < 1.0f) {
            double photo_density = settings.xatlas_texels_per_unit;
            if (photo_density == 0.0) {
                // Estimate the high-density footprint of a small unseen region before packing.
                auto const & indices = mesh->get_faces();
                auto const & vertices = mesh->get_vertices();
                double area = 0.0;
                for (auto id : face_ids) {
                    math::Vec3d const a(vertices[indices[id * 3]]);
                    math::Vec3d const b(vertices[indices[id * 3 + 1]]);
                    math::Vec3d const c(vertices[indices[id * 3 + 2]]);
                    double const scale = patches[sources[id].patch].fallback ? settings.xatlas_fill_scale : 1.0;
                    area += 0.5 * (b - a).cross(c - a).norm() * scale * scale;
                }
                if (area > 0.0)
                    photo_density = settings.xatlas_resolution * std::sqrt(0.75 * settings.xatlas_max_pages / area);
            }
            low_density.reserve(face_ids.size());
            for (auto id : face_ids)
                low_density.push_back(patches[sources[id].patch].fallback && fill->use_low_density(id, photo_density));
        }
        std::cout << "\tFilling " << fallback_faces.size() << " unseen faces; "
                  << std::count(low_density.begin(), low_density.end(), 1) << " at reduced density." << std::endl;
    }

    XatlasLayout layout = generate_xatlas_layout(mesh, face_ids, settings.xatlas_resolution,
        settings.xatlas_texels_per_unit, chart_padding, settings.xatlas_max_pages, settings.xatlas_group_faces,
        low_density, fill_enabled ? settings.xatlas_fill_scale : 1.0f);
    int width = layout.width, height = layout.height;
    std::size_t pixel_count = std::size_t(width) * height;
    if (pixel_count > std::numeric_limits<int>::max() / 3)
        throw std::runtime_error("xatlas page exceeds MVE RGB image size limit");
    std::vector<std::vector<std::size_t>> pages(layout.page_count);
    for (std::size_t i = 0; i < layout.faces.size(); ++i)
        pages.at(layout.faces[i].page).push_back(i);

    int tiles_x = (width + tile_size - 1) / tile_size, tiles_y = (height + tile_size - 1) / tile_size;
    for (std::size_t page = 0; page < pages.size(); ++page) {
        std::uint32_t const * owners = layout.image.data() + page * pixel_count;
        std::vector<std::vector<std::size_t>> tiles(tiles_x * tiles_y);
        TextureAtlas::Faces ids;
        TextureAtlas::Texcoords texcoords;
        ids.reserve(pages[page].size());
        texcoords.reserve(3 * pages[page].size());
        for (std::size_t i : pages[page]) {
            XatlasFace const & face = layout.faces[i];
            ids.push_back(face_ids[i]);
            for (auto const & uv : face.uv) texcoords.emplace_back(uv[0] / width, uv[1] / height);
            if (face.chart < 0) continue;
            Bounds box = bounds_of(Tri(face.uv[0], face.uv[1], face.uv[2]), width, height);
            for (int ty = box.y0 / tile_size; ty <= box.y1 / tile_size; ++ty)
                for (int tx = box.x0 / tile_size; tx <= box.x1 / tile_size; ++tx)
                    tiles[ty * tiles_x + tx].push_back(i);
        }

        mve::ByteImage::Ptr image = mve::ByteImage::create(width, height, 3);
        std::vector<unsigned char> valid(pixel_count, 0);
        #pragma omp parallel for schedule(dynamic)
        for (int tile_id = 0; tile_id < tiles_x * tiles_y; ++tile_id) {
            if (tiles[tile_id].empty()) continue;
            int x0 = (tile_id % tiles_x) * tile_size, y0 = (tile_id / tiles_x) * tile_size;
            Bounds tile = {x0, y0, std::min(width, x0 + tile_size) - 1, std::min(height, y0 + tile_size) - 1};
            int stride = tile.x1 - x0 + 1;
            std::vector<BakePixel> pixels(stride * (tile.y1 - y0 + 1));
            for (std::size_t i : tiles[tile_id]) {
                SourceFace const & source = sources[face_ids[i]];
                SourcePatch const & patch = patches[source.patch];
                // The diagnostic model shows camera assignments. Leave unseen faces unlabelled.
                FaceColor color{patch, patch.uv.data() + source.uv_offset,
                    patch.fallback && !view_selection_model ? fill.get() : nullptr, face_ids[i]};
                rasterize_face(layout.faces[i], color,
                    owners, width, height, tile, pixels.data());
            }
            for (int y = y0; y <= tile.y1; ++y) {
                for (int x = x0; x <= tile.x1; ++x) {
                    BakePixel const & pixel = pixels[(y-y0)*stride + x-x0];
                    if (pixel.samples == 0 && !std::isfinite(pixel.nearest_sq)) continue;
                    int count = 0;
                    for (int bit = 0; bit < 4; ++bit) count += (pixel.samples >> bit) & 1u;
                    int index = y * width + x;
                    for (int c = 0; c < 3; ++c)
                        image->at(index, c) = std::min(255, int(pixel.sum[c] / std::max(1, count) + 0.5f));
                    valid[index] = 1;
                }
            }
        }
        pad_charts(image, valid, owners);
        texture_atlases->push_back(TextureAtlas::create_baked(image, std::move(ids), std::move(texcoords)));
    }
}

TEX_NAMESPACE_END
