#include "colmap_camera.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <png.h>
#include <mve/image_io.h>
#include <mve/image_tools.h>
#include <util/file_system.h>

TEX_NAMESPACE_BEGIN
namespace {

enum ModelId {
    SIMPLE_PINHOLE, PINHOLE, SIMPLE_RADIAL, RADIAL, OPENCV, OPENCV_FISHEYE,
    FULL_OPENCV, FOV, SIMPLE_RADIAL_FISHEYE, RADIAL_FISHEYE, THIN_PRISM_FISHEYE,
    SIMPLE_FISHEYE = 14, FISHEYE = 15
};

struct Model {
    ModelId id;
    char const * name;
    std::size_t num_params;
    int num_focals;
    bool fisheye;
};

Model const models[] = {
    {SIMPLE_PINHOLE, "SIMPLE_PINHOLE", 3, 1, false},
    {PINHOLE, "PINHOLE", 4, 2, false},
    {SIMPLE_RADIAL, "SIMPLE_RADIAL", 4, 1, false},
    {RADIAL, "RADIAL", 5, 1, false},
    {OPENCV, "OPENCV", 8, 2, false},
    {OPENCV_FISHEYE, "OPENCV_FISHEYE", 8, 2, true},
    {FULL_OPENCV, "FULL_OPENCV", 12, 2, false},
    {FOV, "FOV", 5, 2, false},
    {SIMPLE_RADIAL_FISHEYE, "SIMPLE_RADIAL_FISHEYE", 4, 1, true},
    {RADIAL_FISHEYE, "RADIAL_FISHEYE", 5, 1, true},
    {THIN_PRISM_FISHEYE, "THIN_PRISM_FISHEYE", 12, 2, true},
    {SIMPLE_FISHEYE, "SIMPLE_FISHEYE", 3, 1, true},
    {FISHEYE, "FISHEYE", 4, 2, true}
};

Model const & model_by_id(int id) {
    for (Model const & model : models)
        if (model.id == id) return model;
    throw std::runtime_error("Unsupported COLMAP camera model ID " + std::to_string(id));
}

// Forward COLMAP projection of a pinhole ray (x,y,1) into normalized source
// coordinates. The output pixel -> source pixel direction avoids splat holes.
void distort(Model const & model, double const * k, double & x, double & y) {
    if (model.fisheye) {
        double const r = std::hypot(x, y);
        double const f = r > 0.0 ? std::atan(r) / r : 1.0;
        x *= f;
        y *= f;
    }
    double const r2 = x*x + y*y;
    double scale = 1.0, dx = 0.0, dy = 0.0;
    switch (model.id) {
    case SIMPLE_RADIAL: case SIMPLE_RADIAL_FISHEYE:
        scale += k[0] * r2;
        break;
    case RADIAL: case RADIAL_FISHEYE:
        scale += r2 * (k[0] + r2 * k[1]);
        break;
    case OPENCV_FISHEYE:
        scale += r2 * (k[0] + r2 * (k[1] + r2 * (k[2] + r2 * k[3])));
        break;
    case OPENCV: case FULL_OPENCV: case THIN_PRISM_FISHEYE:
        scale += r2 * (k[0] + r2 * k[1]);
        if (model.id == FULL_OPENCV) {
            scale += r2*r2*r2 * k[4];
            scale /= 1.0 + r2 * (k[5] + r2 * (k[6] + r2 * k[7]));
        } else if (model.id == THIN_PRISM_FISHEYE) {
            scale += r2*r2*r2 * (k[4] + r2 * k[5]);
            dx = k[6] * r2;
            dy = k[7] * r2;
        }
        dx += 2.0*k[2]*x*y + k[3]*(r2 + 2.0*x*x);
        dy += k[2]*(r2 + 2.0*y*y) + 2.0*k[3]*x*y;
        break;
    case FOV: {
        double const omega = k[0], r = std::sqrt(r2);
        if (omega != 0.0) {
            double const a = 2.0 * std::tan(0.5 * omega);
            scale = r > 0.0 ? std::atan(a*r) / (omega*r) : a/omega;
        }
        break;
    }
    default:
        break; // Pinhole, or equidistant fisheye without extra coefficients.
    }
    x = x*scale + dx;
    y = y*scale + dy;
}

struct PngInput {
    png_image image{};
    PngInput() { image.version = PNG_IMAGE_VERSION; }
    ~PngInput() { png_image_free(&image); }
};

} // namespace

int colmap_model_id(std::string const & name) {
    for (Model const & model : models)
        if (name == model.name) return model.id;
    throw std::runtime_error("Unsupported COLMAP camera model " + name);
}

std::size_t colmap_model_num_params(int model) {
    return model_by_id(model).num_params;
}

std::string prepare_colmap_image(ColmapCamera const & camera, std::string const & image_path,
    std::string const & tmp_dir, std::uint32_t image_id, mve::CameraInfo * info) {
    Model const & model = model_by_id(camera.model);
    auto const & p = camera.params;
    if (p.size() != model.num_params || !std::all_of(p.begin(), p.end(), [](double v) { return std::isfinite(v); }))
        throw std::runtime_error("Invalid COLMAP camera parameters for " + image_path);
    double const fx = p[0], fy = p[model.num_focals - 1];
    double const cx = p[model.num_focals], cy = p[model.num_focals + 1];
    if (!(fx > 0 && fy > 0))
        throw std::runtime_error("Invalid COLMAP focal length for " + image_path);

    auto const header = mve::image::load_file_headers(image_path);
    int const width = header.width, height = header.height;
    if (width <= 0 || height <= 0 || std::uint64_t(width) != camera.width || std::uint64_t(height) != camera.height)
        throw std::runtime_error("Image dimensions do not match COLMAP camera for " + image_path);
    if (width > std::numeric_limits<int>::max() / 3 / height)
        throw std::runtime_error("Image exceeds the MVE RGB size limit: " + image_path);
    if (header.type != mve::IMAGE_TYPE_UINT8)
        throw std::runtime_error("Expected 8-bit input image: " + image_path);

    info->paspect = static_cast<float>(fy / fx);
    info->flen = static_cast<float>(std::min(fx / width, fy / height));
    info->ppoint[0] = static_cast<float>(cx / width);
    info->ppoint[1] = static_cast<float>(cy / height);
    info->dist[0] = info->dist[1] = 0.0f;

    auto const extra = p.begin() + model.num_focals + 2;
    bool const warp = model.fisheye || std::any_of(extra, p.end(), [](double v) { return v != 0.0; });
    // MVE expects exactly three channels throughout texturing. PNG may also
    // advertise RGB while carrying transparency in a separate tRNS chunk.
    PngInput png;
    bool const is_png = png_image_begin_read_from_file(&png.image, image_path.c_str()) != 0;
    bool const convert_png = is_png && png.image.format != PNG_FORMAT_RGB;
    if (!warp && header.channels == 3 && !convert_png) return image_path;

    mve::ByteImage::Ptr source;
    if (convert_png) {
        source = mve::ByteImage::create(width, height, 3);
        png.image.format = PNG_FORMAT_RGB;
        png_color const black = {0, 0, 0};
        if (!png_image_finish_read(&png.image, &black, source->begin(), 0, nullptr))
            throw std::runtime_error("Cannot convert COLMAP PNG " + image_path + ": " + png.image.message);
    } else {
        source = mve::image::load_file(image_path);
        if (source->channels() == 1)
            source = mve::image::expand_grayscale<std::uint8_t>(source);
        if (source->channels() != 3)
            throw std::runtime_error("Expected RGB or grayscale image: " + image_path);
    }

    if (warp) {
        auto target = mve::ByteImage::create(width, height, 3);
        double const * k = p.data() + model.num_focals + 2;
        #pragma omp parallel for
        for (int v = 0; v < height; ++v) {
            for (int u = 0; u < width; ++u) {
                double x = (u + 0.5 - cx) / fx;
                double y = (v + 0.5 - cy) / fy;
                distort(model, k, x, y);
                double const sx = fx*x + cx - 0.5, sy = fy*y + cy - 0.5;
                if (sx >= 0 && sy >= 0 && sx <= width-1 && sy <= height-1)
                    source->linear_at(sx, sy, &target->at(u, v, 0));
            }
        }
        source = target;
    }
    std::string out = util::fs::join_path(tmp_dir, "colmap-" + std::to_string(image_id) + ".png");
    mve::image::save_png_file(source, out);
    return out;
}

TEX_NAMESPACE_END
