#include "colmap_views.h"
#include "colmap_camera.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <math/quaternion.h>
#include <util/file_system.h>

TEX_NAMESPACE_BEGIN
namespace {

struct RegisteredImage {
    std::uint32_t id, camera_id;
    std::array<double, 4> q;
    std::array<double, 3> t;
    std::string name;
};

using CameraMap = std::map<std::uint32_t, ColmapCamera>;

template <typename T>
T read_little(std::istream & input) {
    unsigned char bytes[sizeof(T)];
    if (!input.read(reinterpret_cast<char *>(bytes), sizeof(T)))
        throw std::runtime_error("Truncated binary record");
    std::uint16_t const one = 1;
    if (*reinterpret_cast<unsigned char const *>(&one) == 0)
        std::reverse(bytes, bytes + sizeof(T));
    T value;
    std::memcpy(&value, bytes, sizeof(T));
    return value;
}

bool next_text_record(std::istream & input, std::string & line) {
    while (std::getline(input, line)) {
        auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#') continue;
        line.erase(line.find_last_not_of(" \t\r") + 1);
        return true;
    }
    return false;
}

CameraMap read_cameras(std::string const & path, bool binary) {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("Cannot open " + path);
    CameraMap cameras;
    try {
        std::uint64_t remaining = binary ? read_little<std::uint64_t>(input) : 0;
        std::string line;
        while (binary ? remaining > 0 : next_text_record(input, line)) {
            ColmapCamera camera;
            std::uint32_t id;
            if (binary) {
                --remaining;
                id = read_little<std::uint32_t>(input);
                camera.model = read_little<std::int32_t>(input);
                camera.width = read_little<std::uint64_t>(input);
                camera.height = read_little<std::uint64_t>(input);
                camera.params.resize(colmap_model_num_params(camera.model));
                for (double & p : camera.params) p = read_little<double>(input);
            } else {
                std::istringstream row(line);
                std::string model;
                if (!(row >> id >> model >> camera.width >> camera.height))
                    throw std::runtime_error("Invalid camera record");
                camera.model = colmap_model_id(model);
                camera.params.resize(colmap_model_num_params(camera.model));
                for (double & p : camera.params) {
                    if (!(row >> p)) throw std::runtime_error("Missing or invalid " + model + " camera parameter");
                }
                std::string extra;
                if (row >> extra) throw std::runtime_error("Unexpected extra " + model + " camera parameter");
            }
            if (!cameras.emplace(id, std::move(camera)).second)
                throw std::runtime_error("Duplicate CAMERA_ID " + std::to_string(id));
        }
    } catch (std::exception const & e) {
        throw std::runtime_error(path + ": " + e.what());
    }
    return cameras;
}

std::vector<RegisteredImage> read_images(std::string const & path, bool binary) {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("Cannot open " + path);
    std::vector<RegisteredImage> images;
    try {
        // Each binary POINTS2D entry contains two doubles and a 64-bit point ID.
        // Skip the tracks without loading them, including for the last image.
        std::streamoff end = 0;
        if (binary) {
            input.seekg(0, std::ios::end);
            end = input.tellg();
            input.seekg(0);
        }
        std::uint64_t remaining = binary ? read_little<std::uint64_t>(input) : 0;
        std::string line;
        std::set<std::uint32_t> ids;
        while (binary ? remaining > 0 : next_text_record(input, line)) {
            RegisteredImage image;
            if (binary) {
                --remaining;
                image.id = read_little<std::uint32_t>(input);
                for (double & q : image.q) q = read_little<double>(input);
                for (double & t : image.t) t = read_little<double>(input);
                image.camera_id = read_little<std::uint32_t>(input);
                std::getline(input, image.name, '\0');
                auto n = read_little<std::uint64_t>(input);
                std::streamoff pos = input.tellg();
                if (pos < 0 || pos > end || n > static_cast<std::uint64_t>((end - pos) / 24))
                    throw std::runtime_error("Truncated POINTS2D for " + image.name);
                input.seekg(static_cast<std::streamoff>(n * 24), std::ios::cur);
            } else {
                std::istringstream row(line);
                if (!(row >> image.id >> image.q[0] >> image.q[1] >> image.q[2] >> image.q[3]
                          >> image.t[0] >> image.t[1] >> image.t[2] >> image.camera_id))
                    throw std::runtime_error("Invalid registered image record");
                std::getline(row >> std::ws, image.name);
                // The second line belongs to this image even when it is empty.
                if (!std::getline(input, line))
                    throw std::runtime_error("Missing POINTS2D line for " + image.name);
            }
            if (image.name.empty()) throw std::runtime_error("Empty image name");
            if (!ids.insert(image.id).second)
                throw std::runtime_error("Duplicate IMAGE_ID " + std::to_string(image.id));
            images.emplace_back(std::move(image));
        }
    } catch (std::exception const & e) {
        throw std::runtime_error(path + ": " + e.what());
    }
    return images;
}

mve::CameraInfo camera_pose(RegisteredImage const & image) {
    // Both COLMAP and MVE map world coordinates into a right/down/forward camera.
    math::Quat4d q(image.q[0], image.q[1], image.q[2], image.q[3]);
    double const norm = q.norm();
    if (!(norm > 0.0) || !std::isfinite(norm))
        throw std::runtime_error("Invalid rotation for " + image.name);
    q /= norm;
    double rotation[9];
    q.to_rotation_matrix(rotation);
    mve::CameraInfo info;
    std::copy(rotation, rotation + 9, info.rot);
    for (int i = 0; i < 3; ++i) {
        info.trans[i] = static_cast<float>(image.t[i]);
        if (!std::isfinite(info.trans[i]))
            throw std::runtime_error("Invalid translation for " + image.name);
    }
    return info;
}

} // namespace

void generate_colmap_texture_views(std::string const & sparse_dir,
    std::string const & image_dir, std::string const & tmp_dir, std::vector<TextureView> * views) {
    std::string cams = util::fs::join_path(sparse_dir, "cameras");
    std::string imgs = util::fs::join_path(sparse_dir, "images");
    bool binary = util::fs::file_exists((cams + ".bin").c_str()) &&
                  util::fs::file_exists((imgs + ".bin").c_str());
    if (!binary && !(util::fs::file_exists((cams + ".txt").c_str()) &&
                     util::fs::file_exists((imgs + ".txt").c_str())))
        throw std::runtime_error("Expected cameras.bin + images.bin or cameras.txt + images.txt in " + sparse_dir);
    std::string const ext = binary ? ".bin" : ".txt";
    CameraMap cameras = read_cameras(cams + ext, binary);
    auto images = read_images(imgs + ext, binary);
    if (images.empty()) throw std::runtime_error("No registered images in " + imgs + ext);
    std::sort(images.begin(), images.end(), [](RegisteredImage const & a, RegisteredImage const & b) {
        return a.name < b.name;
    });

    std::vector<TextureView> result;
    result.reserve(images.size());
    for (std::size_t i = 0; i < images.size(); ++i) {
        auto const & image = images[i];
        if (i && images[i - 1].name == image.name)
            throw std::runtime_error("Duplicate registered image name: " + image.name);
        auto camera = cameras.find(image.camera_id);
        if (camera == cameras.end())
            throw std::runtime_error("Unknown CAMERA_ID " + std::to_string(image.camera_id) + " for " + image.name);
        auto info = camera_pose(image);
        std::string src = util::fs::abspath(util::fs::join_path(image_dir, image.name));
        auto file = prepare_colmap_image(camera->second, src, tmp_dir, image.id, &info);
        result.emplace_back(i, info, file);
    }
    views->swap(result);
    std::cout << "\tLoaded " << views->size() << " registered COLMAP images from " << sparse_dir << std::endl;
}

TEX_NAMESPACE_END
