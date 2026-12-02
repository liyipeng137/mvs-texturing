#ifndef TEX_UNSEEN_FILL_HEADER
#define TEX_UNSEEN_FILL_HEADER

#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

#include <math/vector.h>
#include <mve/mesh.h>

#include "defines.h"

TEX_NAMESPACE_BEGIN

class UnseenFill {
public:
    // Callback and returned colours use the baker's display RGB range [0, 255].
    using PhotoSampler = std::function<math::Vec3f(std::size_t, math::Vec3f const &)>;
    UnseenFill(mve::TriangleMesh::ConstPtr mesh, std::vector<std::size_t> const & fallback_face_ids,
        std::vector<unsigned char> const & is_photo_face, PhotoSampler const & sample_photo,
        math::Vec3f const & fallback_rgb);
    ~UnseenFill();

    math::Vec3f sample(std::size_t face_id, math::Vec3f const & bary) const;
    bool use_low_density(std::size_t face_id, float photo_density) const;

private:
    struct Data;
    std::unique_ptr<Data> data;
};

TEX_NAMESPACE_END

#endif
