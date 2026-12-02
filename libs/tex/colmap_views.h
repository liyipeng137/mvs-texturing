#ifndef TEX_COLMAP_VIEWS_HEADER
#define TEX_COLMAP_VIEWS_HEADER

#include "texture_view.h"

TEX_NAMESPACE_BEGIN

// Load registered images in relative filename order. The view labels used by
// texrecon are dense indices into this order, independent of COLMAP's IDs.
void generate_colmap_texture_views(std::string const & sparse_dir,
    std::string const & image_dir, std::string const & tmp_dir,
    std::vector<TextureView> * views);

TEX_NAMESPACE_END

#endif
