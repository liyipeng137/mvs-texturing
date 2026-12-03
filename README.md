MVS-Texturing
--------------------------------------------------------------------------------

Welcome to our project that textures 3D reconstructions from images.
This project focuses on 3D reconstructions generated using structure from
motion and multi-view stereo techniques, however, it is not limited to this
setting.

The algorithm was published in Sept. 2014 on the
*European Conference on Computer Vision* in 
[Let There Be Color! Large-Scale Texturing of 3D Reconstructions](https://download.mmag.hrz.tu-darmstadt.de/media/FB20/GCC/paper/Waechter-2014-LTB.pdf)
see publication details below.

Dependencies
--------------------------------------------------------------------------------

The code and the build system have the following prerequisites:

- cmake (>= 3.1)
- git
- make
- gcc (>= 5.0.0) or a compatible compiler
- libpng (>= 1.6), libjpg, libtiff, libtbb


Furthermore the build system automatically downloads and compiles the following
dependencies (so there is nothing you need to do here):

- rayint
    https://github.com/nmoehrle/rayint
- Eigen
    https://libeigen.gitlab.io
- Multi-View Environment
    https://github.com/simonfuhrmann/mve
- mapMAP
    https://github.com/dthuerck/mapmap_cpu

Compilation ![Build Status](https://travis-ci.org/nmoehrle/mvs-texturing.svg)
--------------------------------------------------------------------------------

1.  `git clone https://github.com/nmoehrle/mvs-texturing.git`
2.  `cd mvs-texturing`
3.  `mkdir build && cd build && cmake ..`
4.  `make` (or `make -j` for parallel compilation)

If something goes wrong during compilation you should check the output of the
cmake step. CMake checks all dependencies and reports if anything is missing.

If you think that there is some problem with the build process on our side
please tell us.

If you are trying to compile this under windows (which should be possible but
we haven't checked it) and you feel like we should make minor fixes to support
this better, you can also tell us.


Execution
--------------------------------------------------------------------------------

The inputs are registered photographs and a triangle PLY in the same world
coordinate system. Create the output directory and pass an output prefix
without an extension. The result is an OBJ, an MTL and one or more PNG maps.
The OBJ uses `s off` and vertex/UV face indices (`v/vt`) so Blender imports it with flat shading.

For a COLMAP reconstruction, pass the actual sparse model directory and
the root directory containing the images named by that model:

```sh
mkdir -p output
texrecon --colmap_sparse=sparse/0 --data_term=area --outlier_removal=gauss_clamping \
    --no_intermediate_results images mesh.ply output/model
```

The reader accepts `cameras.bin` plus `images.bin`, or their native text
counterparts, and prefers the binary pair when both formats are present.
Only registered images are used. Relative filenames may contain subdirectories.
The supplied 8-bit PNG/JPEG images must match their camera dimensions and
calibration. Undistorted images should use the matching undistorted sparse
model. Pinhole RGB images are read directly. For distorted images the reader
resamples to a temporary pinhole image with the same dimensions, focal lengths
and principal point. A single pinhole view covers the forward field of view.

Supported COLMAP camera models include `SIMPLE_PINHOLE`, `PINHOLE`,
`SIMPLE_RADIAL`, `RADIAL`, `OPENCV`, `FULL_OPENCV`, `FOV`,
`SIMPLE_FISHEYE`, `FISHEYE`, `SIMPLE_RADIAL_FISHEYE`, `RADIAL_FISHEYE`,
`OPENCV_FISHEYE` and `THIN_PRISM_FISHEYE`. Other model IDs produce an error.
The COLMAP model's sparse 3D points are optional. When reusing a labeling
file with `-L`, the prepared mesh and registered views must match. COLMAP
views are indexed in relative filename order.

The existing scene inputs use the same three positional arguments. To read
paired images and `.cam` files, an NVM bundle, or an MVE scene, omit
`--colmap_sparse` and pass the scene descriptor in place of `images`.

#### Texture layout and unseen surfaces

By default, `texrecon` unwraps the mesh with xatlas, bakes seam-leveled
photographic colours, and fills all unseen regions (including small holes)
from their shared mesh edges with photo-textured faces. Large fill regions
use **one quarter of the photo regions' linear texel density**. Small anchored
regions may stay at photo density to avoid an extra UV seam. Components with
no photo boundary use `--xatlas_fill_color=128,128,128` by default.

- `--xatlas_resolution=4096` sets the square page size. With automatic
  density, `--xatlas_max_pages=1` fits the result on one page by default.
- A positive `--xatlas_texels_per_unit` fixes photo density and allows as
  many pages as needed. Use this to compare texture budgets at the same density.
- `--xatlas_fill_scale=0.25` sets relative fill density. Zero disables the
  surface fill. `--keep_unseen_faces` retains unseen faces on a shared plain
  swatch when filling is disabled.
- `--uv_layout=projection` selects the photographic patch layout. In this
  mode unseen faces are omitted unless `--keep_unseen_faces` is passed.
- For large connected meshes, `--xatlas_group_faces=32768` partitions faces
  spatially before charting. Groups can be processed in parallel and their
  boundaries introduce extra UV seams.

Poisson editing still levels seams between photographs. The old
`--skip_hole_filling` option is accepted for compatibility and can be omitted.


Troubleshooting
--------------------------------------------------------------------------------

When you encounter errors or unexpected behavior please make sure to switch
the build type to debug e.g. `cmake -DCMAKE_BUILD_TYPE=DEBUG ..`, recompile
and rerun the application. Because of the computational complexity the default
build type is RELWITHDEBINFO which enables optimization but also ignores
assertions. However, these assertions could give valuable insight in failure cases.


License, Patents and Citing
--------------------------------------------------------------------------------
Our software is licensed under the BSD 3-Clause license, for more details see
the LICENSE.txt file. The bundled xatlas sources are based on jpcy/xatlas
revision `f700c77` and carry the notices in their source and
[license](third_party/xatlas/LICENSE).

If you use our texturing code for research purposes, please cite our paper:
```
@inproceedings{Waechter2014Texturing,
  title    = {Let There Be Color! --- {L}arge-Scale Texturing of {3D} Reconstructions},
  author   = {Waechter, Michael and Moehrle, Nils and Goesele, Michael},
  booktitle= {Proceedings of the European Conference on Computer Vision},
  year     = {2014},
  publisher= {Springer},
}
```

Contact
--------------------------------------------------------------------------------
If you have trouble compiling or using this software, if you found a bug or if
you have an important feature request, please use the issue tracker of the [github repository
](https://github.com/nmoehrle/mvs-texturing).
