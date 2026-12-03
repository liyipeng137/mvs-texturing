MVS-Texturing
--------------------------------------------------------------------------------

This fork of [MVS-Texturing](https://github.com/nmoehrle/mvs-texturing) textures
triangle meshes from registered photographs. It keeps the original view selection
and seam leveling from [Let There Be Color! (ECCV 2014)](https://download.mmag.hrz.tu-darmstadt.de/media/FB20/GCC/paper/Waechter-2014-LTB.pdf).

### What this fork adds

- **Direct COLMAP input.** Read camera poses and intrinsics from a binary or
  text sparse model and load the registered images by relative filename.
  Supported distorted images are undistorted during loading.
- **Geometry-based UVs and atlas controls.** The default layout uses
  [xatlas](https://github.com/jpcy/xatlas) to unwrap the mesh and bake the
  seam-leveled photo patches. The CLI controls texture size and supports
  either a page limit or a fixed texel density.
- **Surface fill for unseen faces.** Small holes and larger unseen regions
  take colour from adjacent photo-textured faces along shared mesh edges.
  Large fill regions use one quarter of the photo regions' linear texel
  density by default. Isolated components use a configurable fallback colour.
- **Flat-shaded OBJ export.** The exporter writes `s off` and `v/vt` face
  indices, so Blender imports the textured mesh with flat shading.

### COLMAP examples

Run these from a dataset directory containing `sparse/0/`, `images/` and
`mesh.ply`. The mesh must share the COLMAP coordinate system. The commands
assume `texrecon` is on your PATH.

**1. Limit output to one texture.** With automatic density (`0`), the packer
can reduce texel density to fit the UV islands on one page.

```sh
mkdir -p output/single
texrecon --colmap_sparse=sparse/0 --xatlas_resolution=4096 \
    --xatlas_max_pages=1 --xatlas_texels_per_unit=0 \
    --data_term=area --outlier_removal=gauss_clamping --no_intermediate_results \
    images mesh.ply output/single/model
```

**2. Allow as many textures as needed.** A positive `--xatlas_texels_per_unit`
fixes the photo density and lets the packer create additional pages. The
example uses 700 texels per mesh unit. Adjust this value to your mesh scale.

```sh
mkdir -p output/fixed-density
texrecon --colmap_sparse=sparse/0 --xatlas_resolution=4096 \
    --xatlas_texels_per_unit=700 \
    --data_term=area --outlier_removal=gauss_clamping --no_intermediate_results \
    images mesh.ply output/fixed-density/model
```

`--xatlas_resolution=N` sets the **width and height of each PNG** in pixels.
The default is 4096 (4096 × 4096). Use
`--xatlas_resolution=8192` for 8192 × 8192 textures. `--xatlas_max_pages`
defaults to 1 and applies only with automatic density.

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

1.  `git clone https://github.com/liyipeng137/mvs-texturing.git`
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

Small unseen regions that touch a photo-textured face may stay at photo
density to avoid an extra UV seam. Components with no photo boundary use
`--xatlas_fill_color=128,128,128` by default.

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
