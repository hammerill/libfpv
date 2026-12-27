#!/bin/sh
# OpenMVS for one subset: densify, mesh, texture. 4 threads (WSL has ~7 GB).
set -e
t=$1
cd $(dirname $0)/../dense_$t
/home/hammerill/src/openMVS/make/bin/InterfaceCOLMAP -i . -o scene.mvs --image-folder images --max-threads 4
/home/hammerill/src/openMVS/make/bin/DensifyPointCloud scene.mvs --resolution-level 1 --number-views 6 --max-threads 4 -v 1
/home/hammerill/src/openMVS/make/bin/ReconstructMesh scene_dense.mvs --max-threads 4 -v 1
/home/hammerill/src/openMVS/make/bin/TextureMesh scene_dense_mesh.mvs --resolution-level 0 --max-threads 4 --export-type ply -v 1
