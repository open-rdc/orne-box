#!/usr/bin/env bash
# つくばworldのメッシュを kyo0221/rsf_simulator の Releases (tc-2026) から models/tsukuba/meshes へ取得し、
# 航空写真を貼るための terrain_textured.obj を作る。
# (旧: Git LFS のコミット 9a720a02 から取得。Releases 版は経路沿いの細いポールが実寸の直方体になっている)
# 取得後は colcon build --symlink-install --packages-select orne_box_simulation を実行すること。
set -euo pipefail

url="https://github.com/kyo0221/rsf_simulator/releases/download/tc-2026/tsukuba_meshes.tar.gz"
sha256="65643659c174120fe98666881f849e66501f4f271f4c7ea38973c2409cd8e5df"
pkg_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mesh_dir="${pkg_dir}/models/tsukuba/meshes"
work="$(mktemp -d)"
trap 'rm -rf "${work}"' EXIT

echo "download: ${url}"
curl -fL --retry 3 -o "${work}/tsukuba_meshes.tar.gz" "${url}"
echo "${sha256}  ${work}/tsukuba_meshes.tar.gz" | sha256sum --check --quiet
tar xzf "${work}/tsukuba_meshes.tar.gz" -C "${work}"

mkdir -p "${mesh_dir}"
for name in terrain.obj terrain_collision.obj structures.obj structures_collision.obj; do
  mv "${work}/meshes/${name}" "${mesh_dir}/${name}"
  echo "updated: ${name}"
done

python3 "${pkg_dir}/scripts/make_tsukuba_aerial.py" --obj "${mesh_dir}/terrain.obj" "${mesh_dir}/terrain_textured.obj"
