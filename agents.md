# mp2p_icp: Agent Context Guide

Quick-start reference for AI agents and new contributors.

**How to maintain this file:** keep it factual and high level: project layout, core data
structures, invariants that must not be broken, and where to look. Do not document every
feature, and do not write narrative about why or how things evolved over time (that belongs
in commit messages and code comments). Update it only when something listed here changes.

## Project identity

**mp2p_icp** (Multi Primitive-to-Primitive ICP): C++ library and CLI toolkit for point
cloud registration and map building, part of the [MOLA](https://github.com/MOLAorg/mola)
framework. BSD-3-Clause. Version: see `package.xml`.

## Repository layout

Three sibling ROS packages, split so headless consumers don't pull GUI deps:

```
mp2p_icp/                    (repo root)
├── mp2p_icp_core/            # headless libs + CLI apps
│   ├── mp2p_icp_common/       # base utilities, Parameterizable
│   ├── mp2p_icp_map/          # metric_map_t, .mm I/O, georeferencing
│   ├── mp2p_icp/              # ICP: Matchers, Solvers, QualityEvaluators
│   ├── mp2p_icp_filters/      # filters, generators, voxel grid utilities
│   ├── python/                # Python bindings (see below)
│   ├── apps/ tests/ demos/ 3rdparty/ scripts/
├── mp2p_icp_viz/             # GUI apps (mm-viewer, icp-log-viewer) and mm-render
├── mp2p_icp/                 # metapackage (backward compat, no code)
├── packaging/pip/            # Python wheel (mp2p-icp on PyPI)
└── docs/                     # Sphinx sources
```

Build via colcon only (except the Python wheel). Each library exports its own CMake target (e.g.
`mola::mp2p_icp_map`). Headless consumers depend on `mp2p_icp_core`.

## Core data structure: `metric_map_t`

`mp2p_icp_map/include/mp2p_icp/metricmap.h`: named point cloud `layers` (CMetricMap),
`lines`, `planes`, optional `id` / `label` / `metadata` / `georeferencing`
(`geo_coord` + `T_enu_to_map`). Standard layer names: `PT_LAYER_*` constants.

`.mm` files: gzip-compressed MRPT `CSerializable` (`load_from_file()` / `save_to_file()`).

## CLI applications

Argument parsing uses CLI11. Each app has one role, set by what it reads and writes. A new
feature goes to the app whose role it fits, never to whichever one is at hand:

- `sm2mm`: the **only** app that builds a metric map (`.mm`) from a simple-map, always through
  a user pipeline (de-skew, filters, layers). Anything a map built from keyframes should carry
  (e.g. the place of each keyframe) is a pipeline variable or a filter, not an option of
  another app.
- `sm-cli`: simple-map in; simple-map, trajectory (TUM), rawlog or text out (inspect, cut,
  join, transform, level, partition). It **never writes `.mm` files**; it may build clouds in
  memory with `simplemap_to_metricmap()` for its own analysis (e.g. `level-walls`).
- `.mm` in: `mm-filter` (`.mm` to `.mm` through a pipeline), `mm-merge`, `mm-georef`,
  `mm-info`, and the exports `mm2las`, `mm2ply`, `mm2txt`, `mm2kml`, `mm2grid`.
- Other formats to `.mm`: `txt2mm` (CSV/TXT), `kitti2mm` (KITTI `.bin`).
- `rawlog-filter`: rawlog to rawlog through a pipeline. `icp-run`: one ICP run between two
  clouds or maps.
- Viz: `mm-viewer` and `mm-render` (off-screen, no GUI) show `.mm` files; `icp-log-viewer`
  shows ICP logs.

The PLY, LAS and TXT writers of `mm2ply`, `mm2las` and `mm2txt` live in `mp2p_icp_map`
(`point_cloud_export.h`), shared with the Python API.

## GUI apps (mp2p_icp_viz)

Dear ImGui (from the `mrpt_imgui_vendor` ROS package, target `imgui::imgui`). Shared code
in `apps/imgui_app_common/`; 3D views use `mrpt::imgui::CImGuiSceneView`.
`ImGuiAppShell` merges the vendor's Material Symbols font into the default one, so
`ICON_MS_*` macros work in labels; only a curated subset of icons is embedded (see the
vendor's `scripts/regenerate_icon_font.py`), others render as missing glyphs.

**Do not delete as dead code:** the axis-corner mini-viewports in mm-viewer are kept in
sync but invisible, because `CImGuiSceneView` only renders the `"main"` viewport.

## ICP pipeline

```
metric_map_t (local) + metric_map_t (global) + CPose3D (initial guess)
    → Matchers → Solvers → QualityEvaluators → iterate until convergence
```

All components are `Parameterizable`, configured via YAML.

**Determinism is a hard invariant:** offline runs must be byte-reproducible. Never use
`tbb::parallel_reduce`; use `tbb::parallel_deterministic_reduce` with an explicit grain
size. Guarded by `test-mp2p_solver_determinism`.

**Pose covariance conventions:** `Results::optimal_tf.cov` (every `covariance()` method)
is in the `CPose3DPDFGaussian` layout `[x y z yaw pitch roll]`, translation in the global
frame. The solvers linearize in the right SE(3) tangent `pose·exp([rho, omega])`, and the
GN `prior` information is applied in that tangent of the prior mean. Convert between the
two only with the helpers in `covariance.h`. Guarded by `test-mp2p_covariance_conventions`.
`InverseHessian` is analytic (closed-form tangent Jacobians in `src/tangent_jacobians.h`,
shared with `Censi3D` and the GN solver) and must match `InverseHessianNumeric`, its
finite-difference reference: `test-mp2p_covariance_analytic`. Pairings that do not determine the
pose give a `1e6` diagonal, never an exception. The GN solver's normal equations
must match the generic `3x12 * jacob_dDexpe_de()` product: `test-mp2p_gn_tangent_jacobians`.

**Cell maps (`Matcher_VoxelCell`):** a global layer implementing `NearestCellCapable`
(`mp2p_icp_map`; e.g. `mola::VoxelStatsMap`) offers per-cell plane or Gaussian models in metric
units; the matcher emits ordinary cov2cov pairings (cell mean, scan entity, information), so the
GN solver and its kernel take them unchanged. `scan_side` is an explicit mode, checked against the
local layer. All scan sides share `pair_information()`: plane `n n^T/(l0+s^2+n^T S n)+dI`, Gaussian
`(C+s^2 I+S)^-1+dI`; S=0 is CIO-LIO's residual. Guarded by `test-mp2p_matcher_voxel_cell`.
Scan sides: `points` (S=0); `point_covs` (per-point `cov_*` fields from
`FilterPointCovariances`, metric k-NN covariances). `thin_cell_rings` (0: off): cells fed by fewer
scan lines (`CellRef::rings`, 0 = unknown = never thin) define no normal, so they are paired as
Gaussians, without information along the scan point's elevation direction, and are left out of
the pair count, down to a quarter of the pairings (a bound on the scale). `gaussian_weight` (1)
scales the pairings with Gaussian and thin cells relative to those with planes. Optional per-call diagnostics:
`MP2P_ICP_VOXELCELL_FILE`.

**Learned increment covariance:** `IncrementCovarianceModel` predicts the covariance of an
odometry increment (right SE(3) tangent, translation first) from
`Results::measurement_information` and the increment; features, normalization and layers come
from a YAML model file at runtime. Models live in `mp2p_icp_core/models/` (installed to
`share/mp2p_icp_core/models/`) and are valid only for the platform, sensor and pipeline they were
trained on. `test-mp2p_increment_covariance` checks the C++ against golden vectors written by the
training scripts (`tests/data/`): regenerate both together when a model changes.

## Filter pipeline

Filters are chained and applied in-place to `metric_map_t`, configured via YAML
(`filters:` list of `class_name` + `params`). Invariants:

- Voxel keys come from `coord2idx`, which divides by the resolution (never multiply by a
  precomputed reciprocal) and rounds down with `std::floor`: a plain integer cast rounds
  toward zero and merges the two voxels on each side of an axis plane into one of double
  width. Guarded by `test-mp2p_voxel_grid_indexing`.
- Voxel hash functors return the full 32-bit hash, never masked to fewer bits: a bounded
  hash makes `tsl::robin_map` grow without limit once it holds that many keys.
- Never `insertPointFast()` into a layer with registered per-point fields: use
  `insertPointFrom()`, or field vectors fall out of sync with x/y/z.
- Load YAML files with `mp2p_icp::load_yaml_file()` (`yaml_variables.h`), never
  `yaml::FromFile()`, so `${VAR|default}` variables get expanded.
- Large-plane segmentation of clouds and maps is `segment_planes()` (`plane_segmentation.h`),
  wrapped by `FilterPlaneSegmentation`. Its output must not depend on the thread count: parallel
  loops write only their own slots, and sorts use total orders. Guarded by
  `test-mp2p_plane_segmentation`.

## Keyframe metadata (`mp2p_icp_map`, `keyframe_metadata.h`)

Each simple-map keyframe may hold one `CObservationComment` with sensorLabel `metadata`, a YAML
map of per-keyframe facts ("MOLA keyframe metadata", docs page `simplemap-keyframe-metadata`).
Read and write it only through `get_keyframe_metadata()` / `set_keyframe_metadata()`: each
top-level key belongs to its producer, and every tool that rewrites a keyframe keeps the keys it
does not know. The setter keeps the text of the other entries in block-style maps with plain or
simply quoted top-level keys (what every producer writes) and writes anything else again whole; strings that are quoted YAML scalars stand
for their contents. Before MRPT 3.7 the printer writes strings as they are (the setter quotes
them when needed); from 3.7 on it quotes them itself (the setter unquotes pre-quoted ones, which
it detects at run time). The result is parsed once and must read back as asked. It changes the CSensoryFrame it gets (the
comment object itself is replaced, never changed). No map-level data in it: cutting a map must
not break anything.

## Simple-map partitions and leveling by place (`mp2p_icp_filters`)

`keyframe_overlap.h` (oriented-voxel signatures, an incremental keyframe similarity graph),
`graph_partition.h` (sparse normalized cuts: Lanczos Fiedler vector plus a sweep cut, Eigen only),
`simplemap_partition.h` (submaps of keyframes that see the same place, stored as the `place` entry
of each keyframe's metadata, the smooth up field) and `level_by_place.h` (positions solved on a graph, not integrated in time). Used by
`sm-cli partition`, `sm-cli info` (lists the stored places), `sm-cli level-walls --by-submap`, sm2mm
(the `place_id` variable, with `FilterSetPointCloudField`), and by live partitions of growing maps
(signature updates with `keep_signatures`, warm-started cuts, an optional clear-cut test that flags
parts as unclear instead of cutting paths in the open). Outputs must not depend on the thread
count: parallel loops write only their own slots, and ties break by index.
`sm-cli level-walls` (all modes) refuses, leaving the map untouched, when its references are not
plumb walls and level floors: walls contradicting floors, or walls off plumb by their median
(`wall_deviation_deg()`, `--max-wall-deviation-deg`: rock, tunnels, terrain lean with their floors).

## Python bindings (`mp2p_icp_core/python/`)

One pybind11 extension module, `mp2p_icp._core` (`src/`), wrapping the four libraries, plus
the pure Python package `mp2p_icp` (`mp2p_icp/`: re-exports, `align()` and its bundled
`configs/`, PLY/PCD readers, `interop`, `render`). Tests: `tests/` (pytest, ctest
`python_mp2p_icp`). Built only if pybind11 is found, installed into
`lib/pythonX.Y/site-packages` (override: `MP2P_ICP_PYTHON_INSTALL_DIR`).

- It shares types and the MRPT class registry with the `mrpt` Python package: use the same
  libmrpt_*.so and the same pybind11 version as MRPT's bindings, never bundled copies. Return
  and accept MRPT types (`mrpt.maps`, `mrpt.poses`...) instead of re-binding them, and import
  their Python modules first (done in `_core` and `__init__.py`).
- `Parameterizable` objects and their `ParameterSource` hold raw pointers to each other: the
  Python `ICP`, `FilterPipeline` and `Generators` are holder structs owning both, never copied
  nor exposing the pipeline modules.
- Release the GIL around long C++ calls (ICP, filters, I/O); acquire it in callbacks (the ICP
  iteration hook), whose Python exceptions are re-raised after `align()`.
- Loaders of maps, ICP logs and pipelines import the `mola_metric_maps` Python module (once,
  if installed) when a `mola::` class is not registered (`load_with_class_plugins()`,
  `require_registered_classes()` in `py_common.h`). Pipeline loaders validate the YAML
  structure first (ValueError); MRPT exceptions become RuntimeError with the clean message and
  the full text in `cpp_traceback` (module-local translator).
- After changing bindings, regenerate the committed `mp2p_icp/_core.pyi` with
  `scripts/generate_stubs.py`. Docs: `docs/source/mp2p_icp_python.rst`.
- pip wheel `mp2p-icp` (`packaging/pip/`, read its `README-dev.md`): a scikit-build-core
  superbuild against the C++ SDK of the `mrpt3` wheel, whose `libmrpt_*.so` and oneTBB it
  links via RPATH and must never bundle. It ships its own C++ SDK (`mp2p_icp/sdk`: the four
  libraries, headers, relocatable CMake configs and the mola_common CMake functions; a
  `cmake.prefix` entry point) for downstream wheels such as `mola-metric-maps`, checked by
  `tests/sdk_consumer`. CI: `.github/workflows/python-wheels.yml`. `packaging/COLCON_IGNORE`
  keeps colcon away from it.

## Build and test

```bash
cd ~/ros2_ws
colcon build --packages-select mp2p_icp        # everything (metapackage)
colcon test  --packages-select mp2p_icp_core   # gtest, one file per component in tests/
```

LTO is disabled for GCC < 12 (it miscompiles devirtualized calls into MRPT classes).

## Dependencies

MRPT 3.x, CLI11, TBB (optional), `mola_common` (colcon
workspace), `mola_imu_preintegration` (optional, for `FilterDeskew`).

MRPT 2.x is obsolete: do not add code paths, workarounds or features for it. The "stable"
CI jobs use the older MRPT 3.x of the ROS main repos, so APIs from newer releases must be
guarded (feature macros such as `MRPT_HAS_METRIC_MAP_POINTS_VIEW`, or `MRPT_VERSION`).

- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

## Coding conventions

- Public headers in `<module>/include/mp2p_icp/`, implementations in `<module>/src/`
- Register classes with `DEFINE_MRPT_OBJECT` / `IMPLEMENTS_MRPT_OBJECT`
- Numeric parameters a user might write as a formula must use `DECLARE_PARAMETER_*`,
  never `MCP_LOAD_*` (which silently truncates expressions)
- Frame naming: `T_A_to_B` = pose of {B} as seen from {A}
- Always brace `if`/`for`/`while`; one variable per declaration; anonymous namespaces
  instead of `static`; American spelling; no en/em dashes; clang-format-14
- Don't sign commits as an AI agent

## Update rules

- New/updated `mp2p_icp_filters` classes (new classes, parameters, behavior): keep
  `docs/source/mp2p_icp_filters.rst` in sync, and `~/code/mp2p-pipeline-editor-sources`
  if it exists (read its `README.md`)
- New/updated CLI apps (new apps, arguments, behavior): keep `docs/source/app_<name>.rst`
  (including the `--help` output it embeds), `mp2p_icp_applications.rst`, the app's
  `README.md`, the root `README.md` app list and the app list above in sync. A new app page
  also needs its `.. include::` stub in the MOLAorg/mola repo (`docs/source/`, plus its
  listings in `map-tools.rst` / `why-mola.rst`), or the docs CI fails

- **ABI and versions**: shared libraries get the SOVERSION `MAJOR.MINOR` of `package.xml`, so a
  patch release must keep the ABI. Changing the layout of a public type (data members added,
  removed or reordered, virtual functions) or an exported signature needs a minor bump
  (`catkin_prepare_release --bump minor`): otherwise packages built against the previous patch
  release load the new library and silently corrupt memory (e.g. a struct grown by the library
  overruns the caller's stack copy).

## MRPT3 to-do

Once ported to MRPT 3, drop the glut/freeglut3-dev dependency and delete this section.

## Compatibility gates

Last checked 2026-12-11, against the binary sync of humble, jazzy and lyrical (kilted is EOL), and
rosdistro for rolling (no synced binaries for its platform yet).
MRPT is the `mrpt3` release: MRPT 3 is required, so tests against MRPT 2.x versions are dead code.

| Gate | Used in | Provided by | First version | Added | In all active distros |
|---|---|---|---|---|---|

Not listed, as optional dependencies: `MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION`, `MP2P_HAS_TBB`,
`MP2P_HAS_SSE2`, `MP2P_HAS_AVX`.
