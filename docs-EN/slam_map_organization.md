# SLAM Map Bundle Organization

This document describes how saved indoor SLAM maps are generated, organized on disk, validated, and synced with Hugging Face (`frogcar/slam-data`).

## 1. How Map Bundles Are Generated

All indoor SLAM sessions persist their outputs through [scripts/save_mapping_session.sh](../scripts/save_mapping_session.sh) and [scripts/save_mapping_session.py](../scripts/save_mapping_session.py), using shared geometry and validation helpers in [scripts/mapping_session_utils.py](../scripts/mapping_session_utils.py).

Two workflows produce map bundles:

1. **Manual SLAM** (`make launch-slam` / [src/bringup/launch/system_slam.launch.py](../src/bringup/launch/system_slam.launch.py)):
   - Drive the robot manually until the area is covered, bring it to a complete stop, and run:
     ```bash
     scripts/save_mapping_session.sh <map_name>
     ```
2. **Autonomous Survey** (`make launch-survey` / [`src/bringup/launch/system_survey.launch.py`](../src/bringup/launch/system_survey.launch.py)):
   - [`survey_node.py`](../src/survey/survey_mode/survey_mode/survey_node.py) explores autonomously, returns to `(0, 0)`, waits `pre_save_settle_delay` seconds (`2.5s` by default in [`survey_mode.yaml`](../src/survey/survey_mode/config/survey_mode.yaml)), and automatically invokes `scripts/save_mapping_session.sh`.
   - Survey bundles are auto-named `<map_name_prefix>_YYYYMMDD_HHMMSS` (default prefix: `survey`; if a collision occurs, `_1`, `_2`, ... is appended). By default (`save_new_map: true`, `save_map_on_match: false`), a bundle is saved when no existing database map was matched.

### Storage Root & Naming Rules

- **Runtime root (`$FYP_RUNTIME_ROOT`)**: Defaults to `~/frogbot2026/runtime-data` (overridable via `FYP_RUNTIME_ROOT` or `--runtime-root`).
- **Indoor map bundle directory**: `<runtime_root>/maps/indoor/<map_name>/`
- **Allowed `<map_name>` format**: `1-64` characters matching `^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$`.
- **What lives elsewhere**:
  - Session rosbags and survey summaries live under `<runtime_root>/logs/<session>/data/` (for example `slam_bag/` and `survey_summary.txt`), separate from map bundles.
  - Outdoor GPS route graphs use `<runtime_root>/maps/*.geojson` and `<runtime_root>/gnss/` (not inside `maps/indoor/`).
  - Local Hugging Face upload tracking state is stored at `<runtime_root>/maps/.hf_upload_state.json` (outside `maps/indoor/` so it is never uploaded to the dataset).

---

## 2. Directory Tree

Each saved map bundle contains 15 tracked artifacts across the bundle root and three subdirectories:

```text
<runtime_root>/maps/indoor/<map_name>/
├── manifest.yaml
├── destinations.yaml
├── regions.yaml
├── navigation/
│   ├── map.yaml
│   ├── map.pgm
│   ├── slam_toolbox.posegraph
│   └── slam_toolbox.data
├── localization/
│   ├── map_raw.pcd
│   ├── map_localization.pcd
│   ├── poses.txt
│   ├── patches/
│   │   ├── 0.pcd
│   │   ├── 1.pcd
│   │   └── ...
│   └── descriptor_index/
│       └── scan_context.yaml
└── calibration/
    ├── map_3d_to_map_2d.yaml
    ├── alignment_report.yaml
    └── alignment_overlay.png
```

---

## 3. File-by-File Reference

### 3.1 Bundle Root

| File | Generator | Format & Role | Downstream Consumers |
|---|---|---|---|
| `manifest.yaml` | `save_mapping_session.py` (`build_manifest`) | YAML (`schema_version: 1`) acting as the bundle index, provenance record, and quality gate summary. | `system_travel.launch.py`, `upload_slam_maps.py` |
| `destinations.yaml` | `save_mapping_session.py` (stub if absent) | YAML (`schema_version: 1`) mapping named destinations (`display_name`, `aliases`, `pose: {x, y, yaw}`, `approach`) in `map_2d` / `map` coordinates. | `indoor_navigation_manager` (`NavigateNamedDestination`), Foxglove adapter |
| `regions.yaml` | Copied from `--regions-file`, or empty stub | YAML (`schema_version: 1`) defining named 2D polygon regions (`polygon: [[x, y], ...]`). Used both for per-region 2D/3D alignment checks and for tagging Scan Context candidates by region. | `save_mapping_session.py`, `localizer` (`/localizer/global_relocalize`) |

Key sections inside `manifest.yaml`:

- **Identity & provenance**: `schema_version`, `map_id`, `map_name`, `created_at` (UTC ISO-8601), `runtime_root`, `git: {branch, commit}`.
- **Logical frames**: `frames: {navigation: map_2d, localization: map_3d, runtime: map}`.
- **Artifact registry & sizes**: `artifacts` (relative paths to all 14 sibling artifacts) and `artifact_info` (`exists`, `bytes` for primary files).
- **Save & processing diagnostics**: `save_outputs` (raw CLI/service stdout), `processing_outputs` (`downsample` point counts & leaf size, `descriptor_index` candidate/keyframe/region counts, optional `alignment_recalibration`).
- **Validation gates**: `stationary_check`, `patch_pose_integrity`, `frame_check`, `alignment_diagnostic`, `artifact_integrity`, `calibration: {file, accepted}`, `consistency_ok`, and `errors`.
- **RTK snapshot (informational)**: `rtk_snapshot` (`/rtk/status`, `/heading` once) and `geo_registration_readiness`. Note that indoor invalid/float RTK samples are recorded for reference only; geo-registration requires RTK Fixed samples plus heading.

---

### 3.2 `navigation/` (2D Occupancy Map & Pose Graph — `map_2d` Frame)

In Travel mode, `map_2d` is exposed to Nav2 as the runtime `map` frame.

| File | Generator | Format & Role | Downstream Consumers |
|---|---|---|---|
| `navigation/map.yaml` | `ros2 run nav2_map_server map_saver_cli` | Nav2 map metadata (`image`, `resolution`, `origin`, `negate`, `occupied_thresh`, `free_thresh`). | Nav2 `map_server`, AMCL, `save_mapping_session.py` |
| `navigation/map.pgm` | `map_saver_cli` | Binary PGM (`P5`) 2D occupancy grid image generated from Slam Toolbox `/map`. | Nav2 `map_server`, AMCL, `save_mapping_session.py` |
| `navigation/slam_toolbox.posegraph` | `/slam_toolbox/serialize_map` (`slam_toolbox/srv/SerializePoseGraph`) | Serialized Slam Toolbox pose graph for offline inspection or map continuation. | `slam_toolbox` (offline/continuation) |
| `navigation/slam_toolbox.data` | `/slam_toolbox/serialize_map` | Binary scan/node data paired with `slam_toolbox.posegraph`. | `slam_toolbox` (offline/continuation) |

> [!TIP]
> If `navigation/map.pgm` contains isolated 1–3 cell sensor speckles, you can generate a cleaned preview with `scripts/clean_occupancy_map.py` (which uses 8-connectivity and restores removed cells to their boundary majority) and inspect it before replacing `map.pgm`.

---

### 3.3 `localization/` (3D PGO Point Cloud & Descriptors — `map_3d` Frame)

Generated by [`pgo_node.cpp`](../src/perception/pgo/src/pgo_node.cpp) via `/pgo/save_maps` (`{file_path: '<map3d_dir>', save_patches: true}`) and post-processed by `save_mapping_session.py`.

| File / Directory | Generator | Format & Role | Downstream Consumers |
|---|---|---|---|
| `localization/map_raw.pcd` | `/pgo/save_maps` writes `map.pcd`, renamed to `map_raw.pcd` | Full-resolution binary PCD (`VERSION 0.7`) assembled by transforming every keyframe `body_cloud` by its optimized `(t_global, r_global)`. Archived for offline inspection/reprocessing; not loaded on the Jetson during navigation. | Offline analysis, `save_mapping_session.py` |
| `localization/map_localization.pcd` | `downsample_pcd()` in `mapping_session_utils.py` | Voxel-downsampled binary PCD (`VERSION 0.7`, fields `x y z intensity`, default `--localization-voxel-m 0.10`). | `localizer_node` (ICP/GICP startup registration), `save_mapping_session.py` |
| `localization/poses.txt` | `/pgo/save_maps` | Plain-text keyframe pose table in `map_3d`. Each line has 8 whitespace-separated tokens: `<patch_filename> x y z qw qx qy qz` (e.g., `0.pcd ...`). Must match `patches/*.pcd` 1-to-1. | `build_scan_context_index()`, `patch_pose_integrity()` |
| `localization/patches/*.pcd` | `/pgo/save_maps` | Per-keyframe body-frame point clouds (`0.pcd`, `1.pcd`, ...), one file per keypose in `poses.txt`. | `build_scan_context_index()`, offline PGO/relocalization debugging |
| `localization/descriptor_index/scan_context.yaml` | `build_scan_context_index()` | YAML (`schema_version: 1`) storing `rings` (`20`), `sectors` (`60`), `max_radius_m` (`20.0`), `keyframe_stride` (`5`, plus always the last keyframe), and per-candidate `patch`, `position`, `quaternion_wxyz`, `region` (evaluated in `map_2d` when transform is available), `ring_key`, and flattened `descriptor`. | `localizer_node` (`/localizer/global_relocalize`), `survey_node` (database discovery & matching) |

---

### 3.4 `calibration/` (`map_3d` $\rightarrow$ `map_2d` Alignment)

Because Slam Toolbox (`map_2d`) and PGO (`map_3d`) run independent optimizers, their map frames are not assumed to be identical. `save_mapping_session.py` computes the planar rigid transform $T_{\text{map\_2d},\,\text{map\_3d}} \in SE(2)$ by extracting vertical wall structures from `map_localization.pcd` (default `0.06m` XY grid cells with $\ge 3$ points and $\ge 0.50\text{m}$ vertical $z$-span) and registering them against occupied cells (`pixel <= 20`) from `navigation/map.pgm`.

| File | Generator | Format & Role | Downstream Consumers |
|---|---|---|---|
| `calibration/map_3d_to_map_2d.yaml` | `write_alignment_artifacts()` | YAML (`schema_version: 1`) containing `parent_frame: map_2d`, `child_frame: map_3d`, `transform: {x, y, yaw}`, `quality`, and `accepted`. | `system_travel.launch.py`, `localizer_node`, `prior_map_tf_authority` |
| `calibration/alignment_report.yaml` | `write_alignment_artifacts()` | Detailed registration report: `wall_rmse_m`, `wall_p95_m`, `overlap_ratio`, `initial_best_candidate_score`, `initial_second_candidate_score`, `candidate_score_gap`, `ambiguous`, `regional_metrics`, `thresholds`, `points_2d`, `points_3d`, and `source_extraction`. | Human QC, `--recalibrate-only` diagnostics |
| `calibration/alignment_overlay.png` | `save_alignment_overlay()` | RGB visual verification overlay (`0.05m` pixel scale, capped at `2000px`). **Red**: 2D occupied map walls; **Cyan**: transformed 3D vertical walls; **Green**: overlapping cells. | Human visual QC |

---

## 4. Validation Gates, Exit Codes & Offline Recalibration

### Validation Gates (`consistency_ok`)

`manifest.yaml` sets `consistency_ok: true` only when **all** of the following pass and `errors` is empty:

1. **Stationary gate (`stationary_check.ok`)**: Checks `/fastlio2/lio_odom` and `/odom_CBoar` twice over `--stationary-hold-s` (default `2.0s`); linear speed must be $\le 0.03\text{ m/s}$ and angular speed $\le 0.05\text{ rad/s}$ (and live `/cmd_vel`, if observed, must also satisfy the same bounds).
2. **Patch/pose integrity (`patch_pose_integrity.ok`)**: `localization/poses.txt` is non-empty and matches `localization/patches/*.pcd` 1-to-1 with zero missing or extra files.
3. **Frame check (`frame_check.ok`)**: `/scan.header.frame_id` and `/fastlio2/lio_odom.child_frame_id` both match `--expected-base-frame` (default `base_footprint`).
4. **2D/3D alignment gate (`calibration.accepted`)**: Global and all configured `regions.yaml` polygons satisfy `wall_rmse_m <= 0.10`, `wall_p95_m <= 0.15`, `overlap_ratio >= 0.55`, and `candidate_score_gap >= 0.001` (not ambiguous).
5. **Artifact integrity (`artifact_integrity.ok`)**: All 14 artifacts listed in `manifest.yaml` exist on disk.

Exit codes of `scripts/save_mapping_session.py`:
- `0`: Saved and `consistency_ok=true`.
- `1`: One or more runtime/processing errors occurred.
- `2`: Invalid CLI arguments (e.g., invalid `<map_name>`).
- `3`: Map files and manifest were written, but `consistency_ok=false` (Travel will refuse to load the bundle).

> [!IMPORTANT]
> [`system_travel.launch.py`](../src/bringup/launch/system_travel.launch.py) (`_resolve_map_bundle`) refuses to launch if `schema_version != 1`, `consistency_ok` is false, `calibration.accepted` is false, any required artifact is missing, or any artifact path escapes the bundle root.

### Offline Recalibration

If you edit `regions.yaml`, swap in a cleaned `navigation/map.pgm`, or want to recompute 2D/3D alignment without re-running ROS mapping:

```bash
scripts/save_mapping_session.sh <map_name> --recalibrate-only
```

This preserves `created_at`, `save_outputs`, `stationary_check`, `patch_pose_integrity`, and `frame_check`, regenerates `calibration/*` and `scan_context.yaml` region labels, and atomically replaces `manifest.yaml`.

---

## 5. Syncing Maps with Hugging Face (`frogcar/slam-data`)

The Hugging Face dataset `frogcar/slam-data` mirrors `<runtime_root>/maps/indoor/` 1-to-1:

```text
frogcar/slam-data (dataset repo root)
└── <map_name>/
    ├── manifest.yaml
    ├── destinations.yaml
    ├── regions.yaml
    ├── navigation/...
    ├── localization/...
    └── calibration/...
```

Use [`scripts/upload_slam_maps.py`](../scripts/upload_slam_maps.py) via the `Makefile` shortcuts:

```bash
# Check Hugging Face login status and which local maps are new / modified / up-to-date
make maps-status

# Upload all new or modified map bundles (tracks uploaded fingerprints in runtime-data/maps/.hf_upload_state.json)
make maps-push

# Upload a single map bundle with a custom commit message
make maps-push MAP=<map_name> MSG="Add floor 4 survey map"

# Preview commands without uploading
make maps-push DRY_RUN=1

# Force a single-commit full-directory upload (`hf upload frogcar/slam-data . --repo-type=dataset`)
make maps-push ALL=1 FORCE=1

# Download maps from frogcar/slam-data into runtime-data/maps/indoor/
make maps-pull

# Delete an unwanted local map bundle (pass REMOTE=1 to also remove it from frogcar/slam-data)
make maps-delete MAP=<map_name>
make maps-delete MAP=<map_name> REMOTE=1

# Rename a map bundle and keep manifest.yaml, destinations.yaml, and regions.yaml in sync (pass REMOTE=1 to sync to Hugging Face)
make maps-rename OLD=<old_name> NEW=<new_name>
make maps-rename OLD=<old_name> NEW=<new_name> REMOTE=1
```

See [commands.md#huggingface](commands.md#huggingface) for first-time `hf auth login` setup and all `make maps-*` flags.
