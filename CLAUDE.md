# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

SD-SGM (ICRA 2026, "Reliable LiDAR Loop Detection through Structural Descriptors and Semantic Graph Matching";
the GitHub page also calls it SAGE, "Coupling Structural Descriptors with a Novel Semantic Graph Matching Approach").
A handcrafted, CPU-only C++17 LiDAR loop-closure detector. It extends SGLC (same codebase layout, namespace
`SDSGM`, CMake project still called `SGLC`). Inputs are raw KITTI-style `.bin` scans plus **pre-computed
per-point semantic labels** (`.label`, SemanticKITTI format; the authors use SegNet4D predictions, shared on
OneDrive as `label-loop_data.zip` together with the SSC loop pairs). No network runs in this repo.

## Architecture

```
CMakeLists.txt         project SGLC, C++17, Release -O3; executables -> bin/, libsemgraph.so -> lib/
semgraph/              libsemgraph (PCL, OpenCV, yaml-cpp, Ceres >= 2.1, Sophus, fmt, bundled oneTBB + robin-map)
  SemanticGraph.*      SDSGM::SemanticGraph: load_cloud, build_graph (instance nodes car/truck/pole/trunk,
                       edge-length/size histogram embeddings), find_correspondences_withidx, outlier_pruning
                       (Max_clique), inlier_refine (SVD / ICP); loop_pairs_similarity() = the full score
  NDT.*                structural descriptor: NDT-cell scan-context-like ring/sector matrix (createNDT) and a
                       semantic ring/sector descriptor (readpc, calculate_sim) with yaw search
  SemanticCluster.*    CVC clustering of foreground classes into Bbox instances
  FastIcp / PlaneIcp   pose refinement (PlaneIcp uses ceres::EigenQuaternionManifold)
src/eval_lcd_seq.cpp   reads `config/config_kitti_graph.yaml` (path is hard-coded RELATIVE: ../config/, run from bin/),
                       iterates the pairs file "i j label", writes "score label" lines to out_file
src/eval_lcd_pair.cpp, eval_loop_poses*.cpp, eval_overlap_{apollo,ford_campus}.cpp, *_kitti360.cpp  other protocols
scripts/pr_curve.py    F1max / EP / recall@100%P from the "score label" file (hard-coded author path)
```

Score fusion (in `loop_pairs_similarity`): graph-matching inlier score, gated by the translation norm
(`distance_th`) and combined with the NDT structural descriptor yaw (`exp(-dyaw / (30 * d_ndt))`); when no
graph match exists, a down-weighted semantic descriptor similarity is returned.

## Build / run (native)

```bash
mkdir build && cd build && cmake .. && make -j3 eval_lcd_seq
# edit config/config_kitti_graph.yaml eval_seq: cloud_path / label_path / pairs_file / out_file
cd ../bin && ./eval_lcd_seq          # must be run from bin/ (../config/...)
```

Build gotchas: needs Ceres >= 2.1 (`ceres::Manifold`; Ubuntu 22.04 ships 2.0) and Eigen 3.3 semantics
(`build_graph` takes `double subinterval` and uses it as a matrix size/index, which Eigen 3.4 rejects).

## Docker (replication)

Files added for the replication (untracked): `Dockerfile`, `docker/`.

- `Dockerfile`: Ubuntu 24.04 (Ceres 2.2, PCL 1.14, Eigen 3.4, OpenCV 4.6) + Sophus 1.22.10; applies
  `docker/patch_eigen34.sh` to the image copy (int `subinterval`), builds `eval_lcd_seq`/`eval_lcd_pair`.
- `docker/fetch_labels.py OUT SEQ...`: anonymous range-request extraction of only the needed SegNet4D labels and
  SSC `neg_100` pairs from the authors' OneDrive zip (nested stored zip).
- `docker/fetch_kitti_seq.py SEQ OUT`: KITTI odometry velodyne scans of one sequence via range requests.
- `docker/run_demo.sh` (default CMD): writes a config with the eval_seq paths, runs `eval_lcd_seq`, runs the
  `docker/scan_context.py` baseline (Scan Context re-implementation) on the same pairs, prints
  `docker/eval_pr.py` metrics (F1max, EP, R@P100) and `[demo] RESULT: PASS|FAIL`. Env: `SEQS`, `MAX_PAIRS`, `SKIP_SC`.

```bash
docker build --progress=plain --build-arg JOBS=3 -t osrr/bit-tyj__sd-sgm:demo .
docker run --rm --name osrr_sdsgm -v /path/data:/data -e SEQS=07 osrr/bit-tyj__sd-sgm:demo
```
Data layout under /data: `kitti/dataset/sequences/<SEQ>/velodyne/`, `sdsgm/SegNet4D_predictions/kitti/<SEQ>/predictions/`,
`sdsgm/loop_data/loop_detection/disnatnce_based/pairs_kitti/neg_100/<SEQ>.txt` (sic "disnatnce").

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/bit-tyj__sd-sgm:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/bit-tyj__sd-sgm:demo osrr/bit-tyj__sd-sgm:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
