#!/usr/bin/env python3
"""Offline 3D point cloud (.e57 / .pcd) to ROS 2 GridMap rosbag2 converter.

Converts a raw 3D terrain scan into a rosbag2 containing a single
`grid_map_msgs/msg/GridMap` message with elevation and traversability layers
compatible with `topographic_planner_node` (and C++
`grid_map_ros::GridMapRosConverter::loadFromBag`).

Usage:
    python tools/process_map.py <input.{e57,pcd}> <output_bag_dir> \
        [--config tools/process_map_params.yaml] [--overwrite]
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
from pathlib import Path
import shutil
import sys
import time
from typing import Any, Literal, cast

from geometry_msgs.msg import Point, Pose, Quaternion
from grid_map_msgs.msg import GridMap, GridMapInfo
import numpy as np
from numpy.typing import NDArray
import open3d as o3d
import pye57
from rclpy.serialization import serialize_message
import rosbag2_py
from scipy import ndimage
from std_msgs.msg import Float32MultiArray, Header, MultiArrayDimension
import yaml

# Nav2 nav2_costmap_2d cost_values.hpp conventions
COST_FREE: float = 0.0
COST_MAX_NON_LETHAL: float = 252.0
COST_INSCRIBED: float = 253.0
COST_LETHAL: float = 254.0

MIN_ALLOWED_CELL_POINTS: int = 4
# Numerical rank thresholds for the 2x2 XY scatter matrix Moore-Penrose
# pseudoinverse during per-cell OLS plane fitting (drops near-zero eigenvalues
# for collinear scan lines or degenerate identical-XY points).
EIGVAL_REL_TOL: float = 1e-10
EIGVAL_ABS_FLOOR: float = 1e-12
SUMMARY_WIDTH: int = 78

NormalizeZMode = Literal["none", "min", "mean", "median"]
NormalizeXYMode = Literal["none", "center", "min"]
RoughnessMetric = Literal["percentile", "rms", "max"]
StorageId = Literal["sqlite3", "mcap"]

Float64Array = NDArray[np.float64]
Float32Array = NDArray[np.float32]
BoolArray = NDArray[np.bool_]

DEFAULT_CONFIG_PATH: Path = Path(__file__).resolve().parent / "process_map_params.yaml"


@dataclass(frozen=True)
class InputConfig:
    merge_e57_scans: bool = True


@dataclass(frozen=True)
class OutlierFilterConfig:
    enabled: bool = True
    nb_neighbors: int = 12
    std_ratio: float = 2.0


@dataclass(frozen=True)
class OriginConfig:
    normalize_z: NormalizeZMode = "min"
    normalize_xy: NormalizeXYMode = "none"
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class GridConfig:
    resolution: float = 0.1
    min_points: int = 5


@dataclass(frozen=True)
class RoughnessConfig:
    metric: RoughnessMetric = "percentile"
    percentile: float = 95.0
    lethal_threshold: float = 0.10


@dataclass(frozen=True)
class InflationConfig:
    enabled: bool = True
    inscribed_radius: float = 0.40
    inflation_radius: float = 1.00
    cost_scaling_factor: float = 5.0
    inflate_unknown: bool = False


@dataclass(frozen=True)
class RosConfig:
    frame_id: str = "map"
    topic: str = "/grid_map"
    elevation_layer_name: str = "elevation"
    traversability_layer_name: str = "traversability"
    storage_id: StorageId = "sqlite3"


@dataclass(frozen=True)
class ProcessorConfig:
    input: InputConfig = field(default_factory=InputConfig)
    outlier_filter: OutlierFilterConfig = field(default_factory=OutlierFilterConfig)
    origin: OriginConfig = field(default_factory=OriginConfig)
    grid: GridConfig = field(default_factory=GridConfig)
    roughness: RoughnessConfig = field(default_factory=RoughnessConfig)
    inflation: InflationConfig = field(default_factory=InflationConfig)
    ros: RosConfig = field(default_factory=RosConfig)


@dataclass(frozen=True)
class GridResult:
    elevation: Float32Array
    traversability: Float32Array
    roughness: Float32Array
    resolution: float
    center_x: float
    center_y: float
    length_x: float
    length_y: float


@dataclass(frozen=True)
class ProcessingStats:
    raw_point_count: int
    filtered_point_count: int
    applied_offset_xyz: tuple[float, float, float]
    rows: int
    cols: int
    total_cells: int
    valid_cells: int
    nan_cells: int
    lethal_cells: int
    inscribed_cells: int
    min_elevation: float | None
    max_elevation: float | None
    mean_elevation: float | None
    max_roughness: float | None
    median_roughness: float | None
    elapsed_sec: float


def load_config(config_path: Path) -> ProcessorConfig:
    """Loads and validates the pre-processor YAML configuration."""
    if not config_path.is_file():
        raise FileNotFoundError(f"Config file not found: {config_path}")

    with config_path.open("r", encoding="utf-8") as fh:
        raw: dict[str, Any] = yaml.safe_load(fh) or {}

    if not isinstance(raw, dict):
        raise ValueError(f"Config root must be a YAML mapping: {config_path}")

    inp_raw = raw.get("input", {})
    sor_raw = raw.get("outlier_filter", {})
    orig_raw = raw.get("origin", {})
    grid_raw = raw.get("grid", {})
    rough_raw = raw.get("roughness", {})
    infl_raw = raw.get("inflation", {})
    ros_raw = raw.get("ros", {})

    offset_list = orig_raw.get("offset", [0.0, 0.0, 0.0])
    if not isinstance(offset_list, list) or len(offset_list) != 3:
        raise ValueError("origin.offset must be a list of 3 floats [dx, dy, dz]")
    offset = (float(offset_list[0]), float(offset_list[1]), float(offset_list[2]))

    config = ProcessorConfig(
        input=InputConfig(
            merge_e57_scans=bool(inp_raw.get("merge_e57_scans", True)),
        ),
        outlier_filter=OutlierFilterConfig(
            enabled=bool(sor_raw.get("enabled", True)),
            nb_neighbors=int(sor_raw.get("nb_neighbors", 12)),
            std_ratio=float(sor_raw.get("std_ratio", 2.0)),
        ),
        origin=OriginConfig(
            normalize_z=orig_raw.get("normalize_z", "min"),
            normalize_xy=orig_raw.get("normalize_xy", "none"),
            offset=offset,
        ),
        grid=GridConfig(
            resolution=float(grid_raw.get("resolution", 0.1)),
            min_points=int(grid_raw.get("min_points", 5)),
        ),
        roughness=RoughnessConfig(
            metric=rough_raw.get("metric", "percentile"),
            percentile=float(rough_raw.get("percentile", 95.0)),
            lethal_threshold=float(rough_raw.get("lethal_threshold", 0.10)),
        ),
        inflation=InflationConfig(
            enabled=bool(infl_raw.get("enabled", True)),
            inscribed_radius=float(infl_raw.get("inscribed_radius", 0.40)),
            inflation_radius=float(infl_raw.get("inflation_radius", 1.00)),
            cost_scaling_factor=float(infl_raw.get("cost_scaling_factor", 5.0)),
            inflate_unknown=bool(infl_raw.get("inflate_unknown", False)),
        ),
        ros=RosConfig(
            frame_id=str(ros_raw.get("frame_id", "map")),
            topic=str(ros_raw.get("topic", "/grid_map")),
            elevation_layer_name=str(
                ros_raw.get("elevation_layer_name", "elevation")
            ),
            traversability_layer_name=str(
                ros_raw.get("traversability_layer_name", "traversability")
            ),
            storage_id=ros_raw.get("storage_id", "sqlite3"),
        ),
    )

    validate_config(config)
    return config


def validate_config(config: ProcessorConfig) -> None:
    """Validates semantic bounds on all ProcessorConfig fields."""
    if config.outlier_filter.nb_neighbors < 1:
        raise ValueError("outlier_filter.nb_neighbors must be >= 1")
    if config.outlier_filter.std_ratio <= 0.0:
        raise ValueError("outlier_filter.std_ratio must be > 0")

    if config.origin.normalize_z not in ("none", "min", "mean", "median"):
        raise ValueError(
            f"Invalid origin.normalize_z: {config.origin.normalize_z!r}"
        )
    if config.origin.normalize_xy not in ("none", "center", "min"):
        raise ValueError(
            f"Invalid origin.normalize_xy: {config.origin.normalize_xy!r}"
        )

    if config.grid.resolution <= 0.0:
        raise ValueError("grid.resolution must be > 0")
    if config.grid.min_points < MIN_ALLOWED_CELL_POINTS:
        raise ValueError(
            f"grid.min_points must be >= {MIN_ALLOWED_CELL_POINTS} "
            "(3 points always fit an exact plane with 0 residual)"
        )

    if config.roughness.metric not in ("percentile", "rms", "max"):
        raise ValueError(
            f"Invalid roughness.metric: {config.roughness.metric!r}"
        )
    if not (0.0 < config.roughness.percentile <= 100.0):
        raise ValueError("roughness.percentile must be in (0, 100]")
    if config.roughness.lethal_threshold <= 0.0:
        raise ValueError("roughness.lethal_threshold must be > 0")

    if config.inflation.inscribed_radius < 0.0:
        raise ValueError("inflation.inscribed_radius must be >= 0")
    if config.inflation.inflation_radius < config.inflation.inscribed_radius:
        raise ValueError(
            "inflation.inflation_radius must be >= inflation.inscribed_radius"
        )
    if config.inflation.cost_scaling_factor < 0.0:
        raise ValueError("inflation.cost_scaling_factor must be >= 0")

    if not config.ros.frame_id:
        raise ValueError("ros.frame_id must be non-empty")
    if not config.ros.topic:
        raise ValueError("ros.topic must be non-empty")
    if not config.ros.elevation_layer_name or not config.ros.traversability_layer_name:
        raise ValueError("ros layer names must be non-empty")
    if config.ros.elevation_layer_name == config.ros.traversability_layer_name:
        raise ValueError("elevation and traversability layer names must differ")
    if config.ros.storage_id not in ("sqlite3", "mcap"):
        raise ValueError(f"Invalid ros.storage_id: {config.ros.storage_id!r}")


def load_point_cloud(input_path: Path, config: InputConfig) -> Float64Array:
    """Loads a 3D point cloud from a .e57 or .pcd file into an (N, 3) float64 array."""
    if not input_path.is_file():
        raise FileNotFoundError(f"Input point cloud not found: {input_path}")

    suffix = input_path.suffix.lower()
    if suffix == ".e57":
        points = _load_e57(input_path, merge_scans=config.merge_e57_scans)
    elif suffix == ".pcd":
        points = _load_pcd(input_path)
    else:
        raise ValueError(
            f"Unsupported point cloud format {suffix!r}; expected '.e57' or '.pcd'"
        )

    finite_mask: BoolArray = np.all(np.isfinite(points), axis=1)
    points = points[finite_mask]
    if points.shape[0] == 0:
        raise ValueError(f"Point cloud contains no finite points: {input_path}")

    return points


def _load_e57(path: Path, merge_scans: bool) -> Float64Array:
    """Reads Cartesian XYZ points from an .e57 file using pye57."""
    e57 = pye57.E57(str(path))
    scan_count: int = int(e57.scan_count)
    if scan_count < 1:
        raise ValueError(f"E57 file contains no scans: {path}")

    scan_indices = range(scan_count) if merge_scans else range(1)
    chunks: list[Float64Array] = []
    for idx in scan_indices:
        data = e57.read_scan(
            idx,
            intensity=False,
            colors=False,
            transform=merge_scans,
            ignore_missing_fields=True,
        )
        if not all(k in data for k in ("cartesianX", "cartesianY", "cartesianZ")):
            raise ValueError(
                f"E57 scan {idx} in {path} is missing Cartesian XYZ fields"
            )
        chunk = np.column_stack(
            (data["cartesianX"], data["cartesianY"], data["cartesianZ"])
        ).astype(np.float64, copy=False)
        chunks.append(chunk)

    return chunks[0] if len(chunks) == 1 else np.vstack(chunks)


def _load_pcd(path: Path) -> Float64Array:
    """Reads XYZ points from a .pcd file using Open3D."""
    cloud = o3d.io.read_point_cloud(path)
    points: Float64Array = np.asarray(cloud.points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        return np.empty((0, 3), dtype=np.float64)
    return points


def apply_outlier_filter(
    points: Float64Array, config: OutlierFilterConfig
) -> Float64Array:
    """Applies Open3D statistical outlier removal when enabled."""
    if not config.enabled:
        return points

    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    _, inlier_indices = cloud.remove_statistical_outlier(
        nb_neighbors=config.nb_neighbors,
        std_ratio=config.std_ratio,
    )
    filtered: Float64Array = points[np.asarray(inlier_indices, dtype=np.int64)]
    if filtered.shape[0] == 0:
        raise ValueError("All points were removed by the statistical outlier filter")
    return filtered


def normalize_points(
    points: Float64Array, config: OriginConfig
) -> tuple[Float64Array, tuple[float, float, float]]:
    """Applies configured XY/Z normalization and manual offset.

    Returns (shifted_points, applied_offset_xyz) where
    shifted_points = points + applied_offset_xyz.
    """
    dx = 0.0
    dy = 0.0
    dz = 0.0

    if config.normalize_xy == "center":
        dx = -0.5 * (float(points[:, 0].min()) + float(points[:, 0].max()))
        dy = -0.5 * (float(points[:, 1].min()) + float(points[:, 1].max()))
    elif config.normalize_xy == "min":
        dx = -float(points[:, 0].min())
        dy = -float(points[:, 1].min())

    if config.normalize_z == "min":
        dz = -float(points[:, 2].min())
    elif config.normalize_z == "mean":
        dz = -float(points[:, 2].mean())
    elif config.normalize_z == "median":
        dz = -float(np.median(points[:, 2]))

    dx += config.offset[0]
    dy += config.offset[1]
    dz += config.offset[2]

    shift = np.array([dx, dy, dz], dtype=np.float64)
    shifted = points + shift if (dx != 0.0 or dy != 0.0 or dz != 0.0) else points
    return shifted, (dx, dy, dz)


def _aggregate_residuals(
    residuals: Float64Array,
    starts: NDArray[np.int64],
    counts: NDArray[np.int64],
    config: RoughnessConfig,
) -> Float64Array:
    """Aggregates per-point plane-fit residuals into a single roughness per cell."""
    if config.metric == "rms":
        return np.sqrt(np.add.reduceat(residuals * residuals, starts) / counts)

    if config.metric == "max":
        return np.maximum.reduceat(residuals, starts)

    # Linearly interpolated percentile matching numpy.percentile(..., method="linear")
    q_frac = config.percentile / 100.0
    num_cells = len(counts)
    out = np.empty(num_cells, dtype=np.float64)
    for k in range(num_cells):
        s = int(starts[k])
        n = int(counts[k])
        cell_res = np.sort(residuals[s : s + n])
        pos = q_frac * (n - 1)
        lo = int(pos)
        hi = lo + 1 if lo + 1 < n else lo
        frac = pos - lo
        out[k] = cell_res[lo] + frac * (cell_res[hi] - cell_res[lo])
    return out


def rasterize_terrain(
    points: Float64Array,
    grid_cfg: GridConfig,
    rough_cfg: RoughnessConfig,
) -> tuple[Float32Array, Float32Array, float, float, float, float]:
    """Bins 3D points onto a grid_map-aligned 2D grid and computes elevation & roughness.

    Grid indexing matches grid_map_core:
      - Row index r in [0, rows - 1] decreases along +X (r=0 is highest X).
      - Col index c in [0, cols - 1] decreases along +Y (c=0 is highest Y).
    """
    res = grid_cfg.resolution
    min_x = float(points[:, 0].min())
    max_x = float(points[:, 0].max())
    min_y = float(points[:, 1].min())
    max_y = float(points[:, 1].max())

    rows = int(np.floor((max_x - min_x) / res)) + 1
    cols = int(np.floor((max_y - min_y) / res)) + 1
    length_x = rows * res
    length_y = cols * res
    center_x = 0.5 * (min_x + max_x)
    center_y = 0.5 * (min_y + max_y)

    x_top = center_x + 0.5 * length_x
    y_top = center_y + 0.5 * length_y

    r_idx = np.clip(np.floor((x_top - points[:, 0]) / res).astype(np.int64), 0, rows - 1)
    c_idx = np.clip(np.floor((y_top - points[:, 1]) / res).astype(np.int64), 0, cols - 1)
    cell_ids = r_idx * cols + c_idx

    order = np.argsort(cell_ids, kind="mergesort")
    sorted_ids = cell_ids[order]
    sorted_pts = points[order]

    unique_ids, _, counts = np.unique(
        sorted_ids, return_index=True, return_counts=True
    )
    valid_mask: BoolArray = counts >= grid_cfg.min_points

    elev_grid: Float32Array = np.full((rows, cols), np.nan, dtype=np.float32)
    rough_grid: Float32Array = np.full((rows, cols), np.nan, dtype=np.float32)

    if not np.any(valid_mask):
        return elev_grid, rough_grid, center_x, center_y, length_x, length_y

    valid_ids = unique_ids[valid_mask]
    valid_counts = counts[valid_mask]
    pt_valid = np.repeat(valid_mask, counts)
    valid_pts = sorted_pts[pt_valid]

    valid_starts = np.empty(len(valid_counts), dtype=np.int64)
    valid_starts[0] = 0
    if len(valid_counts) > 1:
        valid_starts[1:] = np.cumsum(valid_counts[:-1])

    # Per-cell mean XYZ (elevation = mean Z)
    sums = np.add.reduceat(valid_pts, valid_starts, axis=0)
    means = sums / valid_counts[:, None]
    centered = valid_pts - np.repeat(means, valid_counts, axis=0)

    # Fit a local 2.5D plane z = a*(x - mx) + b*(y - my) + mz per cell via OLS
    # using the Moore-Penrose pseudoinverse of each cell's 2x2 XY scatter matrix.
    # Unlike unconstrained 3D PCA, OLS cannot tip the plane vertical inside a
    # narrow cell to hide tall outcroppings, while still giving exact 0 residual
    # on any smooth tilted plane (and cleanly handling collinear scan lines).
    dx = centered[:, 0]
    dy = centered[:, 1]
    dz = centered[:, 2]

    sxx = np.add.reduceat(dx * dx, valid_starts)
    sxy = np.add.reduceat(dx * dy, valid_starts)
    syy = np.add.reduceat(dy * dy, valid_starts)
    sxz = np.add.reduceat(dx * dz, valid_starts)
    syz = np.add.reduceat(dy * dz, valid_starts)

    num_valid = len(valid_counts)
    xy_scatter = np.empty((num_valid, 2, 2), dtype=np.float64)
    xy_scatter[:, 0, 0] = sxx
    xy_scatter[:, 0, 1] = sxy
    xy_scatter[:, 1, 0] = sxy
    xy_scatter[:, 1, 1] = syy

    rhs = np.column_stack((sxz, syz))  # (K, 2)
    evals, evecs = np.linalg.eigh(xy_scatter)  # evals ascending: (K, 2), evecs: (K, 2, 2)
    tol = EIGVAL_REL_TOL * np.maximum(evals[:, 1:2], EIGVAL_ABS_FLOOR)
    inv_evals = np.where(evals > tol, 1.0 / np.where(evals > tol, evals, 1.0), 0.0)
    proj = np.einsum("kji,kj->ki", evecs, rhs)  # V^T @ rhs
    slopes = np.einsum("kij,kj->ki", evecs, inv_evals * proj)  # (K, 2): [a, b]

    pt_slopes = np.repeat(slopes, valid_counts, axis=0)
    residuals = np.abs(dz - pt_slopes[:, 0] * dx - pt_slopes[:, 1] * dy)
    roughness_vals = _aggregate_residuals(residuals, valid_starts, valid_counts, rough_cfg)

    valid_r = valid_ids // cols
    valid_c = valid_ids % cols
    elev_grid[valid_r, valid_c] = means[:, 2].astype(np.float32)
    rough_grid[valid_r, valid_c] = roughness_vals.astype(np.float32)

    return elev_grid, rough_grid, center_x, center_y, length_x, length_y


def compute_traversability(
    rough_grid: Float32Array,
    resolution: float,
    rough_cfg: RoughnessConfig,
    infl_cfg: InflationConfig,
) -> Float32Array:
    """Maps raw roughness (meters) to Nav2 traversability costs [0..254] with inflation."""
    valid_mask: BoolArray = np.isfinite(rough_grid)
    lethal_mask: BoolArray = valid_mask & (rough_grid >= rough_cfg.lethal_threshold)

    trav_grid: Float32Array = np.full(rough_grid.shape, np.nan, dtype=np.float32)

    # Scale passable roughness linearly: [0, lethal_threshold) -> [0, 252]
    passable_mask = valid_mask & (~lethal_mask)
    if np.any(passable_mask):
        scaled = (
            rough_grid[passable_mask] / rough_cfg.lethal_threshold
        ) * COST_MAX_NON_LETHAL
        trav_grid[passable_mask] = np.clip(
            scaled, COST_FREE, COST_MAX_NON_LETHAL
        ).astype(np.float32)

    trav_grid[lethal_mask] = np.float32(COST_LETHAL)

    if infl_cfg.enabled:
        source_mask = lethal_mask | (~valid_mask) if infl_cfg.inflate_unknown else lethal_mask
        if np.any(source_mask):
            dist_cells = cast(
                Float64Array,
                ndimage.distance_transform_edt(
                    ~source_mask, return_distances=True, return_indices=False
                ),
            )
            dist_m: Float64Array = dist_cells * resolution

            # Zone 1: Inscribed ring (within robot footprint radius) -> 253
            inscribed_mask = (
                passable_mask & (dist_m <= infl_cfg.inscribed_radius)
            )
            trav_grid[inscribed_mask] = np.float32(COST_INSCRIBED)

            # Zone 2: Soft exponential decay outside inscribed ring -> [1..252]
            decay_mask = (
                passable_mask
                & (dist_m > infl_cfg.inscribed_radius)
                & (dist_m <= infl_cfg.inflation_radius)
            )
            if np.any(decay_mask):
                decay_costs = COST_MAX_NON_LETHAL * np.exp(
                    -infl_cfg.cost_scaling_factor
                    * (dist_m[decay_mask] - infl_cfg.inscribed_radius)
                )
                trav_grid[decay_mask] = np.maximum(
                    trav_grid[decay_mask],
                    np.clip(decay_costs, COST_FREE, COST_MAX_NON_LETHAL).astype(
                        np.float32
                    ),
                )

    return trav_grid


def _matrix_to_multiarray(matrix: Float32Array) -> Float32MultiArray:
    """Packs a (rows, cols) float32 array into a column-major Float32MultiArray.

    Matches grid_map_ros::matrixEigenCopyToMultiArrayMessage for Eigen::MatrixXf.
    """
    rows, cols = matrix.shape
    msg = Float32MultiArray()
    msg.layout.dim = [
        MultiArrayDimension(label="column_index", size=cols, stride=rows * cols),
        MultiArrayDimension(label="row_index", size=rows, stride=rows),
    ]
    msg.layout.data_offset = 0
    # Flatten in column-major (Fortran) order to match Eigen::MatrixXf storage
    msg.data = np.ascontiguousarray(matrix.T, dtype=np.float32).ravel().tolist()
    return msg


def build_grid_map_message(
    grid: GridResult, ros_cfg: RosConfig, stamp_ns: int
) -> GridMap:
    """Constructs a grid_map_msgs/msg/GridMap message from rasterized layers."""
    msg = GridMap()
    msg.header = Header()
    msg.header.stamp.sec = int(stamp_ns // 1_000_000_000)
    msg.header.stamp.nanosec = int(stamp_ns % 1_000_000_000)
    msg.header.frame_id = ros_cfg.frame_id

    msg.info = GridMapInfo()
    msg.info.resolution = float(grid.resolution)
    msg.info.length_x = float(grid.length_x)
    msg.info.length_y = float(grid.length_y)
    msg.info.pose = Pose(
        position=Point(x=float(grid.center_x), y=float(grid.center_y), z=0.0),
        orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
    )

    layer_names = [ros_cfg.elevation_layer_name, ros_cfg.traversability_layer_name]
    msg.layers = layer_names
    # Required by Pathfinder's 1-arg map_->isValid(index) check
    msg.basic_layers = layer_names
    msg.data = [
        _matrix_to_multiarray(grid.elevation),
        _matrix_to_multiarray(grid.traversability),
    ]
    msg.outer_start_index = 0
    msg.inner_start_index = 0
    return msg


def write_rosbag(
    msg: GridMap,
    output_dir: Path,
    ros_cfg: RosConfig,
    stamp_ns: int,
    overwrite: bool,
) -> None:
    """Writes a single GridMap message to a rosbag2 directory."""
    if output_dir.exists():
        if not overwrite:
            raise FileExistsError(
                f"Output path already exists: {output_dir} "
                "(pass --overwrite to replace it)"
            )
        if output_dir.is_dir():
            shutil.rmtree(output_dir)
        else:
            output_dir.unlink()

    output_dir.parent.mkdir(parents=True, exist_ok=True)

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(
            uri=str(output_dir),
            storage_id=ros_cfg.storage_id,
        ),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0,
            name=ros_cfg.topic,
            type="grid_map_msgs/msg/GridMap",
            serialization_format="cdr",
        )
    )
    # rosbag2_py's pybind11 stub types the serialized CDR payload as str,
    # though it accepts bytes at runtime.
    writer.write(
        ros_cfg.topic,
        serialize_message(msg),  # pyright: ignore[reportArgumentType]
        stamp_ns,
    )
    del writer


def write_processing_info(
    output_dir: Path,
    input_path: Path,
    grid: GridResult,
    stats: ProcessingStats,
    config: ProcessorConfig,
) -> Path:
    """Writes a sidecar YAML with applied origin shift, stats, and config snapshot."""
    dx, dy, dz = stats.applied_offset_xyz
    inv_offset = [0.0 if v == 0.0 else -v for v in (dx, dy, dz)]
    config_dict = asdict(config)
    config_dict["origin"]["offset"] = list(config.origin.offset)

    info: dict[str, Any] = {
        "source_file": str(input_path.resolve()),
        "origin_transform": {
            "description": (
                "p_map = p_raw + applied_offset_xyz; "
                "use inverse_offset_xyz as translation for world->map static TF."
            ),
            "applied_offset_xyz": [dx, dy, dz],
            "inverse_offset_xyz": inv_offset,
        },
        "grid_geometry": {
            "resolution": grid.resolution,
            "rows": stats.rows,
            "cols": stats.cols,
            "length_x": grid.length_x,
            "length_y": grid.length_y,
            "center_xy": [grid.center_x, grid.center_y],
        },
        "stats": {
            "raw_point_count": stats.raw_point_count,
            "filtered_point_count": stats.filtered_point_count,
            "total_cells": stats.total_cells,
            "valid_cells": stats.valid_cells,
            "nan_cells": stats.nan_cells,
            "lethal_cells": stats.lethal_cells,
            "inscribed_cells": stats.inscribed_cells,
            "min_elevation": stats.min_elevation,
            "max_elevation": stats.max_elevation,
            "mean_elevation": stats.mean_elevation,
            "max_roughness": stats.max_roughness,
            "median_roughness": stats.median_roughness,
            "elapsed_sec": round(stats.elapsed_sec, 3),
        },
        "config": config_dict,
    }

    info_path = output_dir / "processing_info.yaml"
    with info_path.open("w", encoding="utf-8") as fh:
        yaml.safe_dump(info, fh, sort_keys=False)
    return info_path


def compute_stats(
    raw_point_count: int,
    filtered_point_count: int,
    applied_offset_xyz: tuple[float, float, float],
    grid: GridResult,
    elapsed_sec: float,
) -> ProcessingStats:
    """Computes summary statistics over the generated GridMap layers."""
    rows, cols = grid.elevation.shape
    total_cells = rows * cols
    valid_mask = np.isfinite(grid.elevation)
    valid_cells = int(np.count_nonzero(valid_mask))
    nan_cells = total_cells - valid_cells

    lethal_cells = int(
        np.count_nonzero(valid_mask & (grid.traversability >= COST_LETHAL))
    )
    inscribed_cells = int(
        np.count_nonzero(
            valid_mask
            & (grid.traversability >= COST_INSCRIBED)
            & (grid.traversability < COST_LETHAL)
        )
    )

    if valid_cells > 0:
        valid_elev = grid.elevation[valid_mask]
        valid_rough = grid.roughness[valid_mask]
        min_elev: float | None = float(valid_elev.min())
        max_elev: float | None = float(valid_elev.max())
        mean_elev: float | None = float(valid_elev.mean())
        max_rough: float | None = float(valid_rough.max())
        med_rough: float | None = float(np.median(valid_rough))
    else:
        min_elev = max_elev = mean_elev = max_rough = med_rough = None

    return ProcessingStats(
        raw_point_count=raw_point_count,
        filtered_point_count=filtered_point_count,
        applied_offset_xyz=applied_offset_xyz,
        rows=rows,
        cols=cols,
        total_cells=total_cells,
        valid_cells=valid_cells,
        nan_cells=nan_cells,
        lethal_cells=lethal_cells,
        inscribed_cells=inscribed_cells,
        min_elevation=min_elev,
        max_elevation=max_elev,
        mean_elevation=mean_elev,
        max_roughness=max_rough,
        median_roughness=med_rough,
        elapsed_sec=elapsed_sec,
    )


def print_summary(
    input_path: Path,
    output_dir: Path,
    info_path: Path,
    grid: GridResult,
    stats: ProcessingStats,
    config: ProcessorConfig,
) -> None:
    """Prints a human-readable summary of the conversion."""
    dx, dy, dz = stats.applied_offset_xyz
    valid_pct = 100.0 * stats.valid_cells / stats.total_cells if stats.total_cells else 0.0
    nan_pct = 100.0 * stats.nan_cells / stats.total_cells if stats.total_cells else 0.0
    lethal_pct = 100.0 * stats.lethal_cells / stats.valid_cells if stats.valid_cells else 0.0
    inscribed_pct = (
        100.0 * stats.inscribed_cells / stats.valid_cells if stats.valid_cells else 0.0
    )

    print("\n" + "=" * SUMMARY_WIDTH)
    print("TOPOGRAPHIC GRIDMAP PROCESSING SUMMARY".center(SUMMARY_WIDTH))
    print("=" * SUMMARY_WIDTH)
    print(f"Input Cloud         : {input_path}")
    print(f"Output Bag          : {output_dir} ({config.ros.storage_id})")
    print(f"Processing Info     : {info_path}")
    print(f"ROS Topic / Frame   : {config.ros.topic} [{config.ros.frame_id}]")
    print(
        f"Layers              : {config.ros.elevation_layer_name}, "
        f"{config.ros.traversability_layer_name}"
    )
    print("-" * SUMMARY_WIDTH)
    print(f"Raw Points          : {stats.raw_point_count:,}")
    print(f"After Outlier Filt. : {stats.filtered_point_count:,}")
    print(f"Applied Offset XYZ  : ({dx:+.4f}, {dy:+.4f}, {dz:+.4f}) m")
    print("-" * SUMMARY_WIDTH)
    print(
        f"Grid Size           : {stats.rows} x {stats.cols} "
        f"({grid.length_x:.2f} m x {grid.length_y:.2f} m @ {grid.resolution:.3f} m/cell)"
    )
    print(f"Grid Center XY      : ({grid.center_x:.3f}, {grid.center_y:.3f}) m")
    print(f"Valid Cells         : {stats.valid_cells:,} / {stats.total_cells:,} ({valid_pct:.1f}%)")
    print(f"Empty / NaN Cells   : {stats.nan_cells:,} ({nan_pct:.1f}%)")
    print(f"Lethal Cells (254)  : {stats.lethal_cells:,} ({lethal_pct:.1f}% of valid)")
    print(f"Inscribed (253)     : {stats.inscribed_cells:,} ({inscribed_pct:.1f}% of valid)")
    print("-" * SUMMARY_WIDTH)
    if stats.min_elevation is not None:
        print(
            f"Elevation Range     : [{stats.min_elevation:.3f}, {stats.max_elevation:.3f}] m "
            f"(mean {stats.mean_elevation:.3f} m)"
        )
        print(
            f"Roughness ({config.roughness.metric:<10}): "
            f"median {stats.median_roughness:.4f} m, max {stats.max_roughness:.4f} m "
            f"(lethal >= {config.roughness.lethal_threshold:.4f} m)"
        )
    else:
        print("Elevation / Roughness: no valid cells")
    print(f"Elapsed Time        : {stats.elapsed_sec:.2f} s")
    print("=" * SUMMARY_WIDTH + "\n")


def process_map(
    input_path: Path,
    output_dir: Path,
    config: ProcessorConfig,
    overwrite: bool = False,
) -> tuple[GridResult, ProcessingStats, Path]:
    """Executes the full point-cloud-to-GridMap rosbag2 conversion pipeline."""
    t0 = time.perf_counter()

    # Fail fast before heavy point-cloud work if output already exists
    if output_dir.exists() and not overwrite:
        raise FileExistsError(
            f"Output path already exists: {output_dir} "
            "(pass --overwrite to replace it)"
        )

    raw_points = load_point_cloud(input_path, config.input)
    filtered_points = apply_outlier_filter(raw_points, config.outlier_filter)
    norm_points, applied_offset = normalize_points(filtered_points, config.origin)

    elev_grid, rough_grid, cx, cy, lx, ly = rasterize_terrain(
        norm_points, config.grid, config.roughness
    )
    trav_grid = compute_traversability(
        rough_grid, config.grid.resolution, config.roughness, config.inflation
    )

    grid = GridResult(
        elevation=elev_grid,
        traversability=trav_grid,
        roughness=rough_grid,
        resolution=config.grid.resolution,
        center_x=cx,
        center_y=cy,
        length_x=lx,
        length_y=ly,
    )

    stamp_ns = time.time_ns()
    msg = build_grid_map_message(grid, config.ros, stamp_ns)
    write_rosbag(msg, output_dir, config.ros, stamp_ns, overwrite=overwrite)

    elapsed_sec = time.perf_counter() - t0
    stats = compute_stats(
        raw_point_count=raw_points.shape[0],
        filtered_point_count=filtered_points.shape[0],
        applied_offset_xyz=applied_offset,
        grid=grid,
        elapsed_sec=elapsed_sec,
    )
    info_path = write_processing_info(output_dir, input_path, grid, stats, config)
    return grid, stats, info_path


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parses CLI arguments."""
    parser = argparse.ArgumentParser(
        description=(
            "Convert a 3D terrain point cloud (.e57 or .pcd) into a ROS 2 bag "
            "containing a grid_map_msgs/msg/GridMap for topographic_planner."
        )
    )
    parser.add_argument(
        "input",
        type=Path,
        help="Path to source point cloud (.e57 or .pcd).",
    )
    parser.add_argument(
        "output",
        type=Path,
        help="Destination path for the output rosbag2 directory.",
    )
    parser.add_argument(
        "-c",
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to processor YAML config (default: {DEFAULT_CONFIG_PATH}).",
    )
    parser.add_argument(
        "-f",
        "--overwrite",
        action="store_true",
        help="Overwrite the destination bag directory if it already exists.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        config = load_config(args.config)
        grid, stats, info_path = process_map(
            input_path=args.input,
            output_dir=args.output,
            config=config,
            overwrite=args.overwrite,
        )
        print_summary(args.input, args.output, info_path, grid, stats, config)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
