"""Unit and round-trip tests for tools/process_map.py."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import subprocess
import sys
from typing import Any

from grid_map_msgs.msg import GridMap
import numpy as np
from numpy.typing import NDArray
import open3d as o3d
import pye57
import pytest
from rclpy.serialization import deserialize_message
import rosbag2_py
import yaml

import process_map as pm

Float64Array = NDArray[np.float64]


def _make_tilted_plane_points(
    x_range: tuple[float, float] = (0.02, 4.98),
    y_range: tuple[float, float] = (0.02, 3.98),
    nx: int = 200,
    ny: int = 160,
    z0: float = 200.0,
    slope_x: float = 0.25,
    slope_y: float = -0.15,
) -> Float64Array:
    xs = np.linspace(x_range[0], x_range[1], nx)
    ys = np.linspace(y_range[0], y_range[1], ny)
    gx, gy = np.meshgrid(xs, ys)
    px = gx.ravel()
    py = gy.ravel()
    pz = z0 + slope_x * px + slope_y * py
    return np.column_stack((px, py, pz)).astype(np.float64)


def _read_bag_grid_map(bag_dir: Path, storage_id: str = "sqlite3") -> tuple[str, GridMap]:
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    assert reader.has_next(), "Expected at least one message in output bag"
    topic, raw_bytes, _ = reader.read_next()
    msg: GridMap = deserialize_message(raw_bytes, GridMap)
    assert not reader.has_next(), "Expected exactly one GridMap message in bag"
    return topic, msg


def _parse_verifier_output(stdout: str) -> dict[str, str]:
    parsed: dict[str, str] = {}
    for line in stdout.splitlines():
        if "=" in line:
            key, val = line.split("=", 1)
            parsed[key.strip()] = val.strip()
    return parsed


def test_default_config_loads_and_validates() -> None:
    """Tests that the shipped default YAML config parses and passes validation.

    Expects positive resolution, min_points >= 4, and sqlite3 bag storage.
    """
    cfg = pm.load_config(pm.DEFAULT_CONFIG_PATH)
    assert cfg.grid.resolution > 0.0
    assert cfg.grid.min_points >= pm.MIN_ALLOWED_CELL_POINTS
    assert cfg.ros.storage_id == "sqlite3"


@pytest.mark.parametrize(
    "mutator",
    [
        lambda c: replace(c, grid=replace(c.grid, resolution=0.0)),
        lambda c: replace(c, grid=replace(c.grid, min_points=3)),
        lambda c: replace(c, origin=replace(c.origin, normalize_z="invalid")),  # type: ignore[arg-type]
        lambda c: replace(c, origin=replace(c.origin, normalize_xy="invalid")),  # type: ignore[arg-type]
        lambda c: replace(c, roughness=replace(c.roughness, metric="invalid")),  # type: ignore[arg-type]
        lambda c: replace(c, roughness=replace(c.roughness, percentile=0.0)),
        lambda c: replace(c, roughness=replace(c.roughness, percentile=101.0)),
        lambda c: replace(c, roughness=replace(c.roughness, lethal_threshold=0.0)),
        lambda c: replace(
            c,
            inflation=replace(c.inflation, inscribed_radius=0.5, inflation_radius=0.3),
        ),
        lambda c: replace(
            c,
            ros=replace(
                c.ros,
                elevation_layer_name="same",
                traversability_layer_name="same",
            ),
        ),
        lambda c: replace(c, ros=replace(c.ros, storage_id="parquet")),  # type: ignore[arg-type]
    ],
)
def test_config_validation_rejects_invalid_values(mutator: Any) -> None:
    """Tests semantic validation guards across every ProcessorConfig section.

    Expects ValueError for out-of-range thresholds, min_points < 4, invalid
    enum strings, inflation_radius < inscribed_radius, and duplicate layer names.
    """
    base = pm.ProcessorConfig()
    bad = mutator(base)
    with pytest.raises(ValueError):
        pm.validate_config(bad)


def test_tilted_smooth_plane_has_zero_roughness() -> None:
    """Tests plane-fit roughness on a noiseless tilted plane at Z ~ 200 m.

    Expects Z normalization to shift the minimum to 0, roughness residuals to
    be ~0 regardless of plane tilt, and resulting traversability costs to be ~0.
    """
    pts = _make_tilted_plane_points(z0=200.0, slope_x=0.35, slope_y=-0.25)
    norm_pts, shift = pm.normalize_points(pts, pm.OriginConfig(normalize_z="min"))
    assert shift[2] == pytest.approx(-pts[:, 2].min(), abs=1e-9)

    elev, rough, *_ = pm.rasterize_terrain(
        norm_pts,
        pm.GridConfig(resolution=0.1, min_points=5),
        pm.RoughnessConfig(metric="max", lethal_threshold=0.1),
    )
    valid = np.isfinite(elev)
    assert np.count_nonzero(valid) > 1000
    assert float(np.nanmax(rough)) < 1e-12

    trav = pm.compute_traversability(
        rough,
        resolution=0.1,
        rough_cfg=pm.RoughnessConfig(metric="max", lethal_threshold=0.1),
        infl_cfg=pm.InflationConfig(enabled=True),
    )
    assert float(np.nanmax(trav)) < 1e-6


def test_vertical_outcropping_is_lethal_and_two_zone_inflated() -> None:
    """Tests lethal scoring and two-zone Nav2 inflation around a rough rock.

    Expects the rock cell to receive 254 (LETHAL_OBSTACLE), cells within
    inscribed_radius to receive 253, cells in the decay band to fall strictly
    in (1, 252), and distant smooth cells to remain ~0.
    """
    rng = np.random.default_rng(7)
    pts = _make_tilted_plane_points(
        x_range=(0.02, 4.98), y_range=(0.02, 3.98), nx=200, ny=160, z0=0.0
    )
    # Add sharp vertical rock/outcropping at (2.5, 2.0)
    rock = ((pts[:, 0] - 2.5) ** 2 + (pts[:, 1] - 2.0) ** 2) <= 0.15**2
    pts[rock, 2] += rng.uniform(-0.30, 0.30, size=int(np.count_nonzero(rock)))

    elev, rough, cx, cy, lx, ly = pm.rasterize_terrain(
        pts,
        pm.GridConfig(resolution=0.1, min_points=5),
        pm.RoughnessConfig(metric="percentile", percentile=95.0, lethal_threshold=0.10),
    )
    infl_cfg = pm.InflationConfig(
        enabled=True,
        inscribed_radius=0.30,
        inflation_radius=0.80,
        cost_scaling_factor=5.0,
        inflate_unknown=False,
    )
    trav = pm.compute_traversability(
        rough, 0.1, pm.RoughnessConfig(lethal_threshold=0.10), infl_cfg
    )

    def idx_at(x: float, y: float) -> tuple[int, int]:
        r = int(np.floor((cx + 0.5 * lx - x) / 0.1))
        c = int(np.floor((cy + 0.5 * ly - y) / 0.1))
        return r, c

    assert np.isfinite(elev[idx_at(2.5, 2.0)])
    # Center of rock -> LETHAL_OBSTACLE (254)
    assert trav[idx_at(2.5, 2.0)] == pytest.approx(pm.COST_LETHAL)
    # Inside inscribed ring (~0.2m past rock edge) -> INSCRIBED_INFLATED_OBSTACLE (253)
    assert trav[idx_at(2.85, 2.0)] == pytest.approx(pm.COST_INSCRIBED)
    # Inside exponential decay band (~0.55m past rock edge) -> strictly in (1, 252)
    decay_val = float(trav[idx_at(3.2, 2.0)])
    assert 1.0 < decay_val < pm.COST_MAX_NON_LETHAL
    # Far from rock (> inflation_radius) -> ~0
    assert float(trav[idx_at(0.5, 0.5)]) < 1e-4


def test_inflate_unknown_flag_behavior() -> None:
    """Tests the inflation.inflate_unknown toggle around an unobserved NaN cell.

    Expects the NaN cell itself to always remain NaN, neighbors to stay 0 when
    inflate_unknown=False, and neighbors to get 253 + decay when True.
    """
    rough = np.zeros((25, 25), dtype=np.float32)
    rough[12, 12] = np.nan

    trav_no_unk = pm.compute_traversability(
        rough,
        0.1,
        pm.RoughnessConfig(lethal_threshold=0.1),
        pm.InflationConfig(
            enabled=True,
            inscribed_radius=0.25,
            inflation_radius=0.50,
            inflate_unknown=False,
        ),
    )
    assert np.isnan(trav_no_unk[12, 12])
    assert trav_no_unk[12, 13] == pytest.approx(0.0)

    trav_with_unk = pm.compute_traversability(
        rough,
        0.1,
        pm.RoughnessConfig(lethal_threshold=0.1),
        pm.InflationConfig(
            enabled=True,
            inscribed_radius=0.25,
            inflation_radius=0.50,
            inflate_unknown=True,
        ),
    )
    assert np.isnan(trav_with_unk[12, 12])
    assert trav_with_unk[12, 13] == pytest.approx(pm.COST_INSCRIBED)
    assert 1.0 < float(trav_with_unk[12, 16]) < pm.COST_MAX_NON_LETHAL


def test_sparse_cells_below_min_points_discarded_as_nan() -> None:
    """Tests that cells with fewer than min_points raw points are discarded.

    Expects a 4-point cell (with min_points=5) to become NaN in both layers,
    while a 6-point cell produces finite elevation and roughness.
    """
    # Build two distinct cells: cell A with 4 points (< 5 -> NaN), cell B with 6 points (valid)
    cell_a = np.array(
        [
            [0.02, 0.02, 1.0],
            [0.04, 0.03, 1.0],
            [0.06, 0.07, 1.0],
            [0.08, 0.05, 1.0],
        ],
        dtype=np.float64,
    )
    cell_b = np.array(
        [
            [0.52, 0.52, 2.0],
            [0.54, 0.53, 2.0],
            [0.56, 0.57, 2.0],
            [0.58, 0.55, 2.0],
            [0.53, 0.58, 2.0],
            [0.57, 0.52, 2.0],
        ],
        dtype=np.float64,
    )
    pts = np.vstack((cell_a, cell_b))
    elev, rough, *_ = pm.rasterize_terrain(
        pts,
        pm.GridConfig(resolution=0.1, min_points=5),
        pm.RoughnessConfig(metric="rms", lethal_threshold=0.1),
    )
    assert int(np.count_nonzero(np.isfinite(elev))) == 1
    assert int(np.count_nonzero(np.isfinite(rough))) == 1
    assert float(np.nanmean(elev)) == pytest.approx(2.0)


def test_roughness_metrics_ordering_and_percentile_config() -> None:
    """Tests rms, max, and configurable percentile roughness aggregation.

    On a cell with 19 flat points and 1 spike, expects max > p95 > p90 > 0 and
    max > rms > 0.
    """
    # Single cell with 19 flat points + 1 sharp spike of +0.20 m
    xs = np.linspace(0.01, 0.09, 20)
    ys = np.tile(np.linspace(0.01, 0.09, 5), 4)
    zs = np.zeros(20, dtype=np.float64)
    zs[0] = 0.20
    pts = np.column_stack((xs, ys, zs))
    grid_cfg = pm.GridConfig(resolution=0.1, min_points=5)

    _, r_rms, *_ = pm.rasterize_terrain(
        pts, grid_cfg, pm.RoughnessConfig(metric="rms", lethal_threshold=0.5)
    )
    _, r_p90, *_ = pm.rasterize_terrain(
        pts,
        grid_cfg,
        pm.RoughnessConfig(metric="percentile", percentile=90.0, lethal_threshold=0.5),
    )
    _, r_p95, *_ = pm.rasterize_terrain(
        pts,
        grid_cfg,
        pm.RoughnessConfig(metric="percentile", percentile=95.0, lethal_threshold=0.5),
    )
    _, r_max, *_ = pm.rasterize_terrain(
        pts, grid_cfg, pm.RoughnessConfig(metric="max", lethal_threshold=0.5)
    )

    val_rms = float(np.nanmax(r_rms))
    val_p90 = float(np.nanmax(r_p90))
    val_p95 = float(np.nanmax(r_p95))
    val_max = float(np.nanmax(r_max))

    assert val_max > val_p95 > val_p90 > 0.0
    assert val_max > val_rms > 0.0


def test_outlier_filter_strips_isolated_flyer() -> None:
    """Tests Open3D statistical outlier removal on a plane with a stray spike.

    Expects the 5 m flyer to remain when disabled and be removed when enabled.
    """
    pts = _make_tilted_plane_points(x_range=(0.0, 2.0), y_range=(0.0, 2.0), nx=30, ny=30, z0=0.0)
    flyer = np.array([[1.0, 1.0, 5.0]], dtype=np.float64)
    with_flyer = np.vstack((pts, flyer))

    kept = pm.apply_outlier_filter(with_flyer, pm.OutlierFilterConfig(enabled=False))
    assert kept.shape[0] == with_flyer.shape[0]

    cleaned = pm.apply_outlier_filter(
        with_flyer, pm.OutlierFilterConfig(enabled=True, nb_neighbors=12, std_ratio=2.0)
    )
    assert float(cleaned[:, 2].max()) < 1.0


def test_origin_normalization_modes_and_manual_offset() -> None:
    """Tests automatic XY/Z normalization modes combined with manual offsets.

    Expects shifted_points == points + applied_offset and exact median/center
    and min/min anchor placement.
    """
    pts = np.array(
        [
            [10.0, 20.0, 100.0],
            [14.0, 26.0, 102.0],
            [12.0, 22.0, 110.0],
        ],
        dtype=np.float64,
    )

    shifted, offset = pm.normalize_points(
        pts,
        pm.OriginConfig(
            normalize_z="median",
            normalize_xy="center",
            offset=(1.0, -2.0, 0.5),
        ),
    )
    assert offset == pytest.approx((-11.0, -25.0, -101.5))
    assert np.allclose(shifted, pts + np.array(offset))

    shifted_min, offset_min = pm.normalize_points(
        pts, pm.OriginConfig(normalize_z="min", normalize_xy="min")
    )
    assert offset_min == pytest.approx((-10.0, -20.0, -100.0))
    assert float(shifted_min[:, 0].min()) == pytest.approx(0.0)
    assert float(shifted_min[:, 1].min()) == pytest.approx(0.0)
    assert float(shifted_min[:, 2].min()) == pytest.approx(0.0)


def test_pcd_end_to_end_bag_deserialization_and_overwrite(tmp_path: Path) -> None:
    """Tests full .pcd -> rosbag2 export, Python deserialization, and overwrite guard.

    Expects a valid GridMap message with basic_layers and column-major layout,
    matching inverse_offset_xyz in processing_info.yaml, FileExistsError when
    overwrite=False, and clean replacement when overwrite=True.
    """
    pts = _make_tilted_plane_points(x_range=(0.02, 2.98), y_range=(0.02, 1.98), nx=120, ny=80)
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts)
    pcd_path = tmp_path / "plane.pcd"
    o3d.io.write_point_cloud(pcd_path, pcd)

    cfg = pm.ProcessorConfig(
        outlier_filter=pm.OutlierFilterConfig(enabled=False),
        origin=pm.OriginConfig(normalize_z="min", normalize_xy="none"),
    )
    bag_dir = tmp_path / "plane_bag"
    grid, stats, info_path = pm.process_map(pcd_path, bag_dir, cfg, overwrite=False)

    assert info_path.is_file()
    info = yaml.safe_load(info_path.read_text(encoding="utf-8"))
    applied = info["origin_transform"]["applied_offset_xyz"]
    inverse = info["origin_transform"]["inverse_offset_xyz"]
    assert np.allclose(np.array(applied) + np.array(inverse), 0.0)

    # Pure-Python rosbag2_py round-trip verification
    topic, msg = _read_bag_grid_map(bag_dir, storage_id="sqlite3")
    assert topic == "/grid_map"
    assert msg.header.frame_id == "map"
    assert list(msg.layers) == ["elevation", "traversability"]
    assert list(msg.basic_layers) == ["elevation", "traversability"]
    assert msg.info.resolution == pytest.approx(0.1)
    assert msg.data[0].layout.dim[0].label == "column_index"
    assert msg.data[0].layout.dim[1].label == "row_index"
    rows, cols = grid.elevation.shape
    assert msg.data[0].layout.dim[0].size == cols
    assert msg.data[0].layout.dim[1].size == rows
    assert stats.valid_cells > 0

    # Refuses overwrite unless overwrite=True
    with pytest.raises(FileExistsError):
        pm.process_map(pcd_path, bag_dir, cfg, overwrite=False)
    pm.process_map(pcd_path, bag_dir, cfg, overwrite=True)


def test_e57_multi_scan_merge_with_rigid_transforms(tmp_path: Path) -> None:
    """Tests loading a multi-scan .e57 file with embedded rigid transforms.

    Expects merge_e57_scans=True to transform and combine both scans across
    [0, 2] m in X, while merge_e57_scans=False loads only scan 0 in [0, 1] m.
    """
    # Create a 2-scan E57 where scan 0 covers x in [0, 1] and scan 1 covers the
    # same local patch translated by +1.0 m in X via its embedded E57 pose.
    local_pts = _make_tilted_plane_points(
        x_range=(0.02, 0.98), y_range=(0.02, 0.98), nx=40, ny=40, z0=0.0, slope_x=0.0, slope_y=0.0
    )
    scan_data = {
        "cartesianX": local_pts[:, 0],
        "cartesianY": local_pts[:, 1],
        "cartesianZ": local_pts[:, 2],
    }

    e57_path = tmp_path / "two_scans.e57"
    with pye57.E57(str(e57_path), mode="w") as e57_out:
        e57_out.write_scan_raw(scan_data, translation=np.array([0.0, 0.0, 0.0]))
        e57_out.write_scan_raw(scan_data, translation=np.array([1.0, 0.0, 0.0]))

    merged = pm.load_point_cloud(e57_path, pm.InputConfig(merge_e57_scans=True))
    single = pm.load_point_cloud(e57_path, pm.InputConfig(merge_e57_scans=False))

    assert merged.shape[0] == 2 * local_pts.shape[0]
    assert single.shape[0] == local_pts.shape[0]
    assert float(merged[:, 0].max()) == pytest.approx(1.98, abs=1e-2)
    assert float(single[:, 0].max()) == pytest.approx(0.98, abs=1e-2)


def test_unsupported_extension_raises(tmp_path: Path) -> None:
    """Tests that unknown point-cloud file extensions are rejected.

    Expects ValueError when loading a .xyz file.
    """
    bad_file = tmp_path / "terrain.xyz"
    bad_file.write_text("0 0 0\n", encoding="utf-8")
    with pytest.raises(ValueError, match="Unsupported point cloud format"):
        pm.load_point_cloud(bad_file, pm.InputConfig())


def test_cpp_grid_map_ros_bag_roundtrip(
    tmp_path: Path, bag_verifier_path: Path | None
) -> None:
    """Tests cross-language Python->C++ rosbag2 compatibility via GridMapRosConverter.

    Converts a synthetic tilted plane + boulder + NaN hole to a rosbag2, loads
    it via C++ loadFromBag, and expects exact slopes, 254/253/decay costs,
    invalid hole cells, and a collision-free C++ Pathfinder + smoother plan.
    """
    if bag_verifier_path is None:
        pytest.skip(
            "C++ verify_grid_map_bag helper not built; build package with "
            "BUILD_TESTING=ON or pass --bag-verifier <path>"
        )

    rng = np.random.default_rng(42)
    pts = _make_tilted_plane_points(
        x_range=(0.02, 5.98),
        y_range=(0.02, 3.98),
        nx=240,
        ny=160,
        z0=200.0,
        slope_x=0.2,
        slope_y=-0.1,
    )
    hole = (pts[:, 0] >= 4.5) & (pts[:, 0] <= 5.2) & (pts[:, 1] >= 2.5) & (pts[:, 1] <= 3.2)
    pts = pts[~hole]

    boulder = ((pts[:, 0] - 3.0) ** 2 + (pts[:, 1] - 2.0) ** 2) <= 0.25**2
    pts[boulder, 2] += rng.uniform(-0.35, 0.35, size=int(np.count_nonzero(boulder)))

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts)
    pcd_path = tmp_path / "roundtrip.pcd"
    o3d.io.write_point_cloud(pcd_path, pcd)

    bag_dir = tmp_path / "roundtrip_bag"
    cfg = pm.ProcessorConfig(outlier_filter=pm.OutlierFilterConfig(enabled=False))
    pm.process_map(pcd_path, bag_dir, cfg, overwrite=True)

    proc = subprocess.run(
        [
            str(bag_verifier_path),
            str(bag_dir),
            "/grid_map",
            "--query", "1.0", "1.0",  # 0: smooth plane
            "--query", "2.0", "1.0",  # 1: smooth plane +1m X
            "--query", "1.0", "2.0",  # 2: smooth plane +1m Y
            "--query", "3.0", "2.0",  # 3: boulder center (254)
            "--query", "3.45", "2.0",  # 4: inscribed ring (253)
            "--query", "3.85", "2.0",  # 5: decay zone (1..252)
            "--query", "4.85", "2.85",  # 6: NaN hole
            "--plan", "0.5", "2.0", "5.5", "2.0",
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    out = _parse_verifier_output(proc.stdout)

    assert out["FRAME"] == "map"
    assert int(out["BASIC_LAYERS"]) == 2
    assert float(out["RESOLUTION"]) == pytest.approx(0.1)

    def parse_q(key: str) -> tuple[int, float, float]:
        v, e, t = out[key].split(",")
        return int(v), float(e), float(t)

    v0, z0, t0 = parse_q("QUERY_0")
    _, zx, _ = parse_q("QUERY_1")
    _, zy, _ = parse_q("QUERY_2")
    _, _, t_boulder = parse_q("QUERY_3")
    _, _, t_inscribed = parse_q("QUERY_4")
    _, _, t_decay = parse_q("QUERY_5")
    v_hole, _, _ = parse_q("QUERY_6")

    assert v0 == 1 and t0 < 0.05
    assert (zx - z0) == pytest.approx(0.2, abs=0.01)
    assert (zy - z0) == pytest.approx(-0.1, abs=0.01)
    assert t_boulder == pytest.approx(pm.COST_LETHAL)
    assert t_inscribed == pytest.approx(pm.COST_INSCRIBED)
    assert 1.0 < t_decay < pm.COST_MAX_NON_LETHAL
    assert v_hole == 0
    assert int(out["PLAN_RESULT"]) == 0
    assert int(out["PLAN_WAYPOINTS"]) > 10


def test_optional_real_cloud_smoke(
    tmp_path: Path,
    test_cloud_path: Path | None,
    bag_verifier_path: Path | None,
) -> None:
    """Optional end-to-end smoke test on any user-supplied .e57 or .pcd scan.

    Skips unless --test-cloud / TOPOGRAPHIC_TEST_CLOUD is provided; when run,
    expects CLI conversion, bag deserialization, and C++ loadFromBag to succeed.
    """
    if test_cloud_path is None:
        pytest.skip(
            "Pass --test-cloud <path> or set TOPOGRAPHIC_TEST_CLOUD to run "
            "the real-scan smoke test"
        )
    assert test_cloud_path.is_file(), f"Test cloud not found: {test_cloud_path}"

    bag_dir = tmp_path / "real_cloud_bag"
    cfg = pm.load_config(pm.DEFAULT_CONFIG_PATH)
    res = subprocess.run(
        [
            sys.executable,
            str(Path(pm.__file__).resolve()),
            str(test_cloud_path),
            str(bag_dir),
            "--overwrite",
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    assert "TOPOGRAPHIC GRIDMAP PROCESSING SUMMARY" in res.stdout
    assert (bag_dir / "processing_info.yaml").is_file()

    topic, msg = _read_bag_grid_map(bag_dir, storage_id=cfg.ros.storage_id)
    assert topic == cfg.ros.topic
    assert list(msg.basic_layers) == [
        cfg.ros.elevation_layer_name,
        cfg.ros.traversability_layer_name,
    ]

    if bag_verifier_path is not None:
        subprocess.run(
            [str(bag_verifier_path), str(bag_dir), cfg.ros.topic],
            check=True,
            capture_output=True,
            text=True,
        )
