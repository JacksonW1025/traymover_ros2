#!/usr/bin/env python3
"""Interactive 2D occupancy map editor backend node for RViz2.

Loads a cached 2D map (.yaml + .pgm), publishes /map and incremental
/map_updates (map_msgs/OccupancyGridUpdate) for instant editing even on
large maps, maintains compact bounding-box undo/redo history, and saves
edits atomically back to the persistent 2d_cache with automatic backup
of the original auto-generated .pgm.
"""
import argparse
import array
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import time
import numpy as np
from PIL import Image
import yaml

FREE_VAL = 254
OCC_VAL = 0
UNKNOWN_VAL = 128


def atomic_write_bytes(dest: Path, data: bytes) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix='.tmp_', dir=str(dest.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, 'wb') as f:
            f.write(data)
        os.replace(tmp_path, dest)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise


def atomic_write_text(dest: Path, text: str) -> None:
    atomic_write_bytes(dest, text.encode('utf-8'))


def atomic_copy_file(src: Path, dest: Path) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix='.tmp_', dir=str(dest.parent))
    os.close(fd)
    tmp_path = Path(tmp_name)
    try:
        shutil.copyfile(src, tmp_path)
        os.replace(tmp_path, dest)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise


def save_pgm_atomic(dest: Path, img_top_down: np.ndarray) -> None:
    """Write a uint8 2D array as binary P5 PGM atomically."""
    if img_top_down.dtype != np.uint8 or img_top_down.ndim != 2:
        raise ValueError('img_top_down must be a 2D uint8 array')
    height, width = img_top_down.shape
    header = f'P5\n{width} {height}\n255\n'.encode('ascii')
    atomic_write_bytes(dest, header + np.ascontiguousarray(img_top_down).tobytes())


def backup_pgm_path(pgm_path: Path) -> Path:
    return pgm_path.with_name(f'{pgm_path.stem}.orig{pgm_path.suffix}')


def companion_meta_path(yaml_path: Path) -> Path:
    return yaml_path.with_name(f'{yaml_path.stem}.meta.json')


@dataclass
class PatchRecord:
    x: int
    y: int
    width: int
    height: int
    before: np.ndarray  # (height, width) uint8, bottom-up grid coords
    after: np.ndarray   # (height, width) uint8, bottom-up grid coords
    label: str = ''


class Map2DEditorCore:
    """Pure-Python 2D map grid editor with compact bbox undo/redo."""

    def __init__(self, map_yaml_path: Path, max_undo: int = 80):
        self.yaml_path = Path(map_yaml_path).resolve()
        if not self.yaml_path.is_file():
            raise FileNotFoundError(f'Map YAML not found: {self.yaml_path}')

        self.map_meta = yaml.safe_load(self.yaml_path.read_text(encoding='utf-8'))
        if not isinstance(self.map_meta, dict) or 'image' not in self.map_meta:
            raise ValueError(f'Invalid map YAML: {self.yaml_path}')

        image_rel = Path(str(self.map_meta['image']))
        self.pgm_path = (
            image_rel if image_rel.is_absolute() else (self.yaml_path.parent / image_rel)
        ).resolve()
        if not self.pgm_path.is_file():
            raise FileNotFoundError(f'Map PGM not found: {self.pgm_path}')

        self.backup_path = backup_pgm_path(self.pgm_path)
        self.meta_json_path = companion_meta_path(self.yaml_path)

        self.resolution = float(self.map_meta['resolution'])
        origin = self.map_meta.get('origin', [0.0, 0.0, 0.0])
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.origin_yaw = float(origin[2]) if len(origin) > 2 else 0.0
        self.negate = int(self.map_meta.get('negate', 0))
        self.occupied_thresh = float(self.map_meta.get('occupied_thresh', 0.65))
        self.free_thresh = float(self.map_meta.get('free_thresh', 0.25))

        self.max_undo = max(1, int(max_undo))
        self.undo_stack: list[PatchRecord] = []
        self.redo_stack: list[PatchRecord] = []
        self.dirty = False
        self.last_saved_utc = ''
        self.last_message = f'Loaded {self.pgm_path.name}'

        # Active multi-segment freehand stroke tracking (for single-click Undo).
        self._active_stroke_id: str | None = None
        self._active_stroke_label: str = ''
        self._stroke_snapshot: np.ndarray | None = None
        self._stroke_bbox: list[int] | None = None  # [x0, y0, x1, y1] exclusive

        self.grid_pgm = self._load_pgm_bottom_up(self.pgm_path)
        self.height, self.width = self.grid_pgm.shape

    def _load_pgm_bottom_up(self, path: Path) -> np.ndarray:
        with Image.open(path) as img:
            arr = np.asarray(img.convert('L'), dtype=np.uint8)
        # PGM row 0 is top; ROS OccupancyGrid row 0 is bottom (origin).
        return np.ascontiguousarray(np.flipud(arr))

    def pgm_value_for_mode(self, mode: str) -> int:
        m = str(mode).strip().lower()
        if m in ('occupied', 'obstacle', 'black', 'add'):
            return 255 if self.negate else OCC_VAL
        if m in ('free', 'erase', 'white', 'clear'):
            return 0 if self.negate else FREE_VAL
        if m in ('unknown', 'gray', 'grey'):
            return UNKNOWN_VAL
        raise ValueError(f'Unknown paint mode: {mode}')

    def pgm_patch_to_occupancy_int8(self, pgm_patch: np.ndarray) -> np.ndarray:
        """Match nav2_map_server trinary conversion."""
        if self.negate:
            occ_prob = pgm_patch.astype(np.float32) / 255.0
        else:
            occ_prob = (255.0 - pgm_patch.astype(np.float32)) / 255.0
        out = np.full(pgm_patch.shape, -1, dtype=np.int8)
        out[occ_prob > self.occupied_thresh] = 100
        out[occ_prob < self.free_thresh] = 0
        return out

    def full_occupancy_int8(self) -> np.ndarray:
        return self.pgm_patch_to_occupancy_int8(self.grid_pgm)

    def occupied_cell_count(self) -> int:
        if self.negate:
            thresh = self.occupied_thresh * 255.0
            return int(np.count_nonzero(self.grid_pgm > thresh))
        thresh = 255.0 * (1.0 - self.occupied_thresh)
        return int(np.count_nonzero(self.grid_pgm < thresh))

    def world_to_grid(self, wx: float, wy: float) -> tuple[float, float]:
        dx = float(wx) - self.origin_x
        dy = float(wy) - self.origin_y
        if abs(self.origin_yaw) > 1e-9:
            c = math.cos(-self.origin_yaw)
            s = math.sin(-self.origin_yaw)
            rx = c * dx - s * dy
            ry = s * dx + c * dy
            dx, dy = rx, ry
        gx = dx / self.resolution
        gy = dy / self.resolution
        return gx, gy

    def _compute_capsule_mask(
        self, x0: float, y0: float, x1: float, y1: float, radius_m: float
    ) -> tuple[tuple[int, int, int, int], np.ndarray] | None:
        gx0, gy0 = self.world_to_grid(x0, y0)
        gx1, gy1 = self.world_to_grid(x1, y1)
        r_cells = max(0.5, float(radius_m) / self.resolution)

        min_x = max(0, int(math.floor(min(gx0, gx1) - r_cells)))
        max_x = min(self.width, int(math.ceil(max(gx0, gx1) + r_cells)) + 1)
        min_y = max(0, int(math.floor(min(gy0, gy1) - r_cells)))
        max_y = min(self.height, int(math.ceil(max(gy0, gy1) + r_cells)) + 1)

        if min_x >= max_x or min_y >= max_y:
            return None

        # Cell centers are at (ix + 0.5, iy + 0.5).
        xs = np.arange(min_x, max_x, dtype=np.float32) + 0.5
        ys = np.arange(min_y, max_y, dtype=np.float32) + 0.5
        xx, yy = np.meshgrid(xs, ys)

        vx = float(gx1 - gx0)
        vy = float(gy1 - gy0)
        seg_len_sq = vx * vx + vy * vy
        if seg_len_sq <= 1e-12:
            dist_sq = (xx - gx0) ** 2 + (yy - gy0) ** 2
        else:
            t = ((xx - gx0) * vx + (yy - gy0) * vy) / seg_len_sq
            t = np.clip(t, 0.0, 1.0)
            px = gx0 + t * vx
            py = gy0 + t * vy
            dist_sq = (xx - px) ** 2 + (yy - py) ** 2

        mask = dist_sq <= (r_cells * r_cells)
        if not np.any(mask):
            return None
        return (min_x, min_y, max_x, max_y), mask

    def _compute_rect_bounds(
        self, x0: float, y0: float, x1: float, y1: float
    ) -> tuple[int, int, int, int] | None:
        gx0, gy0 = self.world_to_grid(x0, y0)
        gx1, gy1 = self.world_to_grid(x1, y1)
        min_x = max(0, int(math.floor(min(gx0, gx1))))
        max_x = min(self.width, int(math.ceil(max(gx0, gx1))))
        min_y = max(0, int(math.floor(min(gy0, gy1))))
        max_y = min(self.height, int(math.ceil(max(gy0, gy1))))
        if min_x >= max_x or min_y >= max_y:
            return None
        return (min_x, min_y, max_x, max_y)

    def _push_undo(self, record: PatchRecord) -> None:
        self.undo_stack.append(record)
        if len(self.undo_stack) > self.max_undo:
            self.undo_stack.pop(0)
        self.redo_stack.clear()
        self.dirty = True

    def _expand_stroke_snapshot(self, x0: int, y0: int, x1: int, y1: int) -> None:
        if self._stroke_bbox is None:
            self._stroke_bbox = [x0, y0, x1, y1]
            self._stroke_snapshot = self.grid_pgm[y0:y1, x0:x1].copy()
            return

        ox0, oy0, ox1, oy1 = self._stroke_bbox
        nx0 = min(ox0, x0)
        ny0 = min(oy0, y0)
        nx1 = max(ox1, x1)
        ny1 = max(oy1, y1)
        if (nx0, ny0, nx1, ny1) == (ox0, oy0, ox1, oy1):
            return

        # New expanded snapshot starts from current live grid (unchanged outside old bbox)
        # and restores the original pre-stroke pixels inside the old bbox.
        new_snap = self.grid_pgm[ny0:ny1, nx0:nx1].copy()
        new_snap[oy0 - ny0:oy1 - ny0, ox0 - nx0:ox1 - nx0] = self._stroke_snapshot
        self._stroke_snapshot = new_snap
        self._stroke_bbox = [nx0, ny0, nx1, ny1]

    def begin_stroke(self, stroke_id: str, label: str = 'brush') -> None:
        if self._active_stroke_id is not None:
            self.end_stroke()
        self._active_stroke_id = str(stroke_id)
        self._active_stroke_label = label
        self._stroke_snapshot = None
        self._stroke_bbox = None

    def apply_brush_segment(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        radius_m: float,
        mode: str,
        stroke_id: str | None = None,
    ) -> tuple[int, int, int, int, np.ndarray] | None:
        """Apply a brush capsule. Returns (x, y, w, h, occ_int8_patch) or None."""
        val = self.pgm_value_for_mode(mode)
        computed = self._compute_capsule_mask(x0, y0, x1, y1, radius_m)
        if computed is None:
            return None
        (min_x, min_y, max_x, max_y), mask = computed

        sub = self.grid_pgm[min_y:max_y, min_x:max_x]
        changed = mask & (sub != val)
        if not np.any(changed):
            return None

        if stroke_id is not None:
            if self._active_stroke_id != str(stroke_id):
                self.begin_stroke(str(stroke_id), label=f'brush:{mode}')
            self._expand_stroke_snapshot(min_x, min_y, max_x, max_y)
            sub[changed] = val
            self.dirty = True
        else:
            before = sub.copy()
            sub[changed] = val
            after = sub.copy()
            self._push_undo(
                PatchRecord(
                    x=min_x,
                    y=min_y,
                    width=max_x - min_x,
                    height=max_y - min_y,
                    before=before,
                    after=after,
                    label=f'brush:{mode}',
                )
            )
            self.last_message = f'Painted {mode} brush'

        occ_patch = self.pgm_patch_to_occupancy_int8(sub)
        return (min_x, min_y, max_x - min_x, max_y - min_y, occ_patch)

    def end_stroke(self) -> bool:
        if self._active_stroke_id is None:
            return False
        committed = False
        if self._stroke_bbox is not None and self._stroke_snapshot is not None:
            x0, y0, x1, y1 = self._stroke_bbox
            after = self.grid_pgm[y0:y1, x0:x1].copy()
            if not np.array_equal(self._stroke_snapshot, after):
                self._push_undo(
                    PatchRecord(
                        x=x0,
                        y=y0,
                        width=x1 - x0,
                        height=y1 - y0,
                        before=self._stroke_snapshot,
                        after=after,
                        label=self._active_stroke_label,
                    )
                )
                self.last_message = f'Stroke committed ({self._active_stroke_label})'
                committed = True
        self._active_stroke_id = None
        self._active_stroke_label = ''
        self._stroke_snapshot = None
        self._stroke_bbox = None
        return committed

    def apply_line(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        radius_m: float,
        mode: str,
    ) -> tuple[int, int, int, int, np.ndarray] | None:
        self.end_stroke()
        val = self.pgm_value_for_mode(mode)
        computed = self._compute_capsule_mask(x0, y0, x1, y1, radius_m)
        if computed is None:
            return None
        (min_x, min_y, max_x, max_y), mask = computed
        sub = self.grid_pgm[min_y:max_y, min_x:max_x]
        changed = mask & (sub != val)
        if not np.any(changed):
            return None
        before = sub.copy()
        sub[changed] = val
        after = sub.copy()
        self._push_undo(
            PatchRecord(
                x=min_x,
                y=min_y,
                width=max_x - min_x,
                height=max_y - min_y,
                before=before,
                after=after,
                label=f'line:{mode}',
            )
        )
        self.last_message = f'Drew {mode} line'
        return (min_x, min_y, max_x - min_x, max_y - min_y, self.pgm_patch_to_occupancy_int8(sub))

    def apply_rect(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        mode: str,
    ) -> tuple[int, int, int, int, np.ndarray] | None:
        self.end_stroke()
        val = self.pgm_value_for_mode(mode)
        bounds = self._compute_rect_bounds(x0, y0, x1, y1)
        if bounds is None:
            return None
        min_x, min_y, max_x, max_y = bounds
        sub = self.grid_pgm[min_y:max_y, min_x:max_x]
        if not np.any(sub != val):
            return None
        before = sub.copy()
        sub[:, :] = val
        after = sub.copy()
        self._push_undo(
            PatchRecord(
                x=min_x,
                y=min_y,
                width=max_x - min_x,
                height=max_y - min_y,
                before=before,
                after=after,
                label=f'rect:{mode}',
            )
        )
        self.last_message = f'Filled {mode} rectangle'
        return (min_x, min_y, max_x - min_x, max_y - min_y, self.pgm_patch_to_occupancy_int8(sub))

    def undo(self) -> tuple[int, int, int, int, np.ndarray] | None:
        self.end_stroke()
        if not self.undo_stack:
            self.last_message = 'Nothing to undo'
            return None
        rec = self.undo_stack.pop()
        self.grid_pgm[rec.y:rec.y + rec.height, rec.x:rec.x + rec.width] = rec.before
        self.redo_stack.append(rec)
        self.dirty = True
        self.last_message = f'Undid {rec.label}'
        occ_patch = self.pgm_patch_to_occupancy_int8(rec.before)
        return (rec.x, rec.y, rec.width, rec.height, occ_patch)

    def redo(self) -> tuple[int, int, int, int, np.ndarray] | None:
        self.end_stroke()
        if not self.redo_stack:
            self.last_message = 'Nothing to redo'
            return None
        rec = self.redo_stack.pop()
        self.grid_pgm[rec.y:rec.y + rec.height, rec.x:rec.x + rec.width] = rec.after
        self.undo_stack.append(rec)
        self.dirty = True
        self.last_message = f'Redid {rec.label}'
        occ_patch = self.pgm_patch_to_occupancy_int8(rec.after)
        return (rec.x, rec.y, rec.width, rec.height, occ_patch)

    def save(self) -> dict:
        self.end_stroke()
        # Preserve original auto-generated PGM on first manual save.
        if not self.backup_path.is_file():
            atomic_copy_file(self.pgm_path, self.backup_path)

        img_top_down = np.ascontiguousarray(np.flipud(self.grid_pgm))
        save_pgm_atomic(self.pgm_path, img_top_down)

        now_utc = datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
        occ_cells = self.occupied_cell_count()

        if self.meta_json_path.is_file():
            try:
                meta = json.loads(self.meta_json_path.read_text(encoding='utf-8'))
            except Exception:
                meta = None
            if isinstance(meta, dict):
                if isinstance(meta.get('grid'), dict):
                    meta['grid']['occupied_cells'] = occ_cells
                prev_edit = meta.get('manual_edit') if isinstance(meta.get('manual_edit'), dict) else {}
                edit_count = int(prev_edit.get('edit_count', 0)) + 1
                meta['manual_edit'] = {
                    'edited': True,
                    'edited_at_utc': now_utc,
                    'original_backup': self.backup_path.name,
                    'edit_count': edit_count,
                }
                atomic_write_text(
                    self.meta_json_path,
                    json.dumps(meta, indent=2, sort_keys=False) + '\n',
                )

        self.dirty = False
        self.last_saved_utc = now_utc
        self.last_message = f'Saved {self.pgm_path.name} ({now_utc})'
        return {
            'pgm_path': str(self.pgm_path),
            'backup_path': str(self.backup_path),
            'saved_at_utc': now_utc,
            'occupied_cells': occ_cells,
        }

    def restore_original(self) -> bool:
        self.end_stroke()
        if not self.backup_path.is_file():
            self.last_message = 'No original backup found to restore'
            return False
        restored = self._load_pgm_bottom_up(self.backup_path)
        if restored.shape != self.grid_pgm.shape:
            self.last_message = 'Backup dimensions do not match current map'
            return False

        # Compute minimal bounding box of differences so restore is also undoable!
        diff = restored != self.grid_pgm
        if np.any(diff):
            ys, xs = np.nonzero(diff)
            min_x, max_x = int(xs.min()), int(xs.max()) + 1
            min_y, max_y = int(ys.min()), int(ys.max()) + 1
            before = self.grid_pgm[min_y:max_y, min_x:max_x].copy()
            after = restored[min_y:max_y, min_x:max_x].copy()
            self.grid_pgm[:, :] = restored
            self._push_undo(
                PatchRecord(
                    x=min_x,
                    y=min_y,
                    width=max_x - min_x,
                    height=max_y - min_y,
                    before=before,
                    after=after,
                    label='restore_original',
                )
            )
        self.last_message = f'Restored original from {self.backup_path.name} (click Save to write)'
        return True

    def status_dict(self) -> dict:
        return {
            'map_name': self.yaml_path.stem,
            'yaml_path': str(self.yaml_path),
            'pgm_path': str(self.pgm_path),
            'width': int(self.width),
            'height': int(self.height),
            'resolution': float(self.resolution),
            'occupied_cells': self.occupied_cell_count(),
            'dirty': bool(self.dirty),
            'undo_count': len(self.undo_stack),
            'redo_count': len(self.redo_stack),
            'has_backup': self.backup_path.is_file(),
            'last_saved_utc': self.last_saved_utc,
            'last_message': self.last_message,
        }


def _build_map_editor_node_class():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Point
    from map_msgs.msg import OccupancyGridUpdate
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import ColorRGBA, Header, String
    from visualization_msgs.msg import Marker

    class Map2DEditorNode(Node):
        def __init__(self, map_yaml: Path, pcd_path: Path | None = None, pcd_voxel: float = 0.15):
            super().__init__('map_2d_editor')
            self.core = Map2DEditorCore(map_yaml)
            self.pcd_path = pcd_path
            self.pcd_voxel = float(pcd_voxel)

            latched_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            update_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=50,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )

            self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched_qos)
            self.update_pub = self.create_publisher(OccupancyGridUpdate, '/map_updates', update_qos)
            self.preview_pub = self.create_publisher(Marker, '/map_editor/preview', 10)
            self.status_pub = self.create_publisher(String, '/map_editor/status', latched_qos)
            self.pcd_pub = self.create_publisher(PointCloud2, '/initial_map', latched_qos)

            self.cmd_sub = self.create_subscription(
                String, '/map_editor/edit_cmd', self._on_edit_cmd, update_qos
            )

            self.publish_full_map()
            self.publish_status()
            self.get_logger().info(
                f'Loaded 2D map {self.core.pgm_path} '
                f'({self.core.width}x{self.core.height}, res={self.core.resolution}m)'
            )

            if self.pcd_path is not None and self.pcd_path.is_file():
                threading.Thread(
                    target=self._publish_reference_pcd_bg,
                    args=(self.pcd_path, self.pcd_voxel),
                    daemon=True,
                ).start()

        def _publish_reference_pcd_bg(self, pcd_path: Path, voxel_size: float) -> None:
            try:
                import open3d as o3d
                t0 = time.monotonic()
                cloud = o3d.io.read_point_cloud(str(pcd_path))
                if len(cloud.points) == 0:
                    return
                if voxel_size > 0.0:
                    cloud = cloud.voxel_down_sample(voxel_size)
                pts = np.asarray(cloud.points, dtype=np.float32)
                if pts.size == 0:
                    return
                msg = PointCloud2()
                msg.header = Header()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'map'
                msg.height = 1
                msg.width = int(len(pts))
                msg.is_dense = True
                msg.is_bigendian = False
                msg.point_step = 12
                msg.row_step = 12 * msg.width
                msg.fields = [
                    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                ]
                msg.data = np.ascontiguousarray(pts).tobytes()
                self.pcd_pub.publish(msg)
                self.get_logger().info(
                    f'Published reference PCD {pcd_path.name} '
                    f'({len(pts)} pts, voxel={voxel_size}m) in {time.monotonic() - t0:.2f}s'
                )
            except Exception as exc:
                self.get_logger().warning(f'Could not publish reference PCD: {exc}')

        def publish_full_map(self) -> None:
            t0 = time.monotonic()
            occ = self.core.full_occupancy_int8()
            buf = array.array('b')
            buf.frombytes(np.ascontiguousarray(occ).tobytes())

            msg = OccupancyGrid()
            now = self.get_clock().now().to_msg()
            msg.header.stamp = now
            msg.header.frame_id = 'map'
            msg.info.map_load_time = now
            msg.info.resolution = float(self.core.resolution)
            msg.info.width = int(self.core.width)
            msg.info.height = int(self.core.height)
            msg.info.origin.position.x = float(self.core.origin_x)
            msg.info.origin.position.y = float(self.core.origin_y)
            msg.info.origin.position.z = 0.0
            half_yaw = 0.5 * float(self.core.origin_yaw)
            msg.info.origin.orientation.z = math.sin(half_yaw)
            msg.info.origin.orientation.w = math.cos(half_yaw)
            msg.data = buf
            self.map_pub.publish(msg)
            self.get_logger().info(
                f'Published full /map ({self.core.width}x{self.core.height}) '
                f'in {(time.monotonic() - t0) * 1000.0:.1f} ms'
            )

        def publish_patch(self, patch: tuple[int, int, int, int, np.ndarray] | None) -> None:
            if patch is None:
                return
            x, y, width, height, occ_patch = patch
            buf = array.array('b')
            buf.frombytes(np.ascontiguousarray(occ_patch).tobytes())

            upd = OccupancyGridUpdate()
            upd.header.stamp = self.get_clock().now().to_msg()
            upd.header.frame_id = 'map'
            upd.x = int(x)
            upd.y = int(y)
            upd.width = int(width)
            upd.height = int(height)
            upd.data = buf
            self.update_pub.publish(upd)

        def publish_status(self) -> None:
            msg = String()
            msg.data = json.dumps(self.core.status_dict(), ensure_ascii=False)
            self.status_pub.publish(msg)

        def _preview_color(self, mode: str) -> ColorRGBA:
            m = str(mode).lower()
            if m in ('occupied', 'obstacle', 'black', 'add'):
                return ColorRGBA(r=0.95, g=0.20, b=0.20, a=0.75)
            if m in ('free', 'erase', 'white', 'clear'):
                return ColorRGBA(r=0.15, g=0.85, b=0.35, a=0.75)
            return ColorRGBA(r=0.55, g=0.55, b=0.65, a=0.75)

        def _publish_preview(self, cmd: dict) -> None:
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = 'map'
            marker.ns = 'map_editor_preview'
            marker.id = 0

            if cmd.get('clear', False):
                marker.action = Marker.DELETE
                self.preview_pub.publish(marker)
                return

            shape = str(cmd.get('shape', 'brush')).lower()
            mode = str(cmd.get('mode', 'occupied')).lower()
            color = self._preview_color(mode)
            marker.action = Marker.ADD
            marker.color = color
            z = 0.08

            if shape == 'brush':
                pt = cmd.get('point')
                if not pt or len(pt) < 2:
                    return
                r = max(0.025, float(cmd.get('radius_m', 0.25)))
                marker.type = Marker.CYLINDER
                marker.pose.position.x = float(pt[0])
                marker.pose.position.y = float(pt[1])
                marker.pose.position.z = z
                marker.pose.orientation.w = 1.0
                marker.scale.x = 2.0 * r
                marker.scale.y = 2.0 * r
                marker.scale.z = 0.03
            elif shape == 'line':
                p0 = cmd.get('start')
                p1 = cmd.get('end')
                if not p0 or not p1:
                    return
                r = max(0.025, float(cmd.get('radius_m', 0.25)))
                marker.type = Marker.LINE_STRIP
                marker.scale.x = 2.0 * r
                marker.pose.orientation.w = 1.0
                marker.points = [
                    Point(x=float(p0[0]), y=float(p0[1]), z=z),
                    Point(x=float(p1[0]), y=float(p1[1]), z=z),
                ]
            elif shape == 'rect':
                p0 = cmd.get('start')
                p1 = cmd.get('end')
                if not p0 or not p1:
                    return
                x_min = min(float(p0[0]), float(p1[0]))
                x_max = max(float(p0[0]), float(p1[0]))
                y_min = min(float(p0[1]), float(p1[1]))
                y_max = max(float(p0[1]), float(p1[1]))
                marker.type = Marker.CUBE
                marker.pose.position.x = 0.5 * (x_min + x_max)
                marker.pose.position.y = 0.5 * (y_min + y_max)
                marker.pose.position.z = z
                marker.pose.orientation.w = 1.0
                marker.scale.x = max(self.core.resolution, x_max - x_min)
                marker.scale.y = max(self.core.resolution, y_max - y_min)
                marker.scale.z = 0.03
            else:
                return

            self.preview_pub.publish(marker)

        def _on_edit_cmd(self, msg: String) -> None:
            try:
                cmd = json.loads(msg.data)
            except Exception as exc:
                self.get_logger().warning(f'Invalid JSON edit_cmd: {exc}')
                return
            if not isinstance(cmd, dict):
                return

            action = str(cmd.get('action', '')).strip().lower()
            try:
                if action == 'preview':
                    self._publish_preview(cmd)
                    return

                if action == 'stroke_begin':
                    stroke_id = str(cmd.get('stroke_id', 'default'))
                    mode = str(cmd.get('mode', 'occupied'))
                    self.core.begin_stroke(stroke_id, label=f'brush:{mode}')
                    return

                if action == 'brush_segment':
                    p0 = cmd['start']
                    p1 = cmd['end']
                    radius_m = float(cmd.get('radius_m', 0.25))
                    mode = str(cmd.get('mode', 'occupied'))
                    stroke_id = cmd.get('stroke_id')
                    patch = self.core.apply_brush_segment(
                        float(p0[0]), float(p0[1]),
                        float(p1[0]), float(p1[1]),
                        radius_m, mode, stroke_id=stroke_id,
                    )
                    self.publish_patch(patch)
                    if stroke_id is None:
                        self.publish_status()
                    return

                if action == 'stroke_end':
                    self.core.end_stroke()
                    self.publish_status()
                    return

                if action == 'line':
                    p0 = cmd['start']
                    p1 = cmd['end']
                    radius_m = float(cmd.get('radius_m', 0.25))
                    mode = str(cmd.get('mode', 'occupied'))
                    patch = self.core.apply_line(
                        float(p0[0]), float(p0[1]),
                        float(p1[0]), float(p1[1]),
                        radius_m, mode,
                    )
                    self.publish_patch(patch)
                    self.publish_status()
                    return

                if action == 'rect':
                    p0 = cmd['start']
                    p1 = cmd['end']
                    mode = str(cmd.get('mode', 'occupied'))
                    patch = self.core.apply_rect(
                        float(p0[0]), float(p0[1]),
                        float(p1[0]), float(p1[1]),
                        mode,
                    )
                    self.publish_patch(patch)
                    self.publish_status()
                    return

                if action == 'undo':
                    patch = self.core.undo()
                    self.publish_patch(patch)
                    self.publish_status()
                    return

                if action == 'redo':
                    patch = self.core.redo()
                    self.publish_patch(patch)
                    self.publish_status()
                    return

                if action == 'save':
                    info = self.core.save()
                    self.get_logger().info(
                        f"Saved edited map to {info['pgm_path']} "
                        f"(occupied_cells={info['occupied_cells']})"
                    )
                    self.publish_status()
                    return

                if action == 'restore_original':
                    if self.core.restore_original():
                        self.publish_full_map()
                    self.publish_status()
                    return

                if action == 'request_status':
                    self.publish_status()
                    return

                self.get_logger().warning(f'Unknown edit_cmd action: {action}')
            except Exception as exc:
                self.get_logger().error(f'Error handling {action}: {exc}')
                self.core.last_message = f'Error: {exc}'
                self.publish_status()

    return Map2DEditorNode


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Interactive RViz2 2D occupancy map editor node.')
    parser.add_argument('--map-yaml', required=True, help='Path to 2D map YAML file to edit.')
    parser.add_argument('--pcd-path', default='', help='Optional source 3D PCD for reference overlay.')
    parser.add_argument('--pcd-voxel', type=float, default=0.15, help='Voxel downsample size for reference PCD.')
    args, ros_args = parser.parse_known_args(argv)

    import rclpy
    rclpy.init(args=ros_args)
    node_cls = _build_map_editor_node_class()
    pcd_path = Path(args.pcd_path) if args.pcd_path else None
    node = node_cls(Path(args.map_yaml), pcd_path=pcd_path, pcd_voxel=args.pcd_voxel)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
