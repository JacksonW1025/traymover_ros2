"""Unit tests for the RViz2 2D map editor backend, cache compatibility, and option 23."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image
import yaml

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
SCRIPTS = PKG / 'scripts'


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


editor_mod = _load_module('map_2d_editor_node', SCRIPTS / 'map_2d_editor_node.py')
cache_mod = _load_module('map_2d_cache', SCRIPTS / 'map_2d_cache.py')


def _create_cached_bundle(tmp_path: Path, width: int = 80, height: int = 60, res: float = 0.05):
    pcd_dir = tmp_path / 'PCD'
    cache_dir = pcd_dir / '2d_cache'
    cache_dir.mkdir(parents=True)

    pcd_path = pcd_dir / 'sample.pcd'
    pcd_path.write_text('VERSION 0.7\nPOINTS 0\nDATA ascii\n', encoding='utf-8')

    # Bottom-up occupancy grid: free white background with a small black obstacle block.
    grid_bottom_up = np.full((height, width), editor_mod.FREE_VAL, dtype=np.uint8)
    grid_bottom_up[10:15, 20:25] = editor_mod.OCC_VAL
    grid_bottom_up[40:45, 50:55] = editor_mod.UNKNOWN_VAL

    pgm_path = cache_dir / 'sample__option22_2d.pgm'
    yaml_path = cache_dir / 'sample__option22_2d.yaml'
    meta_path = cache_dir / 'sample__option22_2d.meta.json'

    Image.fromarray(np.flipud(grid_bottom_up), mode='L').save(pgm_path)
    yaml_path.write_text(
        yaml.safe_dump(
            {
                'image': pgm_path.name,
                'resolution': res,
                'origin': [-2.0, -1.5, 0.0],
                'negate': 0,
                'occupied_thresh': 0.65,
                'free_thresh': 0.25,
            },
            default_flow_style=None,
            sort_keys=False,
        ),
        encoding='utf-8',
    )
    meta_path.write_text(
        json.dumps(
            {
                'schema_version': cache_mod.SCHEMA_VERSION,
                'profile': 'option22',
                'pcd': cache_mod.pcd_fingerprint(pcd_path),
                'z_reference': 'plane',
                'floor': None,
                'ground_plane': {'tilt_deg': 0.5},
                'slab_z_bounds': [0.17, 2.2],
                'grid': {
                    'width': width,
                    'height': height,
                    'resolution': res,
                    'origin': [-2.0, -1.5, 0.0],
                    'occupied_cells': 25,
                },
                'params': {
                    'resolution': res,
                    'z_min': 0.17,
                    'z_max': 2.2,
                    'min_points': 1,
                    'dilate': 2,
                    'min_region_cells': 2,
                    'observed_ground_only': True,
                },
                'files': {'yaml': yaml_path.name, 'pgm': pgm_path.name},
            },
            indent=2,
        ) + '\n',
        encoding='utf-8',
    )
    return pcd_dir, cache_dir, pcd_path, yaml_path, pgm_path, meta_path


def test_add_erase_rect_line_and_stroke_undo_redo(tmp_path):
    _, _, _, yaml_path, _, _ = _create_cached_bundle(tmp_path)
    core = editor_mod.Map2DEditorCore(yaml_path)

    assert core.width == 80
    assert core.height == 60
    assert core.occupied_cell_count() == 25
    initial_grid = core.grid_pgm.copy()

    # Multi-segment freehand brush stroke adding black obstacles should commit as ONE undo step.
    core.begin_stroke('stroke_1', label='brush:occupied')
    p1 = core.apply_brush_segment(-0.5, -0.5, 0.0, -0.5, radius_m=0.15, mode='occupied', stroke_id='stroke_1')
    p2 = core.apply_brush_segment(0.0, -0.5, 0.5, -0.5, radius_m=0.15, mode='occupied', stroke_id='stroke_1')
    assert p1 is not None and p2 is not None
    assert core.end_stroke() is True
    assert len(core.undo_stack) == 1
    assert core.occupied_cell_count() > 25
    assert core.dirty is True

    # Straight line erasing the original obstacle block (cells x=20..24, y=10..14 -> world [-1.0..-0.75, -1.0..-0.75]).
    erase_patch = core.apply_line(-1.0, -0.88, -0.75, -0.88, radius_m=0.20, mode='free')
    assert erase_patch is not None
    assert np.all(core.grid_pgm[10:15, 20:25] == editor_mod.FREE_VAL)
    assert len(core.undo_stack) == 2

    # Rectangle setting unknown region.
    rect_patch = core.apply_rect(0.5, 0.5, 1.0, 1.0, mode='unknown')
    assert rect_patch is not None
    occ_patch = rect_patch[4]
    assert np.all(occ_patch == -1)
    assert len(core.undo_stack) == 3

    # Undo all 3 edits and confirm exact bit-for-bit restoration.
    assert core.undo() is not None
    assert core.undo() is not None
    assert core.undo() is not None
    assert core.undo() is None
    assert np.array_equal(core.grid_pgm, initial_grid)
    assert len(core.redo_stack) == 3

    # Redo first brush stroke.
    redo_patch = core.redo()
    assert redo_patch is not None
    assert core.occupied_cell_count() > 25


def test_save_preserves_cache_validity_creates_backup_and_restores(tmp_path):
    _, cache_dir, pcd_path, yaml_path, pgm_path, meta_path = _create_cached_bundle(tmp_path)
    original_bytes = pgm_path.read_bytes()

    core = editor_mod.Map2DEditorCore(yaml_path)
    assert core.apply_rect(0.0, 0.0, 0.5, 0.5, mode='occupied') is not None
    edited_occ = core.occupied_cell_count()
    assert edited_occ > 25

    save_info = core.save()
    assert core.dirty is False
    assert Path(save_info['backup_path']).is_file()
    assert Path(save_info['backup_path']).read_bytes() == original_bytes
    assert pgm_path.read_bytes() != original_bytes

    # Cache lookup must still succeed so Options 10/15/16/18/21/22 reuse the manually edited map!
    meta, found_pgm, found_yaml, reason = cache_mod.validate_cached_bundle(
        cache_dir=cache_dir,
        pcd_path=pcd_path,
        profile='option22',
        expected_params={
            'resolution': 0.05,
            'z_min': 0.17,
            'z_max': 2.2,
            'min_points': 1,
            'dilate': 2,
            'min_region_cells': 2,
            'observed_ground_only': True,
        },
    )
    assert reason is None
    assert meta is not None
    assert found_pgm == pgm_path
    assert found_yaml == yaml_path
    assert meta['grid']['occupied_cells'] == edited_occ
    assert meta['manual_edit']['edited'] is True
    assert 'manually_edited=yes' in cache_mod.format_summary(meta)

    # Reloading from disk reflects the edited obstacles.
    reloaded = editor_mod.Map2DEditorCore(yaml_path)
    assert reloaded.occupied_cell_count() == edited_occ

    # Restore original brings back the exact original occupancy and is undoable.
    assert reloaded.restore_original() is True
    assert reloaded.occupied_cell_count() == 25
    assert reloaded.dirty is True
    assert reloaded.undo() is not None
    assert reloaded.occupied_cell_count() == edited_occ


def test_option23_menu_and_launch_wiring(tmp_path):
    script_text = (REPO / 'scripts' / 'traymover.sh').read_text(encoding='utf-8')
    assert '23) Edit cached 2D map in RViz' in script_text
    assert '23) action_edit_2d_map ;;' in script_text

    rviz_text = (PKG / 'rviz' / 'map_editor.rviz').read_text(encoding='utf-8')
    assert 'traymover_robot_safety/MapEditorPanel' in rviz_text
    assert 'traymover_robot_safety/MapEditTool' in rviz_text
    assert 'Update Topic:' in rviz_text
    assert 'Value: /map_updates' in rviz_text

    launch_text = (PKG / 'launch' / 'map_editor.launch.py').read_text(encoding='utf-8')
    assert 'map_2d_editor_node.py' in launch_text
    assert 'map_editor.rviz' in launch_text

    # Dry-run action_edit_2d_map in bash with mocked spawn_in_terminal to verify selection & args.
    pcd_dir, cache_dir, pcd_path, yaml_path, _, _ = _create_cached_bundle(tmp_path)
    bash_harness = f"""
set -euo pipefail
source <(sed '$d' "{REPO / 'scripts' / 'traymover.sh'}")
FASTLIO_PCD_DIR="{pcd_dir}"
TRAYMOVER_2D_MAP_CACHE_DIR="{cache_dir}"
spawn_in_terminal() {{
    printf 'SPAWN_TITLE=%s\\nSPAWN_CMD=%s\\n' "$1" "$2"
}}
printf '1\\n' | action_edit_2d_map
"""
    proc = subprocess.run(
        ['bash', '-c', bash_harness],
        capture_output=True,
        text=True,
        check=True,
    )
    assert 'sample__option22_2d.yaml' in proc.stdout
    assert 'SPAWN_TITLE=traymover: edit 2D map' in proc.stdout
    assert 'ros2 launch traymover_robot_nav map_editor.launch.py' in proc.stdout
    assert f'map_yaml:={yaml_path}' in proc.stdout
    assert f'pcd_path:={pcd_path}' in proc.stdout
