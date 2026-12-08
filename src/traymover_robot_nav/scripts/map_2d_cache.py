#!/usr/bin/env python3
"""Persistent 2D map cache for FAST-LIO/3D PCD navigation maps.

Stores a validated per-PCD, per-profile bundle (.pgm, .yaml, .meta.json)
containing the generated 2D occupancy map alongside private metadata such as
ground-plane fitting angle/coefficients, floor height, generation parameters,
and source PCD fingerprint (size + mtime_ns).
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import yaml


SCHEMA_VERSION = 1


def cache_paths(cache_dir: Path, pcd_path: Path, profile: str):
    stem = pcd_path.stem
    prefix = cache_dir / f'{stem}__{profile}_2d'
    return (
        prefix.with_suffix('.pgm'),
        prefix.with_suffix('.yaml'),
        Path(f'{prefix}.meta.json'),
    )


def pcd_fingerprint(pcd_path: Path) -> dict:
    stat = pcd_path.stat()
    return {
        'name': pcd_path.name,
        'size_bytes': int(stat.st_size),
        'mtime_ns': int(stat.st_mtime_ns),
    }


def _float_equal(a, b, tol=1e-9) -> bool:
    try:
        fa = float(a)
        fb = float(b)
    except (TypeError, ValueError):
        return False
    return math.isfinite(fa) and math.isfinite(fb) and abs(fa - fb) <= tol


def expected_params_from_args(args) -> dict:
    return {
        'resolution': float(args.resolution),
        'z_min': float(args.z_min),
        'z_max': float(args.z_max),
        'min_points': int(args.min_points),
        'dilate': int(args.dilate),
        'min_region_cells': int(args.min_region_cells),
        'observed_ground_only': bool(args.observed_ground_only),
    }


def validate_cached_bundle(
    cache_dir: Path,
    pcd_path: Path,
    profile: str,
    expected_params: dict,
    required_z_reference: str = '',
):
    """Return (meta, pgm_path, yaml_path, reason_or_none)."""
    pgm_path, yaml_path, meta_path = cache_paths(cache_dir, pcd_path, profile)
    if not meta_path.is_file():
        return None, pgm_path, yaml_path, None
    if not yaml_path.is_file() or not pgm_path.is_file():
        return None, pgm_path, yaml_path, 'missing .yaml or .pgm file'
    if yaml_path.stat().st_size == 0 or pgm_path.stat().st_size == 0:
        return None, pgm_path, yaml_path, 'empty .yaml or .pgm file'

    try:
        meta = json.loads(meta_path.read_text(encoding='utf-8'))
    except Exception:
        return None, pgm_path, yaml_path, 'unreadable metadata JSON'

    if not isinstance(meta, dict) or meta.get('schema_version') != SCHEMA_VERSION:
        return None, pgm_path, yaml_path, 'incompatible metadata schema'
    if meta.get('profile') != profile:
        return None, pgm_path, yaml_path, 'profile mismatch'

    current_fp = pcd_fingerprint(pcd_path)
    saved_fp = meta.get('pcd')
    if not isinstance(saved_fp, dict):
        return None, pgm_path, yaml_path, 'missing PCD fingerprint'
    if (saved_fp.get('size_bytes') != current_fp['size_bytes']
            or saved_fp.get('mtime_ns') != current_fp['mtime_ns']):
        return None, pgm_path, yaml_path, 'source PCD file has changed'

    z_ref = meta.get('z_reference')
    if z_ref not in ('floor', 'plane', 'absolute'):
        return None, pgm_path, yaml_path, 'invalid z_reference in metadata'
    if required_z_reference and z_ref != required_z_reference:
        return None, pgm_path, yaml_path, f'z_reference mismatch ({z_ref} != {required_z_reference})'

    saved_params = meta.get('params')
    if not isinstance(saved_params, dict):
        return None, pgm_path, yaml_path, 'missing generation parameters'
    for key in ('resolution', 'z_min', 'z_max'):
        if not _float_equal(saved_params.get(key), expected_params[key]):
            return None, pgm_path, yaml_path, f'parameter {key} changed'
    for key in ('min_points', 'dilate', 'min_region_cells'):
        if saved_params.get(key) != expected_params[key]:
            return None, pgm_path, yaml_path, f'parameter {key} changed'
    if bool(saved_params.get('observed_ground_only', False)) != expected_params['observed_ground_only']:
        return None, pgm_path, yaml_path, 'parameter observed_ground_only changed'

    try:
        map_yaml = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    except Exception:
        return None, pgm_path, yaml_path, 'unreadable map YAML'
    if not isinstance(map_yaml, dict) or 'image' not in map_yaml:
        return None, pgm_path, yaml_path, 'invalid map YAML structure'

    return meta, pgm_path, yaml_path, None


def format_summary(meta: dict) -> str:
    parts = [f"profile={meta.get('profile', 'unknown')}",
             f"z_reference={meta.get('z_reference', 'unknown')}"]
    gp = meta.get('ground_plane')
    if isinstance(gp, dict) and 'tilt_deg' in gp:
        parts.append(f"ground_tilt={float(gp['tilt_deg']):.2f} deg")
    floor = meta.get('floor')
    if isinstance(floor, dict) and floor.get('z_m') is not None:
        parts.append(f"floor_z={float(floor['z_m']):.2f} m")
    manual_edit = meta.get('manual_edit')
    if isinstance(manual_edit, dict) and manual_edit.get('edited'):
        parts.append('manually_edited=yes')
    return ', '.join(parts)


def atomic_write_text(dest: Path, content: str):
    dest.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix='.tmp_', dir=str(dest.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(content)
        os.replace(tmp_path, dest)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise


def atomic_copy_file(src: Path, dest: Path):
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


def restore_to_runtime(cached_pgm: Path, cached_yaml: Path, runtime_prefix: Path):
    runtime_pgm = Path(f'{runtime_prefix}.pgm')
    runtime_yaml = Path(f'{runtime_prefix}.yaml')
    atomic_copy_file(cached_pgm, runtime_pgm)
    map_meta = yaml.safe_load(cached_yaml.read_text(encoding='utf-8'))
    map_meta['image'] = runtime_pgm.name
    atomic_write_text(
        runtime_yaml,
        yaml.safe_dump(map_meta, default_flow_style=None, sort_keys=False),
    )
    return runtime_pgm, runtime_yaml


def cmd_lookup(args) -> int:
    pcd_path = Path(args.pcd)
    cache_dir = Path(args.cache_dir)
    if not pcd_path.is_file():
        return 1
    meta, pgm_path, yaml_path, reason = validate_cached_bundle(
        cache_dir=cache_dir,
        pcd_path=pcd_path,
        profile=args.profile,
        expected_params=expected_params_from_args(args),
        required_z_reference=args.required_z_reference or '',
    )
    if meta is None:
        if reason:
            print(
                f'[traymover] Cached 2D map for {pcd_path.name} is outdated ({reason}); regenerating.',
                file=sys.stderr,
            )
        return 1

    if not args.check_only and args.runtime_prefix:
        restore_to_runtime(pgm_path, yaml_path, Path(args.runtime_prefix))

    print(f"z_reference={meta['z_reference']}")
    print(f'cache_yaml={yaml_path}')
    print(f'summary={format_summary(meta)}')
    return 0


def cmd_save(args) -> int:
    pcd_path = Path(args.pcd)
    cache_dir = Path(args.cache_dir)
    runtime_prefix = Path(args.runtime_prefix)
    runtime_pgm = Path(f'{runtime_prefix}.pgm')
    runtime_yaml = Path(f'{runtime_prefix}.yaml')

    if not pcd_path.is_file():
        print(f'[traymover] Cannot save 2D cache: missing PCD {pcd_path}', file=sys.stderr)
        return 1
    if not runtime_yaml.is_file() or not runtime_pgm.is_file():
        print(
            f'[traymover] Cannot save 2D cache: missing generated {runtime_yaml} or {runtime_pgm}',
            file=sys.stderr,
        )
        return 1

    private_meta = {}
    if args.meta_in:
        meta_in_path = Path(args.meta_in)
        if meta_in_path.is_file():
            try:
                loaded = json.loads(meta_in_path.read_text(encoding='utf-8'))
                if isinstance(loaded, dict):
                    private_meta = loaded
            except Exception:
                private_meta = {}

    cached_pgm, cached_yaml, cached_meta = cache_paths(cache_dir, pcd_path, args.profile)
    cache_dir.mkdir(parents=True, exist_ok=True)

    atomic_copy_file(runtime_pgm, cached_pgm)
    map_meta = yaml.safe_load(runtime_yaml.read_text(encoding='utf-8'))
    if not isinstance(map_meta, dict):
        print(f'[traymover] Cannot save 2D cache: invalid YAML {runtime_yaml}', file=sys.stderr)
        return 1
    map_meta['image'] = cached_pgm.name
    atomic_write_text(
        cached_yaml,
        yaml.safe_dump(map_meta, default_flow_style=None, sort_keys=False),
    )

    bundle_meta = {
        'schema_version': SCHEMA_VERSION,
        'profile': args.profile,
        'pcd': pcd_fingerprint(pcd_path),
        'z_reference': private_meta.get('z_reference', args.z_reference),
        'floor': private_meta.get('floor'),
        'ground_plane': private_meta.get('ground_plane'),
        'slab_z_bounds': private_meta.get('slab_z_bounds'),
        'grid': private_meta.get('grid'),
        'params': expected_params_from_args(args),
        'files': {
            'yaml': cached_yaml.name,
            'pgm': cached_pgm.name,
        },
        'created_at_utc': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
    }
    atomic_write_text(cached_meta, json.dumps(bundle_meta, indent=2, sort_keys=False) + '\n')

    print(f'cache_yaml={cached_yaml}')
    print(f'cache_meta={cached_meta}')
    print(f'summary={format_summary(bundle_meta)}')
    return 0


def add_common_args(parser):
    parser.add_argument('--pcd', required=True)
    parser.add_argument('--cache-dir', required=True)
    parser.add_argument('--profile', required=True)
    parser.add_argument('--runtime-prefix', default='')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--z-min', type=float, required=True)
    parser.add_argument('--z-max', type=float, required=True)
    parser.add_argument('--min-points', type=int, required=True)
    parser.add_argument('--dilate', type=int, required=True)
    parser.add_argument('--min-region-cells', type=int, required=True)
    parser.add_argument('--observed-ground-only', action='store_true')


def main():
    parser = argparse.ArgumentParser(description='Manage persistent 2D maps generated from PCDs.')
    sub = parser.add_subparsers(dest='command', required=True)

    p_lookup = sub.add_parser('lookup')
    add_common_args(p_lookup)
    p_lookup.add_argument('--check-only', action='store_true')
    p_lookup.add_argument('--required-z-reference', default='')

    p_save = sub.add_parser('save')
    add_common_args(p_save)
    p_save.add_argument('--z-reference', required=True, choices=('floor', 'plane', 'absolute'))
    p_save.add_argument('--meta-in', default='')

    args = parser.parse_args()
    if args.command == 'lookup':
        raise SystemExit(cmd_lookup(args))
    if args.command == 'save':
        raise SystemExit(cmd_save(args))


if __name__ == '__main__':
    main()
