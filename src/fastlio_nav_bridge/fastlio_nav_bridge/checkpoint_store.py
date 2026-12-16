"""Durable simulation checkpoints. No ROS objects or old timestamps are replayed."""
import hashlib
import json
import math
import os
import shutil
from pathlib import Path
import struct
import sys
import time
import uuid


def digest(data):
    return hashlib.sha256(data).hexdigest()


def world_fingerprint(path):
    return digest(Path(path).read_bytes())


def full_octomap_file(data, resolution):
    """Octree full format: float log odds + child mask, recursively, per node."""
    if sys.byteorder != 'little' or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Unsupported OctoMap platform/resolution')
    if not data or len(data) % 5:
        raise ValueError('Truncated full OcTree')
    stack = [0]
    offset = 0
    while stack:
        depth = stack.pop()
        if offset + 5 > len(data) or depth > 16:
            raise ValueError('Invalid OcTree structure')
        value, children = struct.unpack_from('<fB', data, offset)
        if not math.isfinite(value):
            raise ValueError('Invalid OcTree log odds')
        offset += 5
        stack.extend([depth + 1] * children.bit_count())
    if offset != len(data):
        raise ValueError('Trailing OcTree data')
    header = ('# Octomap OcTree file\nid OcTree\nsize %d\nres %.17g\ndata\n'
              % (len(data) // 5, resolution)).encode('ascii')
    return header + data


def _write(path, data):
    with path.open('xb') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


def _sync_dir(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def save_checkpoint(root, state, files):
    root = Path(root).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    name = 'generation-%d-%s' % (time.time_ns(), uuid.uuid4().hex[:8])
    staging = root / ('.' + name)
    staging.mkdir()
    for filename, data in files.items():
        if Path(filename).name != filename:
            raise ValueError('Checkpoint file must be a basename')
        _write(staging / filename, data)
    if 'active_floor_z' in state.get('floor', {}):
        floor = state['floor']
        state = dict(state, floor=dict(
            floor, active_floor_z_hex=float(floor['active_floor_z']).hex()))
    manifest = dict(state, schema=1,
                    files={k: digest(v) for k, v in files.items()})
    _write(staging / 'state.json', json.dumps(manifest, allow_nan=False,
                                              indent=2).encode())
    _sync_dir(staging)
    os.replace(staging, root / name)
    _sync_dir(root)
    pointer = root / ('.LATEST-' + uuid.uuid4().hex)
    _write(pointer, (name + '\n').encode())
    os.replace(pointer, root / 'LATEST')
    _sync_dir(root)
    # Keep the last three committed generations, including two rollback copies.
    for old in sorted(root.glob('generation-*'), reverse=True)[3:]:
        if old.is_dir() and not old.is_symlink() and old.parent.resolve() == root:
            shutil.rmtree(old)
    return root / name


def _floor_schema(grid):
    """Match the bitwise C++ floorSchemaDigest, including float32 resolution."""
    info = grid.info
    p, q = info.origin.position, info.origin.orientation
    words = [*grid.header.frame_id.encode(), info.width, info.height]
    for value in (struct.unpack('<f', struct.pack('<f', info.resolution))[0],
                  p.x, p.y, p.z, q.x, q.y, q.z, q.w):
        words.append(struct.unpack('<Q', struct.pack('<d', value))[0])
    result = 1469598103934665603
    for word in words:
        result = ((result ^ word) * 1099511628211) & ((1 << 64) - 1)
    return result


def _archived_records(directory, state):
    task = state.get('floor', {}).get('task_id')
    if not task:
        return
    for name, checksum in state['files'].items():
        if not name.startswith(f'go2-ingress-{task}_') or not name.endswith('.cdr'):
            continue
        path = directory / name
        if Path(name).name != name or path.is_symlink():
            raise ValueError('Invalid ingress record path')
        data = path.read_bytes()
        if digest(data) != checksum:
            raise ValueError('Checksum mismatch: ' + name)
        yield name, data


def restore_floor_state(path):
    """Recover legacy precision only from an authenticated same-session grid."""
    path = Path(path)
    state = json.loads(path.read_text())
    floor = state['floor']
    z = float(floor['active_floor_z'])
    if not math.isfinite(z):
        raise ValueError('Non-finite floor height')
    if 'active_floor_z_hex' in floor:
        if z.hex() != floor['active_floor_z_hex']:
            raise ValueError('Floor height bit mismatch')
        return floor
    session = floor.get('floor_session_id')
    if not session or 'stair_history' in floor:
        return floor
    from frontier_exploration_ros2.msg import FloorMapSnapshot
    from rclpy.serialization import deserialize_message
    identities = set()
    task = floor['task_id']
    for name, data in _archived_records(path.parent, state):
        if name.endswith('_reviews.cdr'):
            continue
        _, header, _, payload = data.split(b'\n', 3)
        fields = header.split()
        if fields[0] != b'GO2_FLOOR_INGRESS_2' or int(fields[-1]) != len(payload):
            raise ValueError('Invalid archived ingress header')
        snapshot = deserialize_message(payload, FloorMapSnapshot)
        if snapshot.task_id != task:
            raise ValueError('Ingress task mismatch')
        if snapshot.floor_session_id != session:
            continue
        grid = snapshot.floor_map
        schema = _floor_schema(grid)
        height = grid.info.origin.position.z
        if (not math.isfinite(height) or schema != int(fields[1]) or
                not name.startswith(f'go2-ingress-{task}_{schema}_')):
            raise ValueError('Invalid archived floor identity')
        identities.add((schema, height.hex()))
    if len(identities) > 1:
        raise ValueError('Conflicting same-session floor identities')
    if identities:
        exact = float.fromhex(identities.pop()[1])
        floor['active_floor_z'] = exact
        # The active floor is appended last on each successful ascent.
        if floor.get('visited_floors') and floor['visited_floors'][-1] == z:
            floor['visited_floors'][-1] = exact
    return floor


def restore_ingress_files(root, directory, state):
    """Pin records before rotation, never overwrite live review progress."""
    root = Path(root)
    for name, data in _archived_records(directory, state):
        target = root / name
        if target.is_symlink():
            raise ValueError('Symlink in live ingress store')
        if target.exists():
            if not name.endswith('_reviews.cdr') and target.read_bytes() != data:
                raise ValueError('Conflicting immutable witness: ' + name)
            continue
        staging = root / ('.ingress-' + uuid.uuid4().hex)
        try:
            _write(staging, data)
            os.link(staging, target)
        finally:
            staging.unlink(missing_ok=True)
    if state.get('floor', {}).get('task_id'):
        _sync_dir(root)


def collect_ingress_witnesses(root, resume_path, task):
    """Return immutable ingress evidence belonging to this checkpoint's task."""
    if not task or len(task) > 80:
        return {}
    if not all(c.isascii() and (c.isalnum() or c == '-') for c in task):
        return {}
    # Read the small mutable review files before enumerating immutable
    # witnesses, so a concurrent commit cannot leave a dangling reference.
    directories = [Path(root)]
    if resume_path:
        directories.append(Path(resume_path).parent)
    records = {}
    for directory in directories:
        pattern = f'go2-ingress-{task}_'
        progress = list(directory.glob(pattern + '*_reviews.cdr'))
        for witness in progress:
            if witness.name in records or witness.is_symlink() or not witness.is_file():
                continue
            records[witness.name] = witness.read_bytes()
        for witness in directory.glob(pattern + '*.cdr'):
            if (witness.name.endswith('_reviews.cdr') or witness.name in records or
                    witness.is_symlink() or not witness.is_file()):
                continue
            records[witness.name] = witness.read_bytes()
    return records


def load_checkpoint(root, expected_world=None):
    root = Path(root).expanduser().resolve()
    preferred = (root / 'LATEST').read_text().strip() if (root / 'LATEST').exists() else ''
    names = sorted((p.name for p in root.glob('generation-*') if p.is_dir()), reverse=True)
    if preferred in names:
        names.remove(preferred)
        names.insert(0, preferred)
    errors = []
    for name in names:
        try:
            directory = root / name
            state = json.loads((directory / 'state.json').read_text())
            if state.get('schema') != 1 or 'map.ot' not in state.get('files', {}):
                raise ValueError('Unsupported checkpoint format')
            for filename, checksum in state['files'].items():
                if Path(filename).name != filename:
                    raise ValueError('Invalid file path')
                if digest((directory / filename).read_bytes()) != checksum:
                    raise ValueError('Checksum mismatch: ' + filename)
            if expected_world is not None and state['world_sha256'] != expected_world:
                raise ValueError('Checkpoint belongs to a different world')
            for key in ('map_body', 'world_body'):
                p, q = state[key]
                if len(p) != 3 or len(q) != 4 or not all(math.isfinite(x) for x in p + q):
                    raise ValueError('Invalid saved pose')
                if abs(sum(v*v for v in q) - 1) > 0.01:
                    raise ValueError('Invalid saved quaternion')
            return directory, state
        except (OSError, ValueError, KeyError, TypeError) as error:
            errors.append(name + ': ' + str(error))
    raise ValueError('No valid checkpoint: ' + '; '.join(errors[-3:]))
