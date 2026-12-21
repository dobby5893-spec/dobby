import json
import struct

import pytest
from fastlio_nav_bridge.checkpoint_store import (
    _floor_schema, collect_ingress_witnesses, full_octomap_file, load_checkpoint,
    restore_floor_state, restore_ingress_files, save_checkpoint,
)


def state(world='world-a'):
    return dict(world_sha256=world, map_body=[[1., 2., .2], [0., 0., 0., 1.]],
                world_body=[[1., 2., .2], [0., 0., 0., 1.]])


def test_full_map_preserves_free_probability_and_tree_structure():
    raw = struct.pack('<fBfBfB', 0.3, 3, -1.7, 0, 2.1, 0)
    data = full_octomap_file(raw, .05)
    assert b'size 3\n' in data
    assert data.split(b'data\n', 1)[1] == raw
    with pytest.raises(ValueError):
        full_octomap_file(raw[:-1], .05)
    with pytest.raises(ValueError):
        full_octomap_file(raw[:5], .05)


def test_restart_loads_last_committed_generation_and_rejects_wrong_world(tmp_path):
    directory = save_checkpoint(tmp_path, state(), {'map.ot': b'fullmap'})
    loaded, metadata = load_checkpoint(tmp_path, 'world-a')
    assert loaded == directory
    assert metadata['map_body'][0] == [1., 2., .2]
    with pytest.raises(ValueError, match='different world'):
        load_checkpoint(tmp_path, 'world-b')


def test_interrupted_save_and_corrupt_latest_fall_back_to_valid_map(tmp_path):
    previous = save_checkpoint(tmp_path, state(), {'map.ot': b'previous'})
    current = save_checkpoint(tmp_path, state(), {'map.ot': b'current'})
    (tmp_path/'.generation-interrupted').mkdir()
    (current/'map.ot').write_bytes(b'corrupted')
    assert load_checkpoint(tmp_path)[0] == previous


def test_retention_is_bounded_and_keeps_two_rollback_copies(tmp_path):
    for i in range(5):
        save_checkpoint(tmp_path, state(), {'map.ot': str(i).encode()})
    assert len(list(tmp_path.glob('generation-*'))) == 3
    assert (load_checkpoint(tmp_path)[0]/'map.ot').read_bytes() == b'4'


def test_invalid_pose_and_traversal_are_rejected(tmp_path):
    bad = state()
    bad['map_body'][1] = [0, 0, 0, 0]
    save_checkpoint(tmp_path, bad, {'map.ot': b'bad'})
    with pytest.raises(ValueError, match='quaternion'):
        load_checkpoint(tmp_path)
    with pytest.raises(ValueError):
        save_checkpoint(tmp_path, state(), {'../outside': b'bad'})


def test_restored_checkpoint_carries_only_atomic_ingress_records_for_its_task(tmp_path):
    """Records survive repeated snapshots and remain isolated by task identifier."""
    current = tmp_path / 'new-run'
    current.mkdir()
    archived = tmp_path / 'old-run'
    archived.mkdir()
    old = 'go2-ingress-original-task_1_10.cdr'
    new = 'go2-ingress-original-task_1_11.cdr'
    (archived / old).write_bytes(b'original evidence')
    (current / new).write_bytes(b'additional evidence')
    (current / 'go2-ingress-other-task_1_12.cdr').write_bytes(b'other task')
    (current / 'go2-ingress-original-task_1_13.cdr.tmp').write_bytes(b'incomplete')
    assert collect_ingress_witnesses(current, archived / 'state.json', 'original-task') == {
        old: b'original evidence', new: b'additional evidence',
    }
    assert collect_ingress_witnesses(current, archived / 'state.json', 'new-task') == {}


def test_exact_floor_identity_and_rotation(tmp_path):
    """Keep old immutable snapshots and newer live progress beyond retention."""
    from frontier_exploration_ros2.msg import FloorMapSnapshot
    from rclpy.serialization import serialize_message
    msg = FloorMapSnapshot()
    msg.task_id, msg.floor_session_id = 'task', 'visit'
    grid = msg.floor_map
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 30, 20, .05
    exact = -0.1829329404390185
    grid.info.origin.position.z = exact
    schema = _floor_schema(grid)
    payload = serialize_message(msg)
    grid.info.origin.position.z = round(exact, 6)
    assert _floor_schema(grid) != schema
    prefix = f'go2-ingress-task_{schema}_'
    header = f'0\nGO2_FLOOR_INGRESS_2 {schema} {len(payload)}\n0\n'.encode()
    originals = {prefix + f'provisional_{i}.cdr': header + payload for i in range(22)}
    review = prefix + 'reviews.cdr'
    first = save_checkpoint(tmp_path, state(), {
        **originals, review: b'initial', 'map.ot': b'map'})
    path = first / 'state.json'
    metadata = json.loads(path.read_text())
    metadata['floor'] = dict(task_id='task', floor_session_id='visit',
                             active_floor_z=round(exact, 6), visited_floors=[round(exact, 6)])
    path.write_text(json.dumps(metadata))
    floor = restore_floor_state(path)
    assert floor['active_floor_z'].hex() == exact.hex()
    assert floor['visited_floors'] == [exact]
    restore_ingress_files(tmp_path, first, metadata)
    progress = tmp_path / review
    for i in range(5):
        progress.write_bytes(str(i).encode())
        files = collect_ingress_witnesses(tmp_path, path, 'task')
        data = {**files, 'map.ot': b'm'}
        saved = save_checkpoint(tmp_path, dict(state(), floor=floor), data)
        assert load_checkpoint(tmp_path)[0] == saved
        assert (saved / review).read_bytes() == str(i).encode()
        assert all((saved / k).read_bytes() == v for k, v in originals.items())
        restored = restore_floor_state(saved / 'state.json')
        assert restored == dict(floor, active_floor_z_hex=exact.hex())
    assert not first.exists()
    saved_path = saved / 'state.json'
    bad = json.loads(saved_path.read_text())
    bad['floor']['active_floor_z'] = round(exact, 6)
    saved_path.write_text(json.dumps(bad))
    with pytest.raises(ValueError, match='bit mismatch'):
        restore_floor_state(saved_path)


def test_final_snapshot_survives_restart_and_four_rotations(tmp_path):
    """Storage contract only. The Explorer integration test verifies physical proofs."""
    import hashlib
    from frontier_exploration_ros2.msg import FloorMapSnapshot
    from rclpy.serialization import deserialize_message, serialize_message
    msg = FloorMapSnapshot()
    msg.task_id, msg.floor_session_id = 'task', 'session'
    msg.octomap_generation = 7
    grid = msg.floor_map
    grid.info.width, grid.info.height, grid.info.resolution = 50, 20, .1
    prefix = f'go2-ingress-task_{_floor_schema(grid)}_'
    final = prefix + 'final_21.cdr'
    review = prefix + 'reviews.cdr'
    payload = serialize_message(msg)
    records = {prefix + f'provisional_{i}.cdr': payload for i in range(21)}
    records.update({final: payload, review: ('20 1\n' + final).encode()})
    digest = hashlib.sha256(payload).hexdigest()
    metadata = dict(state(), floor=dict(task_id='task', active_floor_z=0.))
    first = save_checkpoint(tmp_path, metadata, dict(records, **{'map.ot': b'm'}))
    restore_ingress_files(tmp_path, first, json.loads((first / 'state.json').read_text()))
    for _ in range(4):
        entries = collect_ingress_witnesses(tmp_path, None, 'task')
        latest = save_checkpoint(tmp_path, metadata, dict(entries, **{'map.ot': b'm'}))
        assert load_checkpoint(tmp_path)[0] == latest
        assert (latest / review).read_bytes() == records[review]
        raw = (latest / final).read_bytes()
        assert hashlib.sha256(raw).hexdigest() == digest
        assert deserialize_message(raw, FloorMapSnapshot).octomap_generation == 7
    assert not first.exists()
