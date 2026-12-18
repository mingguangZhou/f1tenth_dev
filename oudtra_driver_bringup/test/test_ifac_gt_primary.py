"""Contracts for the isolated IFAC configuration and Foxy recorder setup."""
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'oudtra_driver_bringup/scripts'))
from run_ifac_gt_primary import DRIVE, PATH, configure, recording_qos, write_rviz_config


def test_gt_overlay_preserves_primary_settings(tmp_path, monkeypatch):
    cfg = ROOT / 'f1tenth_gym_ros/config/sim_ifac_roboracer.yaml'
    base = yaml.safe_load(cfg.read_text())['bridge']['ros__parameters']
    monkeypatch.setattr('run_ifac_gt_primary.validate_track_inputs', lambda *args: {})
    files, _ = configure(ROOT, tmp_path, None)
    bridge = yaml.safe_load(files['bridge'].read_text())['bridge']['ros__parameters']
    assert bridge == dict(base, ego_drive_topic=DRIVE, kb_teleop=False)
    overlay = yaml.safe_load(files['path_overlay'].read_text())
    assert set(overlay) == {'/**', 'path_generator', 'local_trajectory_planner', 'path_following_v2'}
    assert overlay['/**']['ros__parameters']['command_speed_max_mps'] == 3.
    follower = overlay['path_following_v2']['ros__parameters']
    assert follower['drive_topic'] == DRIVE
    assert follower['use_sim_time'] is False
    assert follower['robot_frame'] == 'ego_racecar/base_link'


def test_foxy_recorder_profiles_include_history_and_depth():
    qos = recording_qos()
    assert set(qos) == {'/map', '/raceline_path', '/tf_static'}
    assert all(profile == dict(durability='transient_local', reliability='reliable',
                               history='keep_last', depth=1) for profile in qos.values())


def test_gt_rviz_displays_the_path_the_follower_uses(tmp_path):
    template = ROOT / 'f1tenth_gym_ros/launch/gym_bridge.rviz'
    config = yaml.safe_load(write_rviz_config(template, tmp_path / 'gt.rviz').read_text())
    manager = config['Visualization Manager']
    original = yaml.safe_load(template.read_text())['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    before, after = original['Displays'], manager['Displays']
    updated = [(old, new) for old, new in zip(before, after) if old != new]
    assert len(before) == len(after)
    [(old, new)] = updated
    assert old['Topic']['Value'] == '/drive_arbitration_v2/ultimate_chosen_local_trajectory'
    assert new['Topic']['Value'] == PATH
    assert new['Class'] == 'rviz_default_plugins/Path'
    assert new['Enabled']
