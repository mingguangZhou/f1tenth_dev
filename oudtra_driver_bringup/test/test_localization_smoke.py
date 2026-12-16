"""Input and isolation contracts for the opt-in integration check."""
import importlib.util
import math
from pathlib import Path
import shutil
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
SPEC = importlib.util.spec_from_file_location('smoke', ROOT / 'scripts/run_localization_smoke.py')
SMOKE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SMOKE)


def test_initial_pose_offsets_are_additive_without_truth_subscription():
    assert SMOKE.initial_pose({'sx': 1, 'sy': 2, 'stheta': .5}, (.1, -.2, .3)) == [1.1, 1.8, .8]


@pytest.mark.parametrize('value', [math.inf, -math.inf, math.nan])
def test_nonfinite_initialization_rejected(value):
    with pytest.raises(ValueError):
        SMOKE.initial_pose({'sx': 1, 'sy': 2, 'stheta': 0}, (value, 0, 0))


def test_evaluation_profile_preserves_health_and_isolates_truth():
    profile_path = ROOT / 'config/localization_eval_sim.yaml'
    assert not (ROOT / 'config/localization_eval.yaml').exists()
    profile = yaml.safe_load(profile_path.read_text())
    lower = profile['lower_safety_controller']['ros__parameters']
    assert lower['enable_sim_reverse_swept_gate'] is False
    assert lower['reverse_swept_agent_status_topic'] != '/simulator/agent_status'
    assert lower['odom_topic'] == '/pf/pose/odom'
    assert profile['drive_arbitrator']['ros__parameters']['require_pf_health'] is True
    assert all(node['ros__parameters']['use_sim_time'] is False for node in profile.values())
    text = profile_path.read_text().lower()
    assert 'ifac' not in text
    assert 'map_path' not in text
    assert 'raceline_csv_path' not in text
    assert 'raceline_points_optimized' not in text


def _track_fixture(tmp_path):
    image = tmp_path / 'track.png'
    image.write_bytes(b'fixture-map')
    map_yaml = tmp_path / 'track.yaml'
    map_yaml.write_text(
        'image: track.png\nresolution: 0.05\norigin: [0, 0, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    sim = tmp_path / 'sim.yaml'
    sim.write_text(
        'bridge:\n  ros__parameters:\n    map_path: "{}"\n'
        '    map_img_ext: ".png"\n    sx: 1.0\n    sy: 2.0\n    stheta: 0.5\n'.format(
            tmp_path / 'track'))
    raceline = tmp_path / 'raceline.csv'
    raceline.write_text('index,x,y,yaw\n0,0,0,0\n1,1,0,0\n')
    localize = tmp_path / 'localize.yaml'
    localize.write_text('particle_filter:\n  ros__parameters: {}\n')
    return sim, map_yaml, raceline, localize


def test_explicit_track_preflight_and_provenance_are_deterministic(tmp_path):
    inputs = _track_fixture(tmp_path)
    first = SMOKE.validate_track_inputs('test-track', *inputs[:3], 'csv', inputs[3])
    second = SMOKE.validate_track_inputs('test-track', *inputs[:3], 'csv', inputs[3])
    assert first == second
    assert first['scenario_id'] == 'test-track'
    assert first['raceline_direction'] == 'csv'
    assert set(first['assets']) == {
        'simulator_config', 'pf_map_yaml', 'raceline_csv', 'localize_config',
        'simulator_map_yaml', 'simulator_map_image', 'pf_map_image'}
    assert all(set(value) == {'path', 'sha256'} for value in first['assets'].values())


def test_mismatched_simulator_and_pf_maps_are_rejected(tmp_path):
    sim, map_yaml, raceline, localize = _track_fixture(tmp_path)
    other = tmp_path / 'other'
    other.mkdir()
    other_image = other / 'track.png'
    other_image.write_bytes(b'different-map')
    other_map = other / 'track.yaml'
    shutil.copyfile(map_yaml, other_map)
    with pytest.raises(ValueError, match='different maps'):
        SMOKE.validate_track_inputs(
            'test-track', sim, other_map, raceline, 'csv', localize)


@pytest.mark.parametrize('missing_index, expected', [
    (0, 'simulator_config does not exist'),
    (1, 'pf_map_yaml does not exist'),
    (2, 'raceline_csv does not exist'),
    (3, 'localize_config does not exist'),
])
def test_missing_explicit_track_input_fails_clearly(tmp_path, missing_index, expected):
    inputs = list(_track_fixture(tmp_path))
    inputs[missing_index].unlink()
    with pytest.raises(ValueError, match=expected):
        SMOKE.validate_track_inputs('test-track', *inputs[:3], 'csv', inputs[3])


def test_missing_map_image_and_bad_raceline_fail_clearly(tmp_path):
    sim, map_yaml, raceline, localize = _track_fixture(tmp_path)
    (tmp_path / 'track.png').unlink()
    with pytest.raises(ValueError, match='simulator map image does not exist'):
        SMOKE.validate_track_inputs('test-track', sim, map_yaml, raceline, 'csv', localize)
    (tmp_path / 'track.png').write_bytes(b'fixture-map')
    raceline.write_text('index,yaw\n0,0\n')
    with pytest.raises(ValueError, match='requires x and y columns'):
        SMOKE.validate_track_inputs('test-track', sim, map_yaml, raceline, 'csv', localize)


def test_explicit_pf_and_pnc_arguments_are_forwarded(tmp_path):
    localize = tmp_path / 'localize.yaml'
    map_yaml = tmp_path / 'map.yaml'
    raceline = tmp_path / 'raceline.csv'
    overlay = tmp_path / 'localization_eval_sim.yaml'
    pf = SMOKE.pf_launch_arguments(localize, map_yaml, overlay)
    pnc = SMOKE.pnc_launch_arguments(raceline, 'reverse', overlay)
    assert pf == ['localize_config:=' + str(localize), 'map_yaml:=' + str(map_yaml),
                  'parameter_overlay:=' + str(overlay)]
    assert 'raceline_csv_path:=' + str(raceline) in pnc
    assert 'raceline_direction:=reverse' in pnc
    assert sum(str(overlay) in value for value in pnc) == 4


def test_passive_timing_summary_reports_rate_jitter_and_age():
    samples = [(1000000000, 2.0), (1010000000, 3.0),
               (1030000000, 4.0)]
    summary = SMOKE.summarize_observer_timing(samples, 0.04)
    assert summary['count'] == 3
    assert summary['rate_hz'] == 75
    assert summary['interarrival_ms'] == {'p50': 15, 'p95': 19.5, 'max': 20}
    assert summary['source_to_observer_age_ms'] == {'p50': 3, 'p95': 3.9, 'max': 4}
    assert SMOKE.summarize_observer_timing([], 1)['interarrival_ms'] is None


def test_opt_in_speed_profile_preserves_localization_contract(tmp_path):
    base = ROOT / 'config/localization_eval_sim.yaml'
    original = yaml.safe_load(base.read_text())
    merged = SMOKE.speed_profile_overlay(base, ROOT / 'config/comparison_speed_limits.yaml')
    assert merged['/**']['ros__parameters'] == {
        'command_speed_min_mps': .5, 'command_speed_max_mps': 2.0}
    assert merged['lower_safety_controller']['ros__parameters']['absolute_speed_limit_mps'] == 2.0
    for node, block in original.items():
        for key, value in block['ros__parameters'].items():
            assert merged[node]['ros__parameters'][key] == value
    assert merged == SMOKE.speed_profile_overlay(base, ROOT / 'config/comparison_speed_limits.yaml')
    assert '/**' not in original


@pytest.mark.parametrize('change', ['unsafe_parameter', 'mismatched_cap', 'nonfinite'])
def test_invalid_speed_profile_rejected_before_launch(tmp_path, change):
    profile = yaml.safe_load((ROOT / 'config/comparison_speed_limits.yaml').read_text())
    lower = profile['lower_safety_controller']['ros__parameters']
    if change == 'unsafe_parameter':
        lower['enable_sim_reverse_swept_gate'] = True
    elif change == 'mismatched_cap':
        lower['absolute_speed_limit_mps'] = 3.0
    else:
        profile['/**']['ros__parameters']['command_speed_max_mps'] = math.nan
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(profile))
    with pytest.raises(ValueError):
        SMOKE.speed_profile_overlay(ROOT / 'config/localization_eval_sim.yaml', path)


def test_manual_overlay_and_runner_share_exact_effective_settings(tmp_path):
    from prepare_localization_overlay import write_overlay
    base = ROOT / 'config/localization_eval_sim.yaml'
    speed = ROOT / 'config/comparison_speed_limits.yaml'
    output = tmp_path / 'manual' / 'overlay.yaml'
    result = write_overlay(base, speed, output)
    assert result['result'] == 'PASS'
    assert yaml.safe_load(output.read_text()) == SMOKE.speed_profile_overlay(base, speed)
    evidence = yaml.safe_load(output.with_suffix('.provenance.yaml').read_text())
    assert evidence['output']['sha256'] == SMOKE._sha256(output)
    assert evidence['sources']['speed_profile']['sha256'] == SMOKE._sha256(speed)
    original = output.read_bytes()
    with pytest.raises(ValueError, match='already exists'):
        write_overlay(base, speed, output)
    assert output.read_bytes() == original


@pytest.mark.parametrize('direction', ['csv', 'reverse'])
def test_lap_observer_requires_five_full_signed_traversals(tmp_path, direction):
    route = [(0, 0), (2, 0), (2, 2), (0, 2)]
    csv_path = tmp_path / 'loop.csv'
    csv_path.write_text('x,y\n' + ''.join(f'{x},{y}\n' for x, y in route + route[:1]))
    observer = SMOKE.LapObserver(csv_path, direction)
    if direction == 'reverse':
        route = route[::-1]
    # Start off the CSV seam, then back up across it. Neither a seam crossing
    # nor recovering the backward distance counts as a complete lap.
    route = route[1:] + route[:1]
    xy = route[0]
    observer.update(xy, 10.)
    observer.update(tuple(a + (b - a) * .125 for a, b in zip(xy, route[-1])), 10.1)
    observer.update(xy, 10.2)
    assert not observer.events
    assert observer.progress == pytest.approx(0.)
    step = 0
    for lap in range(5):
        for start, end in zip(route, route[1:] + route[:1]):
            for sample in range(1, 9):
                step += 1
                xy = tuple(a + (b - a) * sample / 8 for a, b in zip(start, end))
                observer.update(xy, 10.2 + .1 * step)
                if step % 32:
                    assert len(observer.events) == lap
        assert len(observer.events) == lap + 1
        assert observer.events[-1]['net_progress_m'] == pytest.approx(8 * (lap + 1))


@pytest.mark.parametrize(('xy', 'stamp', 'reason'), [
    ((2, 0), 10.01, 'Discontinuous'),
    ((0, 0), 10.6, 'Discontinuous'),
    ((0, 0), 9.9, 'Discontinuous'),
    ((10, 10), 10.1, 'more than 1 m'),
])
def test_lap_observer_rejects_unverified_progress(tmp_path, xy, stamp, reason):
    csv_path = tmp_path / 'loop.csv'
    csv_path.write_text('x,y\n0,0\n2,0\n2,2\n0,2\n')
    observer = SMOKE.LapObserver(csv_path, 'csv')
    observer.update((0, 0), 10.)
    with pytest.raises(RuntimeError, match=reason):
        observer.update(xy, stamp)
    assert not observer.events


def test_deformation_session_changes_only_verified_gym_map(tmp_path, monkeypatch):
    centerline = ROOT.parent / 'centerline_tools'
    monkeypatch.syspath_prepend(str(centerline))
    from boundary_deformation_workbench import IFAC, ORIGINAL_MAP, Deformation, TrackMap, save_preview
    from centerline_tools.boundary_deformation import export_session

    reference = IFAC / 'raceline_points_optimized.csv'
    base = tmp_path / 'sim_ifac_roboracer.yaml'
    parameters = {'map_path': str(ORIGINAL_MAP.with_suffix('')), 'map_img_ext': '.png',
                  'sx': 1., 'sy': 2., 'stheta': .5}
    base.write_text(yaml.safe_dump({'bridge': {'ros__parameters': parameters}}))
    localize = tmp_path / 'localize.yaml'
    localize.write_text('{}')
    track_map = TrackMap(ORIGINAL_MAP, IFAC / 'centerline_points_smooth.csv', reference)
    edits = (Deformation('first', 'outer', 15.5, 16., 16.5, 'inward', .10),
             Deformation('second', 'inner', 27., 28., 29., 'outward', .15))
    session = export_session(track_map, edits, tmp_path / 'export', save_preview)

    def inputs():
        return SMOKE.validate_track_inputs('ifac_roboracer', base, ORIGINAL_MAP, reference,
                                           'csv', localize)

    track = inputs()
    effective = SMOKE.select_deformed_gym_map(track, session, tmp_path)
    assert track['deformation']['ids'] == ['first', 'second']
    assert track['assets']['pf_map_yaml']['path'] == str(ORIGINAL_MAP)
    assert track['assets']['simulator_map_image']['sha256'] != track['assets']['pf_map_image']['sha256']
    resolved = yaml.safe_load(effective.read_text())['bridge']['ros__parameters']
    assert resolved == dict(parameters, map_path=str(session.with_name('deformed_map')))
    with pytest.raises(ValueError, match='different maps'):
        SMOKE.validate_track_inputs('ifac_roboracer', effective, ORIGINAL_MAP, reference,
                                    'csv', localize)

    wrong_track = inputs()
    wrong_track['assets']['raceline_csv']['sha256'] = 'another-raceline'
    with pytest.raises(ValueError, match='raceline does not match'):
        SMOKE.select_deformed_gym_map(wrong_track, session, tmp_path)
    map_image = session.with_name('deformed_map.png')
    original_image = map_image.read_bytes()
    map_image.write_bytes(ORIGINAL_MAP.with_suffix('.png').read_bytes())
    with pytest.raises(ValueError, match='has changed'):
        SMOKE.select_deformed_gym_map(inputs(), session, tmp_path)
    map_image.write_bytes(original_image)
    map_yaml = session.with_name('deformed_map.yaml')
    changed = yaml.safe_load(map_yaml.read_text())
    changed['resolution'] *= 2
    map_yaml.write_text(yaml.safe_dump(changed))
    with pytest.raises(ValueError, match='has changed'):
        SMOKE.select_deformed_gym_map(inputs(), session, tmp_path)
    # A rewritten manifest hash must not bypass geometry validation.
    raw = yaml.safe_load(session.read_text())
    raw['outputs'][map_yaml.name] = SMOKE._sha256(map_yaml)
    session.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='preserve original geometry'):
        SMOKE.select_deformed_gym_map(inputs(), session, tmp_path)
