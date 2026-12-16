"""Evidence compatibility is required for numerical deltas, not just matching names."""
import importlib.util
import json
from pathlib import Path

import pytest

SPEC = importlib.util.spec_from_file_location('comparison', Path(__file__).resolve().parents[1] / 'scripts/compare_localization_runs.py')
C = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(C)


def fixture(root, value, platform='sim'):
    root.mkdir()
    report = {'schema_version': 2, 'analysis_status': 'PASS', 'title': root.name, 'platform': platform,
              'identity': dict(scenario_id='same', reference_sha256='ref', algorithm_id='alg', algorithm_config_sha256='cfg'),
              'settings': {'window_sec': .5}, 'interval': {'duration_sec': 10}, 'vehicle': {},
              'localization': {'availability': {'percent': dict(status='AVAILABLE', value=value, unit='%', method='v1', evidence='pose', time_basis='source', coverage=1)}}}
    (root / 'metrics.json').write_text(json.dumps(report))
    return report


def test_comparison_deltas_and_repeatability(tmp_path):
    a, b, out = [tmp_path / p for p in ('sim', 'onboard', 'comparison')]
    fixture(a, 90)
    fixture(b, 95, 'onboard')
    result = C.compare(a, b, out)
    metric = result['metrics']['localization.availability.percent']
    assert metric['delta_right_minus_left'] == 5
    assert metric['delta_unit'] == 'percentage points'
    before = [(out / f).read_bytes() for f in ('report.md', 'comparison.json')]
    report = before[0].decode()
    assert '**Table of contents**' in report
    assert '## 2. Runs compared' in report
    assert '## 3. Comparability assessment' in report
    assert '## 4. Localization comparison' in report
    assert '## 5. Vehicle comparison' in report
    assert '## 7. Reproduction and source references' in report
    assert '../../scripts/compare_localization_runs.py' in report
    assert '../sim/report.md' in report and '../onboard/report.md' in report
    C.compare(a, b, out)
    assert before == [(out / f).read_bytes() for f in ('report.md', 'comparison.json')]


@pytest.mark.parametrize('change', ['identity', 'settings', 'evidence', 'status', 'coverage', 'time_basis'])
def test_comparison_suppresses_unjustified_delta(tmp_path, change):
    a, b = tmp_path / 'a', tmp_path / 'b'
    fixture(a, 90)
    report = fixture(b, 95)
    metric = report['localization']['availability']['percent']
    if change == 'identity':
        report['identity'] = {}
    elif change == 'settings':
        report['settings'] = {}
    elif change == 'coverage':
        metric[change] = .5
    else:
        metric[change] = 'NOT_APPLICABLE' if change == 'status' else 'different'
    (b / 'metrics.json').write_text(json.dumps(report))
    result = C.compare(a, b, tmp_path / 'comparison')
    assert result['metrics']['localization.availability.percent']['delta_right_minus_left'] is None


def test_cannot_overwrite_source_run(tmp_path):
    a, b = tmp_path / 'a', tmp_path / 'b'
    fixture(a, 90)
    fixture(b, 95)
    with pytest.raises(ValueError, match='separate directory'):
        C.compare(a, b, a)


def test_unequal_duration_counts_are_not_compared(tmp_path):
    a, b = tmp_path / 'a', tmp_path / 'b'
    for root, duration in ((a, 10), (b, 20)):
        report = fixture(root, 2)
        report['interval']['duration_sec'] = duration
        report['localization']['availability']['percent']['unit'] = 'count'
        (root / 'metrics.json').write_text(json.dumps(report))
    result = C.compare(a, b, tmp_path / 'comparison')
    assert result['metrics']['localization.availability.percent']['delta_right_minus_left'] is None


def test_deformation_region_uses_truth_location_and_pose_alignment(tmp_path, monkeypatch):
    import numpy as np
    import yaml
    from matplotlib.figure import Figure
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    monkeypatch.syspath_prepend(str(scripts))
    import analyze_localization_run as analyzer
    import compare_matched_sections as matched

    clean, deformed = (tmp_path / name for name in ('clean', 'deformed'))
    metadata = {'roles': {'source_pose': {'parent': 'map'},
                          'ground_truth_pose': {'frame': 'map'}}}
    for path in (clean, deformed):
        (path / 'config').mkdir(parents=True)
        (path / 'metadata.yaml').write_text(yaml.safe_dump(metadata))
    (deformed / 'config/deformation_session.yaml').write_text(
        yaml.safe_dump({'deformations': [{'anchors_xy_m': {'p': [0., 0.]}}]}))
    (deformed / 'config/reference.csv').write_text('x,y\n0,0\n2,0\n')

    monkeypatch.setattr(matched, 'occupancy_background', lambda *_: (np.ones((2, 2)), 1., [0., 0., 0.]))
    monkeypatch.setattr(analyzer, 'read_bag', lambda *_: None)
    def decoded(*_):
        return {'source_pose': np.array([[.5, 2., 0., .1, .5], [1.5, 3., 0., 0., 1.5]]),
                'ground_truth_pose': np.array([[0., 0., 0., 0., 0.], [1., 0., 0., 0., 1.],
                                               [2., 4., 0., 0., 2.]])}
    monkeypatch.setattr(analyzer, 'decode', decoded)
    monkeypatch.setattr(Figure, 'savefig', lambda *_args, **_kwargs: None)
    metrics = {'interval': {'start_wall_ns': 0, 'duration_sec': 2.},
               'settings': {'max_gt_gap_sec': 1.},
               'provenance': {'configs': {key: {'copy': path, 'sha256': path} for key, path in
                               [('map_yaml', 'map.yaml'), ('map_image', 'map.png'),
                                ('pf_map_yaml', 'map.yaml'), ('pf_map_image', 'map.png'),
                                ('reference_csv', 'config/reference.csv')]}}}
    result = C.compare_deformation_region(clean, deformed, tmp_path, (metrics, metrics))
    for run in result['runs']:
        assert run['regional_samples'] == 1
        assert run['aligned_samples'] == 2
        assert run['position_error_m']['p95'] == pytest.approx(2.)
        assert run['heading_error_rad']['p95'] == pytest.approx(.1)


def test_regional_commands_keep_signed_station_across_start_seam(monkeypatch):
    import numpy as np
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    monkeypatch.syspath_prepend(str(scripts))
    reference = np.array([[0., 0.], [5., 0.], [5., 5.], [0., 5.], [0., 0.]])
    truth = np.array([[.0, 0., .3, -1.57], [.15, .3, 0., 0.]])
    commands = np.array([[0., 1., -.2], [.15, 2., .2], [1., 3., 0.]])
    [(anchor, samples)], projected = C.regional_command_samples(
        commands, truth, reference, np.array([[0., 0.]]), .2, 1.5)
    assert projected == 2
    assert anchor == pytest.approx(0.)
    np.testing.assert_allclose(samples, [[-.3, 1., -.2], [.3, 2., .2]])
