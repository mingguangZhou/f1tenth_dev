#!/usr/bin/env python3
"""Compare schema-2 scorecards, with optional offline bag-based regional evidence."""
import argparse
import json
import math
import os
import re
from pathlib import Path

GROUP_LABELS = {'dynamics_diagnostics': 'Secondary dynamics diagnostics'}
METRIC_LABELS = {
    'pf_reference_position_deviation_m': 'PF-estimated distance to raceline',
    'pf_heading_to_reference_rad': 'PF-estimated heading difference from reference',
    'health_time_distribution': 'PF quality: interval-normalized health',
    'autonomy_speed_command_oscillation': 'Upstream autonomy speed-command oscillation',
    'autonomy_steering_command_oscillation': 'Upstream autonomy steering-command oscillation',
    'speed_command_oscillation': 'Speed-command oscillation',
    'steering_command_oscillation': 'Steering-command oscillation',
    'forward_speed_oscillation': 'Forward-speed oscillation',
    'yaw_rate_oscillation': 'Yaw-rate oscillation'}


def flatten(report):
    return {'.'.join((section, group, name)): metric
            for section in ('localization', 'vehicle')
            for group, metrics in report[section].items()
            for name, metric in metrics.items()}


def subtract(left, right):
    if isinstance(left, bool) or isinstance(right, bool):
        return None
    if isinstance(left, (int, float)) and isinstance(right, (int, float)):
        return right-left if math.isfinite(left) and math.isfinite(right) else None
    if isinstance(left, dict) and isinstance(right, dict) and left.keys() == right.keys():
        result = {key: subtract(left[key], right[key]) for key in left}
        return result if all(v is not None for v in result.values()) else None
    return None


def regional_command_samples(command, truth, reference, centers, max_gt_gap, half_width):
    """Select stamped final commands by GT position on the common closed reference."""
    import numpy as np
    from analyze_localization_run import interpolate
    from compare_matched_sections import defaults, project_continuously

    aligned = interpolate(truth, command[:, 0], max_gt_gap)
    valid = np.all(np.isfinite(aligned), axis=1)
    settings = defaults()
    # This offline projection must accommodate the IFAC high profile.
    settings['max_station_speed_mps'] = max(settings['max_station_speed_mps'], 6.)
    projected, period = project_continuously(np.column_stack((command[valid, 0], aligned[valid])), reference, settings)
    anchor_settings = dict(settings, max_projection_distance_m=3.)
    anchor_rows = [project_continuously(np.array([[0., *center]]), reference, anchor_settings)[0][0]
                   for center in centers]
    stations = np.array([row['s'] if row['s'] is not None else np.nan for row in projected])
    groups = []
    for anchor in anchor_rows:
        if anchor['s'] is None:
            groups.append((None, np.empty((0, 3))))
            continue
        relative = (stations - anchor['s'] + period / 2) % period - period / 2
        keep = np.abs(relative) <= half_width
        groups.append((anchor['s'] % period, np.column_stack((relative[keep], command[valid][keep, 1:3]))))
    return groups, int(np.isfinite(stations).sum())


def save_regional_commands(output, command_groups, half_width):
    import numpy as np
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    regions = []
    for number, (clean, deformed) in enumerate(zip(*command_groups), 1):
        figure = Figure(figsize=(10, 6), constrained_layout=True)
        FigureCanvasAgg(figure)
        steering, speed = figure.subplots(2, 1, sharex=True)
        results = []
        for label, color, (station, samples) in zip(
                ('Clean', 'Deformed'), ('tab:blue', 'tab:orange'), (clean, deformed)):
            results.append({'run': label, 'samples': len(samples), 'raceline_peak_station_m': station,
                            'steering_deg_min_max': np.degrees([samples[:, 2].min(), samples[:, 2].max()]).tolist()
                            if len(samples) else None,
                            'speed_mps_min_max': [float(samples[:, 1].min()), float(samples[:, 1].max())]
                            if len(samples) else None})
            if len(samples):
                steering.scatter(samples[:, 0], np.degrees(samples[:, 2]), s=9, alpha=.5, color=color, label=label)
                speed.scatter(samples[:, 0], samples[:, 1], s=9, alpha=.5, color=color, label=label)
        for axis in (steering, speed):
            axis.axvline(0., color='.35', linestyle=':', label='Projected wall peak')
            axis.grid(alpha=.22)
            axis.legend(loc='best')
            axis.set_xlim(-half_width, half_width)
        steering.set_ylabel('Steering command [deg]')
        speed.set(ylabel='Speed command [m/s]', xlabel='Signed distance along the raceline from the projected wall peak [m]')
        figure.suptitle(f'D{number} · Final /drive commands across all observed passes')
        filename = f'deformation_D{number}_commands.png'
        figure.savefig(output / filename, dpi=145)
        regions.append({'region': f'D{number}', 'plot': filename, 'runs': results})
    return regions



def compare_deformation_region(left_root, right_root, output, reports, radius_m=1.5):
    """Reuse scorecard pose alignment, filtering by GT location near the edited peaks."""
    import numpy as np
    import yaml
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from analyze_localization_run import decode, interpolate, normalize_roles, quantiles, read_bag, same_frame, wrapped
    from compare_matched_sections import occupancy_background

    root = right_root / 'config'
    session_file = root / 'deformation_session.yaml'
    if not session_file.is_file():
        raise ValueError('Regional comparison requires the deformed run on the right')
    session = yaml.safe_load(session_file.read_text())
    clean_assets, deformed_assets = [report['provenance']['configs'] for report in reports]
    for label in ('pf_map_yaml', 'pf_map_image', 'reference_csv'):
        if clean_assets[label]['sha256'] != deformed_assets[label]['sha256']:
            raise ValueError(f'Regional comparison requires identical {label} evidence')
    if clean_assets['map_image']['sha256'] != clean_assets['pf_map_image']['sha256']:
        raise ValueError('Regional comparison requires the original map on the left')
    centers = np.array([edit['anchors_xy_m']['p'] for edit in session['deformations']])
    fig = Figure(figsize=(10, 5), constrained_layout=True)
    FigureCanvasAgg(fig)
    path, error = fig.subplots(1, 2)
    shade, step, origin = occupancy_background(
        right_root / deformed_assets['map_yaml']['copy'], right_root / deformed_assets['map_image']['copy'])
    height, width = shade.shape
    x, y = origin[:2]
    path.imshow(shade, cmap='gray', vmin=0., vmax=1., interpolation='nearest',
                extent=(x, x + width * step, y, y + height * step))
    reference = np.genfromtxt(right_root / deformed_assets['reference_csv']['copy'], delimiter=',', names=True)
    reference = np.column_stack((reference['x'], reference['y']))
    reference = np.vstack((reference, reference[0]))
    path.plot(*reference.T, '--', lw=1, color='0.5', label='Raceline')
    rows, command_groups = [], []
    for label, run, metrics in zip(('Clean', 'Deformed'), (left_root, right_root), reports):
        metadata = yaml.safe_load((run / 'metadata.yaml').read_text())
        roles = normalize_roles(metadata)
        pose_role = 'source_pose' if 'source_pose' in roles else 'estimated_pose'
        keys = [pose_role, 'ground_truth_pose']
        if 'final_drive_command' in roles:
            keys.append('final_drive_command')
        roles = {key: roles[key] for key in keys}
        pose_frame = roles[pose_role].get('parent', roles[pose_role].get('frame'))
        if not same_frame(roles['ground_truth_pose'].get('frame'), pose_frame):
            raise ValueError(f'{label} regional evidence has mismatched pose frames')
        interval = metrics['interval']
        errors = {}
        data = decode(read_bag(run, roles, errors), roles, interval['start_wall_ns'], errors,
                      interval['duration_sec'])
        command_error = errors.pop('final_drive_command', None)
        if errors:
            raise ValueError(f'{label} regional evidence failed: {errors}')
        pose = data[pose_role]
        selected = pose[(pose[:, 0] >= 0) & (pose[:, 0] < interval['duration_sec'])]
        truth = interpolate(data['ground_truth_pose'], selected[:, 0], metrics['settings']['max_gt_gap_sec'])
        valid = np.all(np.isfinite(truth), axis=1)
        nearby = np.min(np.linalg.norm(truth[:, None, :2] - centers, axis=-1), axis=1) <= radius_m
        near = valid & nearby
        distance = np.linalg.norm(selected[near, 1:3] - truth[near, :2], axis=1)
        heading = np.abs(wrapped(selected[near, 3] - truth[near, 2]))
        rows.append({'run': label, 'aligned_samples': int(valid.sum()), 'pose_samples': len(selected),
                     'regional_samples': int(near.sum()),
                     'position_error_m': quantiles(distance), 'heading_error_rad': quantiles(heading)})
        command = data.get('final_drive_command')
        if command_error or command is None:
            command_groups.append([(None, np.empty((0, 3))) for _ in centers])
            rows[-1]['command_evidence'] = {'reason': command_error or 'Final drive command role unavailable',
                                             'observed': 0, 'projected': 0}
        else:
            command = command[(command[:, 0] >= 0) & (command[:, 0] < interval['duration_sec'])]
            groups, projected = regional_command_samples(
                command, data['ground_truth_pose'], reference, centers, metrics['settings']['max_gt_gap_sec'], radius_m)
            command_groups.append(groups)
            rows[-1]['command_evidence'] = {'observed': len(command), 'projected': projected}
        samples = path.scatter(*truth[near, :2].T, s=5, label=label + ' GT')
        color = samples.get_facecolors()[0]
        path.scatter(*selected[near, 1:3].T, s=8, marker='+', color=color, label=label + ' PF')
        seq = np.sort(distance)
        error.step(seq, np.arange(1, len(seq) + 1) / max(len(seq), 1), color=color, label=label)
    path.scatter(*centers.T, marker='x', color='black', s=45, label='Edited peaks')
    for number, center in enumerate(centers, 1):
        path.annotate(f'D{number}', center, xytext=(5, 6), textcoords='offset points', weight='bold')
    low, high = centers.min(axis=0) - radius_m - .3, centers.max(axis=0) + radius_m + .3
    path.set(xlabel='Map x [m]', ylabel='Map y [m]', aspect='equal',
             xlim=(low[0], high[0]), ylim=(low[1], high[1]), title='Regional poses on deformed map')
    error.set(xlabel='PF position error [m]', ylabel='Fraction of regional samples', title='Regional position-error distribution')
    for axis in (path, error):
        axis.legend(fontsize=8)
        axis.grid(alpha=.25)
    fig.savefig(output / 'deformation_region.png', dpi=145)
    return {'radius_m': radius_m, 'centers_xy_m': centers.tolist(), 'runs': rows,
            'command_station_half_width_m': radius_m,
            'command_regions': save_regional_commands(output, command_groups, radius_m)}



def compare(left_root, right_root, output, include_deformation_region=False):
    reports = [json.loads((root / 'metrics.json').read_text()) for root in (left_root, right_root)]
    if any(r.get('schema_version') != 2 or r.get('analysis_status') != 'PASS' for r in reports):
        raise ValueError('Both runs require successful schema-2 analysis; reanalyze older runs')
    left, right = reports
    shared_reasons = []
    for key in ('scenario_id', 'reference_sha256', 'algorithm_id', 'algorithm_config_sha256'):
        a, b = left.get('identity', {}).get(key), right.get('identity', {}).get(key)
        if not a or not b:
            shared_reasons.append('Unknown identity: ' + key)
        elif a != b:
            shared_reasons.append('Different identity: ' + key)
    if left['settings'] != right['settings']:
        shared_reasons.append('Different effective analysis settings')
    a_metrics, b_metrics = map(flatten, reports)
    rows = {}
    for name in sorted(a_metrics.keys() | b_metrics.keys()):
        a, b = a_metrics.get(name), b_metrics.get(name)
        reasons = list(shared_reasons)
        if a is None or b is None:
            reasons.append('Metric absent from one schema')
        else:
            if a['status'] != 'AVAILABLE' or b['status'] != 'AVAILABLE':
                reasons.append('Metric not AVAILABLE in both runs')
            for key in ('unit', 'method', 'time_basis', 'evidence'):
                if a[key] != b[key]:
                    reasons.append('Different ' + key)
            if ('count' in a['unit'] or name.endswith('distance_travelled_m')) and abs(left['interval']['duration_sec']-right['interval']['duration_sec']) > 1e-6:
                reasons.append('Different interval durations for a cumulative metric')
            if any(m.get('coverage') is not None and m['coverage'] < 1-1e-6 for m in (a, b)):
                reasons.append('Incomplete coverage; suppress delta')
        if name.endswith(('health_states', 'health_time_distribution')):
            definitions = [r.get('data_quality', {}).get('health_definition', {}) for r in reports]
            if any(d.get('qualification') != 'VERIFIED' or not d.get('sha256') for d in definitions) or definitions[0] != definitions[1]:
                reasons.append('Health definitions/thresholds not verified equivalent')
        delta = None if reasons else subtract(a['value'], b['value'])
        if not reasons and delta is None:
            reasons.append('Values are categorical or non-scalar event summaries')
        rows[name] = {'left': a, 'right': b, 'delta_right_minus_left': delta,
                      'delta_unit': 'percentage points' if a and a['unit'] == '%' else a['unit'] if a else None,
                      'comparability': 'COMPARABLE' if not reasons else 'NOT_ESTABLISHED', 'reasons': reasons}
    result = {'schema_version': 1, 'title': 'Evaluation comparison — {} versus {}'.format(left['title'], right['title']),
              'left': {key: left.get(key) for key in ('title', 'platform', 'identity', 'provenance', 'interval', 'settings')},
              'right': {key: right.get(key) for key in ('title', 'platform', 'identity', 'provenance', 'interval', 'settings')},
              'metrics': rows, 'limitations': ['Deltas are right minus left and are not causal platform effects.',
                                               'Unknown legacy identity suppresses deltas; do not infer identity from directory names.']}
    # Never overwrite an analyzed run's report with a comparison report.
    output = output.resolve()
    if output in (left_root.resolve(), right_root.resolve()) or (output / 'metadata.yaml').exists() or (output / 'metrics.json').exists():
        raise ValueError('Comparison output must be a separate directory')
    output.mkdir(parents=True, exist_ok=True)
    def value(metric):
        if metric is None:
            return 'MISSING'
        if metric['status'] != 'AVAILABLE':
            return metric['status']
        item = metric['value']
        if isinstance(item, bool):
            return 'Yes' if item else 'No'
        if isinstance(item, (int, float)):
            return format(item, '.5g')
        if isinstance(item, dict) and 'percent' in item and 'duration_sec' in item:
            return '<br>'.join('{}: {:.2f}% ({:.3f} s)'.format(s, item['percent'].get(s, 0.), item['duration_sec'].get(s, 0.))
                              for s in ('GOOD', 'DEGRADED', 'INVALID', 'UNKNOWN'))
        if isinstance(item, dict) and 'duration_sec' in item:
            return '<br>'.join('{}: {:.3f} s'.format(s, v) for s, v in sorted(item['duration_sec'].items())) + '<br>UNKNOWN: {:.3f} s'.format(item.get('unknown_duration_sec', 0.))
        if isinstance(item, dict):
            return ', '.join('{}={}'.format(
                key, ('Yes' if val else 'No') if isinstance(val, bool) else
                format(val, '.4g') if isinstance(val, (int, float)) else
                json.dumps(val, sort_keys=True)) for key, val in item.items())
        return json.dumps(item, sort_keys=True)
    report = '# '+result['title']+'\n\n## 1. Summary\n\nSemantic metrics are aligned side by side. Deltas require matching evidence, definitions, settings, coverage, and known identity. No composite score is calculated.\n\n'
    report += '## 2. Runs compared\n\n| Side | Run | Platform | Evaluation duration |\n| --- | --- | --- | --- |\n'
    left_report = os.path.relpath(left_root.resolve() / 'report.md', output)
    right_report = os.path.relpath(right_root.resolve() / 'report.md', output)
    report += '| Left | [{}]({}) | `{}` | {:.3f} s |\n'.format(left['title'], left_report, left['platform'], left['interval']['duration_sec'])
    report += '| Right | [{}]({}) | `{}` | {:.3f} s |\n\n'.format(right['title'], right_report, right['platform'], right['interval']['duration_sec'])
    report += '## 3. Comparability assessment\n\n'
    if shared_reasons:
        report += 'Numerical deltas are globally suppressed for these reasons:\n\n'
        report += ''.join('- '+reason+'\n' for reason in shared_reasons)
    else:
        report += 'Run identity and effective analysis settings match. Individual metrics still require compatible evidence, units, timing, and coverage.\n'
    for number, section in ((4, 'localization'), (5, 'vehicle')):
        report += '\n## {}. {} comparison\n\n'.format(number, section.title())
        groups = sorted({name.split('.')[1] for name in rows if name.startswith(section+'.')})
        for group in groups:
            report += '### '+GROUP_LABELS.get(group, group.replace('_', ' ').title())+'\n\n'
            report += '| Metric | Left | Right | Delta (right - left) | Metric-specific limit |\n| --- | --- | --- | --- | --- |\n'
            for name, row in rows.items():
                if not name.startswith(section+'.'+group+'.'):
                    continue
                local = [reason for reason in row['reasons'] if reason not in shared_reasons]
                limit = '; '.join(local) or ('See global assessment' if shared_reasons else 'Comparable')
                metric_name = name.split('.')[-1]
                report += '| {} | {} | {} | {} | {} |\n'.format(
                    METRIC_LABELS.get(metric_name, metric_name.replace('_', ' ').title()), value(row['left']), value(row['right']),
                    json.dumps(row['delta_right_minus_left']) if row['delta_right_minus_left'] is not None else 'N/A', limit)
            report += '\n'
    report += ('## 6. Interpretation limitations\n\n'
               '- Deltas are right minus left and are not causal platform effects.\n'
               '- Different evidence, such as simulator GT versus onboard estimated pose, is shown side by side without a numerical delta.\n'
               '- `NOT_APPLICABLE`, `UNAVAILABLE_DATA`, and `ANALYSIS_ERROR` retain their source-run meanings.\n\n'
               '## 7. Reproduction and source references\n\n'
               '- [compare_localization_runs.py](../../scripts/compare_localization_runs.py) generated this report from the two existing `metrics.json` files.\n'
               '- [Operational commands](../../../docs/ROBORACER_OPERATIONAL_COMMAND_REFERENCE.md) explain how to analyze and compare runs.\n'
               '- [Shared evaluation contract](../../../docs/LOCALIZATION_SIMULATION.md) defines comparability and evidence rules.\n\n'
               '## 8. Deliverables\n\n`comparison.json` retains units, evidence, applicability states, methods, and provenance. This `report.md` is the human-readable view. Source run artifacts remain unchanged.\n')
    if include_deformation_region:
        region = compare_deformation_region(left_root, right_root, output, reports)
        result['deformation_region'] = region
        report += ('\n## 9. Localization near the edited wall\n\n'
                   f'Uses the same GT alignment as the scorecard. Samples qualify when the GT vehicle position '
                   f'is within {region["radius_m"]:.1f} m of a recorded deformation peak. Each aligned sample '
                   'is counted once. This local view does not capture distant LiDAR effects and samples '
                   'within a lap are correlated.\n\n'
                   '| Run | Regional samples | Aligned / total | Position p50 / p95 / max [m] | Heading p50 / p95 / max [rad] |\n'
                   '| --- | ---: | ---: | ---: | ---: |\n')
        for row in region['runs']:
            report += '| {} | {} | {} / {} | {} | {} |\n'.format(
                row['run'], row['regional_samples'], row['aligned_samples'], row['pose_samples'],
                ' / '.join(f'{row["position_error_m"][q]:.4f}' for q in ('p50', 'p95', 'max'))
                if row['position_error_m'] else 'Unavailable',
                ' / '.join(f'{row["heading_error_rad"][q]:.4f}' for q in ('p50', 'p95', 'max'))
                if row['heading_error_rad'] else 'Unavailable')
        report += '\n![PF and ground-truth poses and regional position errors](deformation_region.png)\n'
        report += ('\n## 10. Steering and speed commands near each edit\n\n'
                   'These plots show final `/drive` demand across all observed passes. The dotted marker at zero '
                   'is the projection of the wall peak onto the common raceline. Negative distance is before '
                   'that station in driving direction. Commands are assigned a station using time-aligned '
                   'simulator truth and continuous projection. Each dot is one recorded command. '
                   'The window extends 1.5 m either side of the projected peak. Missing station support is excluded.\n\n')
        for row in region['runs']:
            evidence = row['command_evidence']
            report += ('- {}: {} of {} evaluation commands projected. {}\n'.format(
                row['run'], evidence['projected'], evidence['observed'], evidence.get('reason', '')))
        for item in region['command_regions']:
            report += '\n### {}\n\n'.format(item['region'])
            report += ' · '.join('{}: {} samples'.format(r['run'], r['samples']) for r in item['runs']) + '\n\n'
            report += '![Regional steering and speed commands for {}]({})\n'.format(item['region'], item['plot'])
    contents = '**Table of contents**\n\n' + ''.join(
        '- [{}](#{})\n'.format(h, re.sub(r'[^\w\- ]', '', h.lower()).replace(' ', '-'))
        for h in re.findall(r'^## (.+)$', report, flags=re.M)) + '\n'
    report = report.replace('## 2. Runs compared', contents + '## 2. Runs compared', 1)
    repo = next((p.parent.parent for p in output.parents
                 if p.name == 'runs' and p.parent.name == 'oudtra_driver_bringup'), None)
    if repo is not None:
        report = report.replace('(../../../docs/', '(' + os.path.relpath(repo / 'docs', output) + '/')
        report = report.replace('(../../scripts/', '(' + os.path.relpath(repo / 'oudtra_driver_bringup/scripts', output) + '/')
    (output / 'comparison.json').write_text(json.dumps(result, indent=2, sort_keys=True, allow_nan=False)+'\n')
    (output / 'report.md').write_text(report)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('left_run', type=Path)
    parser.add_argument('right_run', type=Path)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--deformation-region', action='store_true',
                        help='Add a regional accuracy view using the right run’s deformation session and both bags')
    args = parser.parse_args()
    try:
        compare(args.left_run, args.right_run, args.output_dir, args.deformation_region)
        print('COMPARISON PASS: ' + str(args.output_dir))
        return 0
    except Exception as error:
        print('COMPARISON FAIL: ' + str(error))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
