#!/usr/bin/env python3
"""Run the isolated, moderate-speed IFAC GT primary-controller feasibility check."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import yaml

from prepare_localization_overlay import speed_profile_overlay
from recording_support import stop_rosbag
from run_localization_smoke import LapObserver, _sha256, select_deformed_gym_map, validate_track_inputs

DRIVE = '/ifac_gt_sim_only/drive'
TRUTH = '/simulator/agent_status'
PLAN = '/path_following_v2/path_status'
FOLLOWER = '/path_following_v2/status'
PATH = '/path_following_v2/local_path'
CAP = '/path_following_v2/trajectory_speed_cap_mps'
RECORDED = (DRIVE, TRUTH, PLAN, FOLLOWER, PATH, CAP, '/scan', '/map', '/tf',
            '/tf_static', '/ego_racecar/odom', '/raceline_path', '/path_following_v2/raceline_path_status')


def recording_qos():
    return {topic: dict(durability='transient_local', reliability='reliable',
                        history='keep_last', depth=1)
            for topic in ('/map', '/raceline_path', '/tf_static')}


def write_rviz_config(template, output):
    """Use the primary planner's Path in place of the arbiter's marker."""
    config = yaml.safe_load(template.read_text())
    displays = config['Visualization Manager']['Displays']
    for index, display in enumerate(displays):
        if display.get('Topic', {}).get('Value') == '/drive_arbitration_v2/ultimate_chosen_local_trajectory':
            displays[index] = {
                'Class': 'rviz_default_plugins/Path',
                'Name': 'Current primary path',
                'Enabled': True,
                'Value': True,
                'Topic': dict(display['Topic'], Value=PATH),
                'Color': '255; 185; 30',
                'Alpha': 1.0,
                'Line Style': 'Billboards',
                'Line Width': 0.06,
                'Buffer Length': 1,
            }
            break
    else:
        raise ValueError(f'No arbiter trajectory display in RViz template: {template}')
    output.write_text(yaml.safe_dump(config, sort_keys=False))
    return output


def configure(src, output, session):
    bringup = src / 'oudtra_driver_bringup/config'
    files = {
        'base_bridge': src / 'f1tenth_gym_ros/config/sim_ifac_roboracer.yaml',
        'planner_map': src / 'f1tenth_gym_ros/maps/ifac_roboracer.yaml',
        'raceline': src / 'centerline_tools/output_backup/ifac_roboracer/raceline_points_optimized.csv',
        'path_config': src / 'path_following_v2/config/path_following_v2.yaml',
        'evaluation': bringup / 'localization_eval_sim.yaml',
        'speed': bringup / 'ifac_moderate_speed_limits.yaml',
    }
    track = validate_track_inputs('ifac_roboracer', files['base_bridge'], files['planner_map'],
                                  files['raceline'], 'csv', src / 'particle_filter/config/localize_sim.yaml')
    simulator = (select_deformed_gym_map(track, session, output)
                 if session else files['base_bridge'])
    bridge = yaml.safe_load(simulator.read_text())
    bridge['bridge']['ros__parameters'].update(ego_drive_topic=DRIVE, kb_teleop=False)
    overlay = speed_profile_overlay(files['evaluation'], files['speed'])
    overlay = {name: overlay[name] for name in (
        '/**', 'path_generator', 'local_trajectory_planner', 'path_following_v2')}
    overlay['path_following_v2']['ros__parameters']['drive_topic'] = DRIVE
    for name, config in [('bridge', bridge), ('path_overlay', overlay)]:
        files[name] = output / (name + '.yaml')
        files[name].write_text(yaml.safe_dump(config, sort_keys=False))
    return files, track


def run(args):
    # Child processes inherit loopback-only DDS discovery. The topic is specific
    # to this Gym experiment and no vehicle bringup is launched.
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='117')
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from ackermann_msgs.msg import AckermannDriveStamped
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from rcl_interfaces.srv import GetParameters
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_ros import TransformBroadcaster

    if args.output is None:
        output = Path(tempfile.mkdtemp(prefix='ifac_gt_rviz_'))
    else:
        output = args.output.resolve()
        output.mkdir(parents=True)
    src = Path(__file__).resolve().parents[2]
    files, track = configure(src, output, args.deformation_session)
    identity = {name: {'path': str(path), 'sha256': _sha256(path)} for name, path in files.items()}
    for name, path in [('runner', Path(__file__)),
                       ('bridge_source', src / 'f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge_slam.py')]:
        identity[name] = {'path': str(path), 'sha256': _sha256(path)}
    result = {'run_id': output.name, 'track': track, 'files': identity,
              'requested_laps': None if args.interactive else args.laps,
              'outcome': 'startup_failure', 'endpoints': {}, 'ros_domain_id': 117,
              'ros_localhost_only': True}
    observer = LapObserver(files['raceline'], 'csv')
    processes = {}
    latest = {}
    last_truth = None
    termination = None
    evaluating = False
    rclpy.init()
    node = rclpy.create_node('ifac_gt_pose_observer')
    broadcaster = TransformBroadcaster(node)

    def launch(name, *command):
        with (output / (name + '.log')).open('w') as log:
            processes[name] = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                               start_new_session=True)

    def receive_truth(msg):
        nonlocal last_truth, termination
        status = next((s for s in msg.status if s.name == 'simulator/ego'), None)
        if status is None:
            return
        data = {field.key: field.value for field in status.values}
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        pose = [float(data[key]) for key in ('x_m', 'y_m', 'yaw_rad')]
        if not all(math.isfinite(value) for value in (t, *pose)):
            termination = 'invalid_truth'
            return
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'ego_racecar/base_link'
        transform.transform.translation.x, transform.transform.translation.y = pose[:2]
        transform.transform.rotation.z = math.sin(pose[2] / 2)
        transform.transform.rotation.w = math.cos(pose[2] / 2)
        broadcaster.sendTransform(transform)
        last_truth = {'stamp': t, 'pose': pose, 'speed_mps': float(data['body_speed_mps']),
                      'collision': status.message == 'COLLISION'}
        latest[TRUTH] = time.monotonic()
        if last_truth['collision']:
            termination = 'collision'
        if evaluating and not args.interactive and termination is None:
            try:
                observer.update(pose[:2], t)
            except RuntimeError as error:
                termination = 'lap_evidence_failure'
                result['reason'] = str(error)

    def remember(topic, msg):
        latest[topic] = time.monotonic()

    def graph():
        publishers = [item.node_name for item in node.get_publishers_info_by_topic(DRIVE)]
        subscribers = [item.node_name for item in node.get_subscriptions_info_by_topic(DRIVE)]
        nodes = sorted(name for name, _ in node.get_node_names_and_namespaces())
        result['endpoints'] = dict(publishers=sorted(publishers), subscribers=sorted(subscribers),
                                   nodes=nodes)
        if args.interactive:
            result['endpoints']['path_subscribers'] = sorted(
                item.node_name for item in node.get_subscriptions_info_by_topic(PATH))
        unexpected = set(nodes) - {
            'ifac_gt_pose_observer', 'bridge', 'ego_robot_state_publisher', 'map_server',
            'lifecycle_manager_localization', 'lifecycle_manager_localization_service_client',
            'raceline_publisher', 'path_generator',
            'local_trajectory_planner', 'path_following_v2'}
        if args.interactive:
            unexpected.discard('rviz')
        # Foxy rosbag node names are process-specific.
        unexpected = {name for name in unexpected if not name.startswith(
            ('_ros2cli_rosbag2', 'rosbag2', 'transform_listener_impl_'))}
        allowed_publishers = {'path_following_v2'}
        if not evaluating:
            # Foxy can retain an orphan endpoint during DDS teardown. It never
            # qualifies as the follower or passes the active-trial check.
            allowed_publishers.add('_NODE_NAME_UNKNOWN_')
        if (unexpected or set(publishers) - allowed_publishers or publishers.count('path_following_v2') > 1
                or set(subscribers) - {'bridge', 'ifac_gt_pose_observer'} -
                {name for name in subscribers if name.startswith(('_ros2cli', 'rosbag2'))}):
            raise RuntimeError(f'Unexpected simulator-only graph: {result["endpoints"]}')
        return publishers == ['path_following_v2'] and subscribers.count('bridge') == 1

    def wait(predicate, seconds, reason):
        deadline = time.monotonic() + seconds
        while not predicate():
            rclpy.spin_once(node, timeout_sec=.05)
            for name, process in processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited with code {process.returncode}')
            if time.monotonic() >= deadline:
                raise RuntimeError(reason)

    def parameters(name, keys):
        client = node.create_client(GetParameters, f'/{name}/get_parameters')
        wait(client.service_is_ready, 5, f'{name} parameter service unavailable')
        request = GetParameters.Request(names=keys)
        response = client.call_async(request)
        wait(response.done, 4, f'{name} parameter readback failed')
        return dict(zip(keys, response.result().values))

    def stop(name):
        process = processes.get(name)
        if process and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)

    node.create_subscription(DiagnosticArray, TRUTH, receive_truth, 10)
    node.create_subscription(DiagnosticArray, PLAN, lambda msg: remember(PLAN, msg), 10)
    node.create_subscription(AckermannDriveStamped, DRIVE, lambda msg: remember(DRIVE, msg), 10)
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', lambda msg: remember('/map', msg), map_qos)
    try:
        # Fail before any launch if this loopback domain already has another participant.
        discovery = time.monotonic() + 1
        while time.monotonic() < discovery:
            rclpy.spin_once(node, timeout_sec=.05)
            if any(name != node.get_name() for name, _ in node.get_node_names_and_namespaces()):
                raise RuntimeError('ROS domain 117 is already in use')
        if not args.interactive:
            qos_file = output / 'bag_qos.yaml'
            qos_file.write_text(yaml.safe_dump(recording_qos()))
            launch('bag', 'ros2', 'bag', 'record', '-o', str(output / 'rosbag'),
                   '--qos-profile-overrides-path', str(qos_file), *RECORDED)
        launch('sim', 'ros2', 'launch', 'f1tenth_gym_ros', 'gym_bridge_slam_launch.py',
               f'config_file:={files["bridge"]}', 'use_rviz:=false')
        launch('map', 'ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
               '-p', f'yaml_filename:={files["planner_map"]}')
        launch('lifecycle', 'ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager',
               '--ros-args', '-r', '__node:=lifecycle_manager_localization',
               '-p', 'autostart:=true', '-p', 'node_names:=[map_server]')
        wait(lambda: TRUTH in latest and '/map' in latest, 25, 'Gym truth or planner map unavailable')
        simulator = parameters('bridge', ['map_path', 'map_img_ext', 'ego_drive_topic', 'kb_teleop'])
        map_server = parameters('map_server', ['yaml_filename'])
        map_path = simulator['map_path'].string_value
        image = map_path + simulator['map_img_ext'].string_value
        require_map = track['assets']['simulator_map_image']
        if (Path(image).resolve() != Path(require_map['path']) or _sha256(image) != require_map['sha256']
                or simulator['ego_drive_topic'].string_value != DRIVE or simulator['kb_teleop'].bool_value
                or map_server['yaml_filename'].string_value != str(files['planner_map'])):
            raise RuntimeError('Runtime bridge or planner map configuration mismatch')
        result['runtime_maps'] = dict(gym_image=image, planner_yaml=str(files['planner_map']))
        graph()
        launch('reference', 'ros2', 'launch', 'centerline_tools', 'raceline_publisher.launch.py',
               f'csv_path:={files["raceline"]}', 'direction:=csv', 'use_sim_time:=false')
        launch('primary', 'ros2', 'launch', 'path_following_v2', 'path_following_v2_launch.py',
               f'config:={files["path_config"]}', f'platform_config:={files["path_overlay"]}')
        wait(lambda: graph() and PLAN in latest and DRIVE in latest, 12, 'Primary graph or inputs unavailable')
        limits = parameters('path_following_v2', ['command_speed_max_mps', 'steering_max_deg'])
        result['runtime_limits'] = {key: value.double_value for key, value in limits.items()}
        if result['runtime_limits'] != {'command_speed_max_mps': 3., 'steering_max_deg': 25.}:
            raise RuntimeError('Unexpected primary command envelope')
        result['start_truth'] = last_truth
        result['outcome'] = 'timeout'
        deadline = math.inf if args.interactive else time.monotonic() + args.timeout
        next_graph = 0.
        evaluating = True
        motion_announced = False
        if args.interactive:
            template = Path(get_package_share_directory('f1tenth_gym_ros')) / 'launch/gym_bridge.rviz'
            rviz_config = write_rviz_config(template, output / 'gt_primary.rviz')
            launch('rviz', 'ros2', 'run', 'rviz2', 'rviz2', '-d', str(rviz_config),
                   '--ros-args', '-r', '__node:=rviz')

        def done():
            nonlocal next_graph, motion_announced
            now = time.monotonic()
            if now >= next_graph:
                if not graph():
                    raise RuntimeError('Primary command graph changed during trial')
                next_graph = now + .5
            if now - min(latest[TRUTH], latest[PLAN], latest[DRIVE]) > 1.:
                raise RuntimeError('Lost truth, planner or drive data')
            if args.interactive and not motion_announced:
                if ('rviz' in result['endpoints']['path_subscribers']
                        and abs(last_truth['speed_mps']) > .05):
                    print(f'RViz running · Gym speed {last_truth["speed_mps"]:.2f} m/s · '
                          f'no rosbag · Ctrl-C to stop · logs: {output}', flush=True)
                    motion_announced = True
            return termination or (not args.interactive and
                                   (len(observer.events) >= args.laps or now >= deadline))

        wait(done, math.inf if args.interactive else args.timeout + 1, 'Evaluation deadline')
        if termination:
            result['outcome'] = termination
        elif len(observer.events) >= args.laps:
            result['outcome'] = 'laps_completed'
    except KeyboardInterrupt:
        result['outcome'] = 'operator_stop'
    except Exception as error:
        result['outcome'] = 'failure'
        result['reason'] = str(error) or 'Interrupted'
    finally:
        result.update(end_truth=last_truth, laps=observer.events, progress_m=observer.progress,
                      reference_length_m=observer.length)
        # Freeze the simulated vehicle before closing the evidence stream.
        for name in ('sim', 'rviz', 'primary', 'reference', 'lifecycle', 'map'):
            try:
                stop(name)
            except (OSError, subprocess.TimeoutExpired) as error:
                result.setdefault('cleanup_errors', {})[name] = str(error)
        if 'bag' in processes:
            try:
                result['bag_returncode'], result['bag_counts'] = stop_rosbag(processes['bag'], output / 'rosbag')
            except (RuntimeError, OSError, subprocess.TimeoutExpired) as error:
                result['recording_error'] = str(error)
        result['shutdown_returncodes'] = {name: process.poll() for name, process in processes.items()}
        (output / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()
    print(f'{result["outcome"]}: {len(observer.events)} laps. Evidence: {output}')
    return 0 if result['outcome'] in ('laps_completed', 'operator_stop') and 'recording_error' not in result else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim-only', action='store_true', required=True)
    parser.add_argument('--interactive', action='store_true', help='Open RViz without recording or a lap limit')
    parser.add_argument('--output', type=Path, help='New evidence directory, required for recorded runs')
    parser.add_argument('--deformation-session', type=Path)
    parser.add_argument('--laps', type=int, default=3)
    parser.add_argument('--timeout', type=float, default=110.)
    args = parser.parse_args()
    if not args.interactive and args.output is None:
        parser.error('--output is required for recorded runs')
    if args.laps < 2 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('Require at least two laps and a positive finite timeout')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
