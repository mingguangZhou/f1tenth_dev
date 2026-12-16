#!/usr/bin/env bash
# Run from the sourced Foxy simulation workspace. With no arguments, open RViz.
set -euo pipefail

src="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
config="$src/oudtra_driver_bringup/config"
case "${1:-}" in
  slow|moderate|high) profile="$1"; shift ;;
  ''|--*) profile=slow ;;
  *) printf 'Usage: %s [slow|moderate|high] [runner options]\n' "$0" >&2; exit 2 ;;
esac
case "$profile" in
  slow) speed_profile="$config/comparison_speed_limits.yaml" ;;
  *) speed_profile="$config/ifac_${profile}_speed_limits.yaml" ;;
esac

if (( $# == 0 )) || { (( $# == 2 )) && [[ "$1" == --deformation-session ]]; }; then
  set -- --interactive "$@"
fi

exec ros2 run oudtra_driver_bringup run_localization_smoke.py \
  --scenario-id ifac_roboracer \
  --sim-config "$src/f1tenth_gym_ros/config/sim_ifac_roboracer.yaml" \
  --pf-map-yaml "$src/f1tenth_gym_ros/maps/ifac_roboracer.yaml" \
  --raceline-csv "$src/centerline_tools/output_backup/ifac_roboracer/raceline_points_optimized.csv" \
  --raceline-direction csv \
  --localize-config "$src/particle_filter/config/localize_sim.yaml" \
  --speed-profile "$speed_profile" \
  --ros-domain-id 106 "$@"
