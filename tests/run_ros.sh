#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
    "") flags=() ;;
    --sitl) flags=(--sitl) ;;
    *) echo "bash tests/run_ros.sh [--sitl]" >&2; exit 2 ;;
esac
for layout in A B C; do
    bash start_sim.sh "${flags[@]}" --layout "$layout"
done
for pair in 'A 101' 'B 202' 'C 303'; do
    read -r layout seed <<<"$pair"
    bash start_sim.sh "${flags[@]}" --layout "$layout" --seed "$seed"
done
faults=(camera takeover abort)
if (( ${#flags[@]} == 0 )); then
    for fault in "${faults[@]}"; do
        bash start_sim.sh --fault "$fault"
    done
fi
