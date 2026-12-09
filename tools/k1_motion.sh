#!/usr/bin/env bash
set -euo pipefail

# Run from the repository root on the Ubuntu host.
image=${K1_MOTION_IMAGE:-k1-video-teleop:local}
model=${K1_MODEL:-artifacts/ai_sapiens/ai_sapiens_description/mujoco/k1_rev2/k1.xml}
container=k1-video-teleop-live
panel_container=k1-video-teleop-panel

report() {
    local run=$1
    shift
    local status=0
    python3 -m k1_teleop.pose_record "$run/recording.jsonl" > "$run/pose-summary.json"
    python3 -m k1_teleop.live_evidence "$run/publish.jsonl" "$run/sim.jsonl" "$@" \
        > "$run/live-summary.json" || status=$?
    cat "$run/live-summary.json"
    return "$status"
}

case "${1:-}" in
    _run)
        mode=$2
        run=$3
        model=$4
        peer=$5
        export ROS_LOG_DIR="$PWD/$run/ros-log"
        router="$(ros2 pkg prefix rmw_zenoh_cpp)/lib/rmw_zenoh_cpp/rmw_zenohd"
        "$router" > "$run/router.log" 2>&1 &
        router_pid=$!
        workers=()
        cleanup() {
            if (( ${#workers[@]} )); then
                kill -INT "${workers[@]}" 2>/dev/null || true
                wait "${workers[@]}" 2>/dev/null || true
            fi
            kill -TERM "$router_pid" 2>/dev/null || true
            wait "$router_pid" 2>/dev/null || true
        }
        trap cleanup EXIT
        trap 'exit 130' INT
        trap 'exit 143' TERM

        timeout 8 bash -c 'until (: >/dev/tcp/127.0.0.1/7447) 2>/dev/null; do sleep 0.1; done'
        follow_args=()
        source_args=(--native --peer "$peer" --record-output "$run/recording.jsonl")
        if [[ "$mode" == replay-ros ]]; then
            source_args=(--replay "$run/recording.jsonl")
            follow_args=(--continuous)
        elif [[ "$mode" == live ]]; then
            source_args+=(--bind 0.0.0.0)
            if [[ "${K1_FOLLOW_MODE:-continuous}" == continuous ]]; then
                follow_args=(--continuous)
            fi
        fi
        python3 -m k1_teleop.ros_k1_sim --model "$model" --output "$run/sim.jsonl" "${follow_args[@]}" \
            > "$run/sim.log" 2>&1 &
        workers+=("$!")
        if [[ "$mode" == replay-ros ]]; then
            timeout 12 bash -c 'until [[ -f "$1/sim.jsonl" ]]; do kill -0 "$2"; sleep 0.1; done' \
                bash "$run" "${workers[0]}"
        fi
        python3 -m k1_teleop.ros_pose_adapter "${source_args[@]}" "${follow_args[@]}" \
            --trace-output "$run/publish.jsonl" \
            > "$run/adapter.log" 2>&1 &
        workers+=("$!")
        if [[ "$mode" == replay-ros ]]; then
            wait -n -p finished "$router_pid" "${workers[@]}"
            if [[ "$finished" != "${workers[1]}" ]]; then
                printf 'ROS 2 replay ended before the input was exhausted. See %s/*.log\n' "$run" >&2
                exit 1
            fi
            sleep 0.3
            kill -INT "${workers[0]}"
            wait "${workers[0]}"
            workers=()
            report "$run"
            exit
        fi
        timeout 12 bash -c '
            while [[ ! -f "$1/recording.jsonl" || ! -f "$1/sim.jsonl" ]]; do
                kill -0 "$2" "$3" 2>/dev/null || exit 1
                sleep 0.1
            done
        ' bash "$run" "${workers[@]}"
        printf 'Receiver ready. Logs: %s\n' "$run"

        if [[ "$mode" == live ]]; then
            touch "$run/ready"
            # A worker exit makes the run fail. Preserve logs and shut down its peers.
            wait -n "$router_pid" "${workers[@]}"
            exit 1
        fi

        export PYTHONPATH=".${PYTHONPATH:+:$PYTHONPATH}"
        python3 tests/smoke_motion_pipeline.py send "$model"
        kill -INT "${workers[@]}"
        wait "${workers[0]}"
        wait "${workers[1]}"
        workers=()
        report "$run" --offset 2 --steady-seconds 60
        python3 -m k1_teleop.k1_sim --model "$model" --replay "$run/recording.jsonl" \
            --publish-trace "$run/publish.jsonl" --output "$run/replay.jsonl" > "$run/replay-summary.json"
        python3 tests/smoke_motion_pipeline.py verify "$run"
        ;;
    live|smoke|replay-ros)
        mode=$1
        mount=(--user "$(id -u):$(id -g)" -v "$PWD:/opt/k1-motion")
        if [[ ! -f "$model" ]]; then
            printf 'K1 model not found: %s. Set K1_MODEL to the Rev.2 XML.\n' "$model" >&2
            exit 2
        fi
        mkdir -p artifacts
        run=$(mktemp -d "artifacts/k1-$mode-XXXXXXXX")
        options=(--network none)
        peer=127.0.0.1
        if [[ "$mode" == live ]]; then
            : "${UBUNTU_IP:?set UBUNTU_IP to the Ubuntu LAN IPv4 address}"
            : "${IPAD_IP:?set IPAD_IP to the iPad LAN IPv4 address}"
            peer=$IPAD_IP
            options=(--detach --name "$container" -p "$UBUNTU_IP:8210:8210/udp")
        elif [[ "$mode" == replay-ros ]]; then
            : "${2:?specify a private snapshot or recording.jsonl}"
            capture=$2
            if [[ -d "$capture" ]]; then
                capture="$capture/recording.jsonl"
            fi
            capture=$(python3 -c 'from pathlib import Path; import sys; print(Path(sys.argv[1]).resolve(strict=True))' "$capture")
            if [[ ! -f "$capture" || "$capture" != "$PWD/"* ]]; then
                printf 'The recording must be a file within the mounted repository.\n' >&2
                exit 2
            fi
            relative=$(python3 -c 'from os.path import relpath; import sys; print(relpath(*sys.argv[1:]))' "$capture" "$run")
            ln -s "$relative" "$run/recording.jsonl"
        fi
        printf 'Run directory: %s\n' "$run"
        docker run --rm --init "${mount[@]}" "${options[@]}" \
            -e K1_FOLLOW_MODE -e ROS_DOMAIN_ID=44 -e RMW_IMPLEMENTATION=rmw_zenoh_cpp "$image" \
            bash tools/k1_motion.sh _run "$mode" "$run" "$model" "$peer"
        if [[ "$mode" == live ]]; then
            if ! timeout 22 bash -c '
                until [[ -f "$1/ready" ]]; do
                    [[ $(docker inspect -f "{{.State.Running}}" "$2" 2>/dev/null) == true ]] || exit 1
                    sleep 0.2
                done
            ' bash "$run" "$container"; then
                docker stop -t 5 "$container" >/dev/null 2>&1 || true
                printf 'Receiver did not become ready. See %s/*.log\n' "$run" >&2
                exit 1
            fi
            printf 'iPad destination: %s:8210\n' "$UBUNTU_IP"
        fi
        ;;
    panel)
        : "${2:?specify the live run directory}"
        : "${UBUNTU_IP:?set UBUNTU_IP to the Ubuntu LAN IPv4 address}"
        : "${IPAD_IP:?set IPAD_IP to the iPad LAN IPv4 address}"
        : "${DISPLAY:?set DISPLAY to the Ubuntu desktop display}"
        : "${XAUTHORITY:?set XAUTHORITY for that display}"
        docker run --detach --rm --init --name "$panel_container" --hostname "$(hostname)" \
            --user "$(id -u):$(id -g)" -v "$PWD:/opt/k1-motion:ro" \
            -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$XAUTHORITY:/tmp/view.xauth:ro" \
            -e DISPLAY -e XAUTHORITY=/tmp/view.xauth -e MUJOCO_GL=egl \
            -e LIBGL_ALWAYS_SOFTWARE=1 -p "$UBUNTU_IP:8211:8211/tcp" "$image" \
            python3 -m k1_teleop.live_panel --model "$model" --run "$2" --peer "$IPAD_IP"
        ;;
    rearm)
        docker exec "$container" bash -c '
            source /opt/ros/jazzy/setup.bash
            ros2 service call /k1_arkit_pose_adapter/rearm std_srvs/srv/Trigger "{}"
        '
        ;;
    replay)
        : "${2:?specify a private snapshot or recording.jsonl}"
        : "${3:?specify a new replay output JSONL}"
        capture=$2
        if [[ -d "$capture" ]]; then
            capture="$capture/recording.jsonl"
        fi
        output=$3
        capture=${capture#"$PWD/"}
        output=${output#"$PWD/"}
        docker run --rm --network none --user "$(id -u):$(id -g)" -v "$PWD:/opt/k1-motion" "$image" \
            python3 -m k1_teleop.k1_sim --continuous --model "$model" --replay "$capture" --output "$output"
        ;;
    snapshot)
        : "${2:?specify the live run directory}"
        python3 tools/snapshot_motion.py "$2"
        ;;
    stop)
        docker stop -t 8 "$container"
        ;;
    report)
        : "${2:?specify the run directory}"
        shift
        report "$@"
        ;;
    *)
        printf 'Usage: bash tools/k1_motion.sh {live|smoke|panel RUN_DIRECTORY|snapshot RUN_DIRECTORY|replay CAPTURE OUTPUT|replay-ros CAPTURE|rearm|stop|report RUN_DIRECTORY [--offset 5 --steady-seconds 60]}\n' >&2
        exit 2
        ;;
esac
