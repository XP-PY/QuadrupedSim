#!/usr/bin/env bash
# The ROS MuJoCo camera uses GLFW even in windowless evaluation runs.
set -eo pipefail
mode=${VISUAL_GRASPING_RENDERER:-auto}
case "$mode" in
    auto|hardware|xvfb) ;;
    *) echo "VISUAL_GRASPING_RENDERER must be auto, hardware or xvfb." >&2; exit 2 ;;
esac

probe_grasp_display() {
    local info
    info=$(LC_ALL=C DISPLAY="$1" timeout 5s glxinfo -B 2>/dev/null) || return 1
    renderer=$(sed -n 's/^OpenGL renderer string: //p' <<< "$info")
    [[ -n $renderer ]] || return 1
    # Some drivers omit the Mesa-specific Accelerated field.
    if grep -Eiq 'Accelerated:[[:space:]]*no|llvmpipe|softpipe|swrast|software rasterizer|swiftshader' <<< "$info"; then
        return 1
    fi
}

if [[ $mode != xvfb ]]; then
    if command -v glxinfo >/dev/null; then
        candidates=()
        if [[ -n ${DISPLAY:-} ]]; then
            candidates+=("$DISPLAY")
        fi
        # SSH shells often have no DISPLAY. Only probe local sockets owned by this user.
        for socket in /tmp/.X11-unix/X[0-9]*; do
            [[ -S $socket && -O $socket ]] || continue
            display=":${socket##*/X}"
            [[ $display == "${DISPLAY:-}" ]] || candidates+=("$display")
        done
        for display in "${candidates[@]}"; do
            if probe_grasp_display "$display"; then
                echo "Batch camera using DISPLAY=$display ($renderer)." >&2
                export DISPLAY="$display"
                exec "$@"
            fi
        done
    else
        echo "Install mesa-utils to detect hardware rendering with glxinfo." >&2
    fi
    if [[ $mode == hardware ]]; then
        echo "No accessible hardware-accelerated X display found." >&2
        exit 2
    fi
    if [[ -n ${DISPLAY:-} ]] && ! command -v glxinfo >/dev/null; then
        echo "Using existing DISPLAY=$DISPLAY without renderer verification." >&2
        exec "$@"
    fi
fi
echo "Batch camera using Xvfb. Software rendering can delay RGB-D frames." >&2
exec xvfb-run -a "$@"
