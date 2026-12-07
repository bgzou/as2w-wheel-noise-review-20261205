#!/usr/bin/env bash
# LOWJIT15B (A1 speed-priority, vx 1.50 m/s) -- ONE bounded field cycle on the
# factorystand A-rise contract.
#
# A   : measured factory ai_stand_up rise tape, legs kp=200/kd=4, wheels 0/0.5
#       on the factory pigeon-toe pose, HELD at 200/4 (no 55/2 blend).
# B   : gate-checked SAME-FRAME direct takeover of the lowjit15b walking policy.
#       Legs 55/2, wheels 0/1.0 (kd10 test variant) -- the delivered contract.
#       LY = vx, LX = vy, RX = wz (all three axes live), scaled inside
#       models/lowjit15b/deploy.yaml (1.50 / 0.50 / 1.80).
# Y   : FixSquat (the normal end).
# A in the walk: brake -> FixedStand.
# X   : emergency passive (the only motion e-stop besides the physical one;
#       Ctrl+C is NOT an e-stop).
# 180 s policy-walk cap -> automatic Brake -> FixedStand (backstop only).
#
# The hip frame comes from config/r152_measured.map (hip sign +1). The
# publisher prints "HIP FRAME: map hip sign=1"; the session script refuses to
# run without it. Debug recording is mandatory.
# Requires per-action operator consent for every run.
set -u
DEBUG=1
RISE_EXIT=squat
EXTRA_LIMITS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        --vx-limit) [[ $# -ge 2 ]] && EXTRA_LIMITS+=(--vx-limit "$2") && shift 2 ;;
        --wz-limit) [[ $# -ge 2 ]] && EXTRA_LIMITS+=(--wz-limit "$2") && shift 2 ;;
        --vy-limit)
            echo "FATAL: --vy-limit is not accepted by the lowjit15b publisher;" >&2
            echo "       center LX instead (vy is contract-live but crab is not a validated motion)." >&2
            exit 2 ;;
        --time-limit|--flatstep-vx|--flatstep-vy|--flatstep-wz|--flatstep-cap-seconds|\
        --flatstep-exit-wheel-dq|--flatstep-rise-exit-wheel-dq)
            # generic laptop entry may append these; they do not apply here
            [[ $# -ge 2 ]] && shift 2 || shift ;;
        *) echo "FATAL: unexpected lowjit15b trial option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;  # accepted for launcher compatibility; Y = squat here
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
BUILD=build-lowjit15b
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/lowjit15b/as2w_lowjit15b_publish" \
    models/lowjit15b/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA_LIMITS[@]+"${EXTRA_LIMITS[@]}"}" "${EXTRA[@]+"${EXTRA[@]}"}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'LOWJIT15B_REMOTE_RC=%d\n' "$rc"
exit "$rc"
