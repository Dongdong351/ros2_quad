#!/usr/bin/env bash
# Asks the power board for its status every <period> seconds with the root tool pbread (read-only queries on can6).
# battery_state_node.py hears the replies. Started by power_bridge.launch.py: power_query_loop.sh <pbread> <period>
# A failed query is tried again at the next period; 3 failures in a row end the loop.
# shortcut: pbread lives outside this repo (~/powerboard_logs, debug build); replace it when this package has its own query code.
set -u
pbread=$1
period=$2

trap 'kill $(jobs -p) 2>/dev/null; exit 0' INT TERM

if [[ ! -x $pbread ]]; then
    echo "전원 보드 조회 안 함: $pbread 파일이 없거나 실행할 수 없다. /battery_state는 비어 있다"
    exit 0
fi
echo "전원 보드 조회 시작: ${period}초마다 ($pbread)"

failures=0
while true; do
    # setsid: Ctrl+C must not reach pbread. Cancelled in the middle of a query, it takes can6 down.
    # sudo -k: ignore a cached password, so that a missing rule shows now and not minutes later.
    err=$(LC_ALL=C setsid --wait sudo -k -n "$pbread" --query --cycles 1 2>&1 >/dev/null)
    code=$?
    if [[ $code -ne 0 && $err == *"sudo: a password is required"* ]]; then
        echo "전원 보드 조회 안 함: 비밀번호 없이 실행하는 sudo 규칙이 없다. command.md 8절대로 추가한다. /battery_state는 비어 있다"
        exit 0
    elif [[ $code -ne 0 ]]; then
        failures=$((failures + 1))
        # One lost reply is normal on a bus (2026-12-26: 1 in about 75). Three in a row: the link or the board is gone, so the root tool stops.
        if [[ $failures -ge 3 ]]; then
            echo "전원 보드 조회 실패(종료 코드 $code): ${err//$'\n'/ }"
            echo "${failures}번 잇달아 실패해 조회를 멈춘다. can6이 내려갔을 수 있다: sudo systemctl restart robstride-can@can6.service 뒤 launch를 다시 켠다"
            exit 0
        fi
        echo "전원 보드 조회 실패(종료 코드 $code): ${err//$'\n'/ } - ${period}초 뒤 다시 시도한다"
    elif [[ $failures -gt 0 ]]; then
        echo "전원 보드 조회가 다시 된다"
        failures=0
    fi
    sleep "$period" >/dev/null &
    wait $! || exit 1  # a bad period must not become a loop without a pause
done
