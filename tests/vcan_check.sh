#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Two simulated drives on a CAN interface, commanded and read with can-utils:
# none of our code is on the other end of the bus.
#   tests/vcan_check.sh <build dir> <interface>
set -euo pipefail
sim=$1/odrive-s1-sim can=$2
log=$(mktemp -d)
trap 'kill $(jobs -p) 2>/dev/null || true; rm -rf "$log"' EXIT

candump -L "$can" > "$log/bus" &
"$sim" "$can" --node 40 --node 34 --ramp 10 --seconds 3 > "$log/sim" &
sim_pid=$!
sleep 0.5
cansend "$can" 507#0800000000000000    # node 40, Set_Axis_State: closed loop control
cansend "$can" 50D#0000004000000000    # node 40, Set_Input_Vel: 2.0 rev/s
sleep 1
cansend "$can" 517#                    # node 40, Get_Bus_Voltage_Current: not simulated, must be reported
cansend "$can" 7E2#                    # every node, Estop
wait "$sim_pid"
sleep 0.1
cat "$log/sim"

fail() { echo "FAIL: $1"; tail -20 "$log/bus"; exit 1; }
last() { grep -o " $1#.*" "$log/bus" | tail -1 | cut -d'#' -f2; }
grep -q " 501#0000000008000000" "$log/bus" || fail "node 40's heartbeat never said closed loop control"
[[ $(last 501) == 0000000201030000 ]] || fail "node 40 did not disarm on the Estop"
[[ $(last 441) == 0000000001000000 ]] || fail "node 34's heartbeat does not say idle"
grep -q " 509#........00000040" "$log/bus" || fail "node 40 does not report 2.0 rev/s"
[[ $(last 449) == 0000000000000000 ]] || fail "node 34 moved without being asked"
grep -q 'node 40: idle.* 1 unsupported.*0x17' "$log/sim" || fail "the unsupported message was not reported"
n=$(grep -c ' 509#' "$log/bus")
((n >= 285 && n <= 300)) || fail "node 40 sent $n encoder estimates in 3 s, not about 300"
echo "vcan_check: pass, $n encoder estimates from node 40 in 3 s"
