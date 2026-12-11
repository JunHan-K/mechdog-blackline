#!/bin/sh
# (Re)start mission_pi.py in the background on the Raspberry Pi.
#   tools/start_mission.sh [sort|hazard|vest|off] [lane]
# Camera / robot addresses change day to day (DHCP) -> found automatically by tools/find_devices.py.
cd "$(dirname "$0")/.." || exit 1
pkill -f "python3 mission_pi.py" 2>/dev/null
sleep 1
DEV=$(python3 tools/find_devices.py)
echo "devices: $DEV"
eval "$DEV"
ARGS="--mission ${1:-off}"
[ -n "$BOTTOM" ] && ARGS="$ARGS --bottom $BOTTOM"
[ -n "$SIDE" ] && ARGS="$ARGS --source $SIDE"
[ -n "$ROBOT" ] && ARGS="$ARGS --robot $ROBOT"
[ "$2" = "lane" ] && ARGS="$ARGS --lane"
setsid -f nohup python3 mission_pi.py $ARGS > logs/mission_pi.out 2>&1 < /dev/null
sleep 3
pgrep -af "python3 mission_pi.py" || { echo "NOT RUNNING"; tail -20 logs/mission_pi.out; exit 1; }
tail -3 logs/mission_pi.out
