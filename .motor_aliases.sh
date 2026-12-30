# Folder-specific motor bench-test commands for /home/shubh/Storage/drone
# Usage:
#   m1 20 2      -> spin M1 at 20% for 2s
#   m2 50% 1.5s  -> spin M2 at 50% for 1.5s
#   m3 100 3     -> spin M3 at 100% for 3s
#   m4 40        -> spin M4 at 40% for 2s (default duration)
#   m4           -> spin M4 at 20% (default duty) for 2s (default duration)
#   mstop        -> stop all motors
#   mseq         -> run M1..M4 sequentially at 20% for 2s each

_drone_motor() {
    local motor="$1"
    local duty="${2:-20}"
    local seconds="${3:-2}"
    duty="${duty%\%}"
    seconds="${seconds%s}"
    python3 /home/shubh/Storage/drone/communication/scripts/motor_cmd.py "M${motor} ${duty} ${seconds}"
}

m1() { _drone_motor 1 "$@"; }
m2() { _drone_motor 2 "$@"; }
m3() { _drone_motor 3 "$@"; }
m4() { _drone_motor 4 "$@"; }
mstop() { python3 /home/shubh/Storage/drone/communication/scripts/motor_cmd.py STOP; }
mseq() { python3 /home/shubh/Storage/drone/communication/scripts/motor_cmd.py SEQ20; }
