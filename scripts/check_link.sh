#!/usr/bin/env bash
# Is this link good enough to measure recovery latency over?
#
# The trials time how long the stack takes to react to a barrier, and the
# policies being compared differ by roughly 0.17 s per event. A transport that
# adds jitter on that order does not slow the experiment down -- it destroys
# the thing the experiment measures.
#
#   scripts/check_link.sh              idle only, ~40 s
#   scripts/check_link.sh --load       idle, then again under the lidar's
#                                      real bitrate, ~2 min   <- the real test
#
# --load needs ssh to the Jetson (over any interface) and copies a small UDP
# sender there. Nothing it does moves the robot.
#
# The bar: p99 round trip under 30 ms, loss 0. 30 ms is under a fifth of the
# 0.17 s effect and cannot flip a comparison. An IDLE link tells you almost
# nothing -- measured on this hardware, 5 GHz went from a 6 ms median idle to a
# 215 ms p99 under load (2026-09-07).
set -o pipefail
WIRED_IP=${WIRED_IP:-192.168.123.174}
WIFI_IP=${WIFI_IP:-192.168.50.119}          # Jetson wlan1, the 5 GHz one
SINK_IP=${SINK_IP:-192.168.50.211}          # this machine, on the wifi subnet
MBPS=${MBPS:-20}                            # measured lidar bitrate, 2026-09-07
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT

pctl() {   # pctl <label> <rtt file> <sent count>
    /usr/bin/python3 - "$1" "$2" "$3" <<'PY'
import sys
label, path, sent = sys.argv[1], sys.argv[2], int(sys.argv[3])
v = sorted(float(x) for x in open(path) if x.strip())
if not v:
    print(f"  {label:<22} no replies"); raise SystemExit
p = lambda q: v[min(len(v)-1, int(len(v)*q))]
loss = (sent - len(v)) / sent * 100
verdict = "OK" if (p(.99) < 30 and loss == 0) else "FAIL"
print(f"  {label:<22} p50 {p(.5):6.2f}  p90 {p(.9):7.2f}  p99 {p(.99):8.2f}  "
      f"max {v[-1]:8.2f} ms  loss {loss:.2f}%   {verdict}")
PY
}

ping_to() {   # ping_to <ip> <count> -> writes rtts to $TMP/rtt
    ping -c "$2" -i 0.2 -W 1 "$1" 2>/dev/null \
        | grep "time=" | sed 's/.*time=//;s/ ms//' > "$TMP/rtt"
}

echo "== route to the robot =="
R=$(ip route get "$WIRED_IP" 2>/dev/null | head -1); echo "  $R"
DEV=$(echo "$R" | grep -o 'dev [^ ]*' | awk '{print $2}')
case "$DEV" in
  wl*) echo "  going out over WIFI ($DEV) -- the wired link is not up" ;;
  *)   echo "  wired ($DEV)" ;;
esac

echo
echo "== idle, 150 pings each =="
for pair in "wired $WIRED_IP" "wifi 5GHz $WIFI_IP"; do
    ip=${pair##* }; lbl=${pair% *}
    ping -c1 -W2 "$ip" >/dev/null 2>&1 || { echo "  $lbl ($ip) does not answer"; continue; }
    ping_to "$ip" 150; pctl "$lbl idle" "$TMP/rtt" 150
done

[ "${1:-}" = "--load" ] || { echo
  echo "  Idle numbers only. Re-run with --load before trusting them:"
  echo "    scripts/check_link.sh --load"
  exit 0; }

echo
echo "== under load: ${MBPS} Mbps Jetson -> here, the lidar's measured bitrate =="
cat > "$TMP/blast.py" <<'PY'
import socket, sys, time
dst, port, mbps, secs = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
pkt = b"x" * 1400
pps = mbps * 1e6 / 8 / len(pkt)
burst, interval = 20, 20 / pps
end = time.time() + secs; n = 0; nxt = time.time()
while time.time() < end:
    for _ in range(burst):
        try: s.sendto(pkt, (dst, port)); n += 1
        except OSError: pass
    nxt += interval
    d = nxt - time.time()
    if d > 0: time.sleep(d)
    else: nxt = time.time()
print(f"  sent {n*len(pkt)*8/secs/1e6:.1f} Mbps", flush=True)
PY
scp -q "$TMP/blast.py" "unitree@${WIRED_IP}:/tmp/blast.py" 2>/dev/null \
  || scp -q "$TMP/blast.py" "unitree@${WIFI_IP}:/tmp/blast.py" \
  || { echo "  could not copy the sender to the Jetson"; exit 1; }

/usr/bin/python3 - 5999 40 > "$TMP/sink.txt" 2>&1 <<'PY' &
import socket, sys, time
port, secs = int(sys.argv[1]), float(sys.argv[2])
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
s.bind(("0.0.0.0", port)); s.settimeout(1.0)
end = time.time() + secs; n = b = 0
while time.time() < end:
    try: d, _ = s.recvfrom(2048); n += 1; b += len(d)
    except socket.timeout: pass
print(f"  received {b*8/secs/1e6:.1f} Mbps, {n} packets", flush=True)
PY
SINK=$!
sleep 1
ssh -o ConnectTimeout=8 "unitree@${WIRED_IP}" \
    "python3 /tmp/blast.py ${SINK_IP} 5999 ${MBPS} 35" > "$TMP/blast.txt" 2>&1 &
BLAST=$!
sleep 3
ping_to "$WIFI_IP" 150
wait $BLAST 2>/dev/null; wait $SINK 2>/dev/null
sed 's/^/  /' "$TMP/blast.txt" | tail -1
cat "$TMP/sink.txt"
pctl "wifi 5GHz UNDER LOAD" "$TMP/rtt" 150

echo
echo "  A FAIL above means: use the wired link for any trial whose recovery"
echo "  latency is recorded. Wifi stays fine for gate 1, gate 3, camera"
echo "  calibration and zone drawing -- none of those are timed."
