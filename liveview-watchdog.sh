#!/bin/bash
# Watchdog for muse-liveview: if the HTTP status endpoint stops answering,
# restart the service. Guards against the server process wedging (frozen
# threads) while systemd still sees it as "active".
TS=/data/muse-services/tailscale/tailscale
SOCK=/data/muse-services/tailscale/tailscaled.sock
fails=0
while true; do
  IP="${LIVE_VIEW_BIND:-$($TS --socket=$SOCK ip -4 2>/dev/null | head -1)}"
  if [ -n "$IP" ] && curl -s -m 5 -o /dev/null "http://$IP:8080/status"; then
    fails=0
  elif [ -n "$IP" ]; then
    fails=$((fails+1))
    echo "liveview status check failed ($fails/3)"
    if [ "$fails" -ge 3 ]; then
      echo "restarting muse-liveview"
      systemctl restart muse-liveview
      fails=0
      sleep 30
    fi
  fi
  sleep 45
done
