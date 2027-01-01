#!/bin/bash
# Diagnostic helpers for netns_run.sh. nx() executes inside a node namespace.
# MIT License; Copyright (c) 2027 Charon contributors.

netns_wait_capture() {
  local pid=$1 log=$2 attempt
  for ((attempt=0; attempt<40; attempt++)); do
    if ! kill -0 "$pid" 2>/dev/null; then
      cat "$log" >&2
      return 1
    fi
    grep -q 'listening on' "$log" 2>/dev/null && return 0
    sleep 0.05
  done
  echo "tcpdump did not become ready; see $log" >&2
  return 1
}

netns_snapshot() {
  local node=$1 table
  echo '--- links, MAC addresses and interface counters'
  nx "$node" ip -d -s link show 2>&1 || :
  echo '--- addresses / routes / neighbours'
  nx "$node" ip -br addr 2>&1 || :
  nx "$node" ip route show 2>&1 || :
  nx "$node" ip neigh show 2>&1 || :
  echo '--- bridge ports / forwarding database'
  nx "$node" bridge -d link show 2>&1 || :
  nx "$node" bridge fdb show 2>&1 || :
  if [ "$BATMAN" = on ]; then
    # Some kernel/feature combinations omit individual tables. Keep their
    # error messages, then continue collecting the other independent evidence.
    for table in interface neighbors originators transtable_local transtable_global \
                 dat_cache claimtable backbonetable statistics; do
      echo "--- batctl $table"
      nx "$node" batctl -m bat0 "$table" 2>&1 || :
    done
  fi
}
