#!/bin/bash
# MIT License; Copyright (c) 2027 Charon contributors.
# Exercises the actual helpers without requiring network namespaces or root.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
source "$HERE/../sim/netns_diagnostics.sh"
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
BATMAN=on
nx() {
  local node=$1; shift
  printf '%s:' "$node" >> "$TMP/calls"
  printf ' <%s>' "$@" >> "$TMP/calls"
  printf '\n' >> "$TMP/calls"
  # Simulate a kernel without the optional DAT table. Collection must continue.
  if [ "${1-}" = batctl ] && [ "${4-}" = dat_cache ]; then
    echo 'DAT not supported' >&2
    return 1
  fi
  echo "node=$node $*"
}
netns_snapshot 2 > "$TMP/snapshot"
grep -Fq '2: <ip> <-d> <-s> <link> <show>' "$TMP/calls"
grep -Fq '2: <bridge> <-d> <link> <show>' "$TMP/calls"
grep -Fq '2: <batctl> <-m> <bat0> <originators>' "$TMP/calls"
grep -Fq '2: <batctl> <-m> <bat0> <transtable_global>' "$TMP/calls"
grep -Fq 'DAT not supported' "$TMP/snapshot"
grep -Fq 'node=2 batctl -m bat0 statistics' "$TMP/snapshot"
echo 'PASS: all state collected for the selected node after optional-table failure'

: > "$TMP/calls"
BATMAN=off
netns_snapshot 1 > "$TMP/snapshot"
! grep -q '<batctl>' "$TMP/calls"
grep -Fq '1: <ip> <neigh> <show>' "$TMP/calls"
echo 'PASS: plain L2 mode keeps its network diagnostics without BATMAN queries'

echo 'tcpdump: listening on any' > "$TMP/capture.log"
netns_wait_capture "$$" "$TMP/capture.log"
echo 'PASS: ready capture accepted'
echo 'tcpdump: permission denied' > "$TMP/capture.log"
if netns_wait_capture 999999999 "$TMP/capture.log" 2> "$TMP/error"; then
  echo 'FAIL: dead capture was accepted' >&2
  exit 1
fi
grep -Fq 'permission denied' "$TMP/error"
echo 'PASS: failed capture rejects the run and preserves its error'
