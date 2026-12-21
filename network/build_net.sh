#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
netconvert --lefthand --offset.disable-normalization \
  --node-files nodes.nod.xml --edge-files edges.edg.xml \
  --type-files types.typ.xml --connection-files connections.con.xml \
  --no-turnarounds.except-deadend \
  --junctions.corner-detail 10 --junctions.internal-link-detail 12 \
  --output-file campus.net.xml
