# Stage 1 campus world

Stage 1 contains the ground, asphalt, lane markings and estimated building blockouts. Treat every image-derived footprint, its dimensions and its position as estimates. The initial heights all use an assumed 12 m. The apparent map scale inherits the provisional scale of the SUMO network.

## Export on the laptop

From the project root, run:

```bash
python3 scripts/net_to_scene_spec.py
python3 isaac_sim/build_stage1_usd.py --dry-run
```

The exporter uses the installed SUMO tools (`sumolib` via the Python import path or `$SUMO_HOME/tools`) and system GEOS 3.10 or newer. On the configured Ubuntu laptop, SUMO tools are in `/usr/share/sumo/tools`. The USD builder's dry run uses the Python standard library.

The exporter reads the most recent saved `network/campus.net.xml` directly. It subtracts the declared SUMO offset to recover local ENU and records that offset in `network/campus_scene_spec.json`. It writes the road surface in `isaac_sim/roads_base.obj` at Z = 0.02 m. The dry run verifies that these two artifacts match and checks the bounds, lane and junction geometry, building footprints and road faces.

The default estimated building footprints come from `network/campus_trace_spec.json`. Supply `--buildings path/to/estimates.json` to use another JSON file with a `buildings` array of IDs, optional names, `footprint` arrays of ENU XY pairs and optional `height_m` values. The exporter also understands the trace's legacy `polygon` field. Use `--no-buildings` for a road-only export.

The traced SUMO sources and current NetEdit save have separate roles. Exporting Stage 1 reads the NetEdit save as-is. Rebuilding from the traced SUMO inputs can replace that save with the traced topology.

## Build and inspect on ceam

The tracked scene JSON and OBJ supply all geometry for this build. From a shell on `ceam`, run:

```bash
cd /home/ceam/v2x &&
  /home/ceam/isaacsim/python.sh isaac_sim/build_stage1_usd.py --headless &&
  test -s isaac_sim/campus_master.usd &&
  test -s isaac_sim/layers/roads_base.usd &&
  test -s isaac_sim/layers/buildings.usd
```

The headless command uses the bundled OpenUSD bindings directly when available. If Kit is needed to load them, it starts headless with `multi_gpu=False` and `active_cuda_gpus=[0]` and closes after the build. The master references both asset layers by relative path. All three USD files are read-only and ignored by Git. A rerun with identical inputs verifies the existing baseline. Use `--rebuild` for an intentional Stage 1 update.

In the existing WebRTC livestream, choose **File → Open** and enter `/home/ceam/v2x/isaac_sim/campus_master.usd`. Select the **Overview** camera in the viewport if needed. The builder's `--open` option is for machines with a local display.

## Compose later stages

Use a separate USD file for each later stage. Set its stage metadata to metre units and Z up, then sublayer `campus_master.usd` or the preceding stage. Use the new root layer as the edit target and author the later stage's prims there. Keep the Stage 1 files together at their original relative paths so the references resolve.
