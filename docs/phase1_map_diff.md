# MIT Bengaluru testbed · Phase 1

The reference images are kept locally under `refs/`. The image links and clickable map below need those local files. The Stage 1 build from a clean clone needs only the tracked scene JSON and road OBJ.

The network includes the roads traced from the [extension screenshot](../refs/gmaps_extension.png). The [clickable map review](phase1_map_review.html) documents the original selection.

## Extension

The overlap registers the extension to the original ENU frame and provisional scale. The displayed Google Maps area and perimeter describe the selection. The lane width remains an assumed 3.25 m.

- The west spine runs behind the convention centre and beside the five added building blocks. It reaches the road along the end of the sports field at `ext_top_end`. The opposite spine follows the sports facilities. The two short roads between the upper blocks join it at `ext_gap1_join` and `ext_gap2_join`.
- `ext_approach` continues at the former `N_cut` terminal to the new boundary. `ext_garden_spur` adds the short approach at the convention centre's garden corner. The older roads join these additions at existing points on their centrelines.
- Eight extension segments carry uncertain vehicle access in the scene. Roofs and shadows obscure parts of `ext_west_lower`, `ext_west_middle`, `ext_sports_lower`, `ext_sports_upper` and `ext_lower_crossing`. Landscaping and clearance are unclear on `ext_court_crossing`, `ext_gap1` and `ext_gap2`. The simulation includes both directions on all eight. The three new boundary ends have simulated returns with unverified physical turning room.
- `EXT_B01` through `EXT_B05` are approximate building polygons, numbered from the sports field end toward the convention centre. Their scene names are unset. Roof recesses, internal courtyards and spaces beyond the yellow outline have no identifiable connecting road in the supplied views.

The road added in NetEdit runs from the court crossing at `J1` to the top access at `J2`. Its court endpoint was snapped about 2 m to the crossing. It now has three segments so both short roads can meet it at T-junctions. The first segment retains edge IDs `E0` and `-E0`. Road bends were rounded and SUMO uses more points to draw junction corners and turning lanes. The original NetEdit save is preserved as [campus_netedit_original.net.xml](../network/campus_netedit_original.net.xml).

Load the optional building polygons with `sumo-gui -n network/campus.net.xml -a network/extension_buildings.add.xml` from the project root.

## Original selection

The yellow selection in [the satellite screenshot](../refs/gmaps_satellite.png) defines the extent. The [campus plan](../refs/mitblr_map.png) supplies block numbers and hints about connections under shadows. The result is a hand trace for visual review. Neither image establishes public access, exact curb positions, direction signs or a complete inventory of drivable passages.

## Registration and scale

Image coordinates below are pixels from the upper left, right and down. Rotating the satellite view clockwise about 45° brings the academic spine close to the plan orientation. Names like north_3 describe the plan orientation. The ENU frame uses the original satellite orientation, assuming north is up. The plan's north arrow conflicts with this alignment. No GPS origin or surveyed heading is available.

| Tie point | Plan px | Satellite px | Distance from central junction, plan → satellite px | Ratio |
|---|---|---|---|---|
| Central junction / small circle | 590,590 | 255,309 | 0 → 0 | — |
| B11 envelope centre | 520,479 | 108,272 | 131 → 152 | 1.16 |
| B01-side large circle centre | 498,885 | 439,660 | 309 → 396 | 1.28 |
| Outer bend near B05 and east access | 868,835 | 717,262 | 371 → 464 | 1.25 |

These approximate ratios vary by about 10% from minimum to maximum. Changed footprints, an indistinct junction on the plan and perspective in the photograph can all shift the picks. Do not stretch the plan by a single factor to locate individual junctions. The large circle centre is a registration point outside the selection.

**Metric scale is provisional.** The supplied measurement fields are blank. Assume 3.25 m per lane and take roughly 13 px across the narrow approach near satellite (200,77) as a proxy for 6.50 m of pavement. The yellow margins may include shoulders. This gives 0.50 m/px, with no independent calibration. A future measured span in metres divided by its satellite pixel length replaces the proxy in [trace.py](../network/trace.py). Update its scale metadata too, regenerate with `python3 network/trace.py`, then rebuild and revalidate. Regeneration overwrites the four plain XML files and `campus_trace_spec.json`. The [Stage 1 exporter](../isaac_sim/README.md) writes `campus_scene_spec.json` from the current saved network.

The small circle is (0,0). For satellite pixel (u,v), E = (u−255) × 0.50 and N = (309−v) × 0.50 metres. Up is zero. SUMO normalization is disabled, so add [0,0] to scene coordinates. Edge shapes are road centrelines before SUMO trims junctions and offsets lanes. Polygons approximate envelopes, including some courtyards. B05 is subdivided to show passages.

## Landmark and road comparison

IDs below refer to scene polygons or segment names. Each segment has an _f and _r edge. A new or missing feature means a difference between images. Their capture dates are unknown.

| Area | Visible difference and treatment |
|---|---|
| B11 / CC, convention centre near (120,267) | The plan shows a rectangle and green plot. The satellite shows a circular roof, fan-shaped forecourt and a transverse strip along the roof. Trace both side roads, rear, curved garden edge and CC_front through CC_W and CC_E. The selected north_access bends at CC_fork and runs off the top of the screenshot. |
| R_N, R_E, R_S, R_W near (255,309) | A circular island replaces the plan's broad junction in the satellite view. Four curved links capture the ring. The elongated planted strip towards the plaza has paths on both sides, island_W and island_E, connecting at plaza_N and via the short island_head. |
| B02, curved block near (214,500) | The drawing shows a loop and further roads west of B02. The satellite selection ends across its median approach at (265,459). Include B2_approach only. The building and the rest of the loop lie outside. |
| B03 and B04 near (352,307) and (462,231) | The plan's paired bars appear as dense roofs with recesses. Split the outer road at N34 and N45 and the amphitheatre side at A34 and A45. Include gap_34 and the offset gap_45. The latter bends around a planted corner. |
| B05_N, B05_C, B05_E, B05_S, Srishti side | The plan shows connected angular wings and a clear outer road. Roofs in the satellite view nearly touch the yellow edge beyond E5. Trace the rounded north_5 bend, inferred outer_5 and outer_5s, and the dark transverse opening B5_cross between B5_inner and outer_mid. The plan suggests an overhead or building connection here. Clearance is unknown. |
| B06 and B07 near (578,360) and (525,440) | Trace gap_67 between the blocks, gap_56a and gap_56b beside B05, and separate perimeter junctions S56, S67 and S17. The satellite shows narrower gaps than the schematic. |
| Amphitheatre near (432,387) | The satellite shows stepped seating in the plan's triangular court. Both long sides, the rounded tip A_end and A_stage form a circuit via the plaza. The steps, internal garden walks and roof recesses lack a visible through road. |
| B01, round roof near (480,535) | B01 is a local alias for the round block. The printed numeral is indistinct. The curved facade and green triangle differ from the plan. Include B1_front, B1_link, gap_17 and the diagonal to the large circle. A curved shadow beside the facade does not establish another road. |
| Large circle near (439,660) | A larger island and curved approaches are visible. Only the selected rim between arc_W_cut and arc_E_cut is traced, with junctions at arc_N and arc_S. The rest of the circle and the route to plan gate 22 are outside. |
| SE to E_cut | At (717,262) the selection follows a narrow leg to a rounded elbow near (811,480), then widens towards (1016,406). The plan shows a parking layout and a road beyond the end. Neither individual parking aisles nor a further junction can be resolved inside the selection. |

The plan's B09–B10, B12–B16, track, peripheral roads and gate 22 are beyond the selected area. No link is continued across a yellow boundary to complete a loop. White handles on the outline are selection vertices, not evidence of intersections.

## Review flags

- **Uncertain access** applies to CC_front, island_E, B1_front, gap_17, gap_34, gap_45, gap_56a, gap_56b, gap_67, B5_cross, outer_5 and outer_5s. These 12 centreline estimates are active in both directions and tagged `access_unverified`. Some strips may be pedestrian paving, covered links or too narrow for the assumed width. Check B5_cross and the outside of B05 first. Labels, roofs and trees prevent confirmation of every intersection.
- **Possible direction restrictions** apply to both circles, the median on B2_approach and any divided boom gate at the access ends. All arcs and approaches retain one lane per direction. No gate operation, one-way rule or passing via an opposite lane is encoded.
- **Boundary returns** are N_cut (image top), B2_cut (median approach), E_cut (outer access), arc_W_cut and arc_E_cut (clipped circle). Each has an explicit simulated U-turn to avoid trapping an arriving edge. Physical turning room and permission are unverified. No other immediate U-turn is requested.
- Unmarked junctions use SUMO priority defaults and all onward turns. Default speeds are simulation defaults. Netconvert reduces speed locally on tight curves. The connectivity check uses compiled edge-to-edge movements, including the assumed returns. It cannot verify field access.

Inspect the current save with `sumo-gui -n network/campus.net.xml` or `netedit -s network/campus.net.xml`. To validate the original trace, use a separate checkout and run `network/build_net.sh` followed by `python3 eval/validate_network.py`. Rebuilding in place replaces the later NetEdit save.
