# CMU Cohon Center pool (`CMU_Cohon_Pool`)

Built by `tools/build_cmu_pool.py`; run it again to rebuild. This is a reconstruction from the Osprey bags of 2026-11-15, not from drawings: no public floor plan or schematic of the pool exists. The CMU building maps show the pool only as a single rectangle.

- **Units and frame:** meters, +Z up. The origin is the centre of the water surface. The long axis is X, with the deep end at −X and the shallow end at +X.
- **Per-material files:** `by_material/` holds one OBJ per material for Stonefish, as for Woollett.
- **Bag odom → model (main bag `rosbag_osprey_2026.11.15_14.13.38`):** X = −y_odom − 7.98, Y = x_odom − 6.38, Z = z_odom − 0.10. This uses the drift-corrected odom (see below). The robot starts at X = −7.98, Y = −6.38, facing +Y, about 0.7 m off the −Y wall.

## Dimensions

| Item | Value | Source | Uncertainty |
|---|---|---|---|
| Width (wall to wall, Y) | 14.16 m | Stereo plane fits of both walls (`bags/main/analysis`) after drift correction | ±0.2 m |
| Deep floor | 3.665 m (12.0 ft) | DVL: 22k beam hits, flat to ±3 cm over X −11.4 … −4.2 | ±0.03 m relative; ±0.1 m from the surface offset |
| Deep end wall → ramp start | 7.25 m (ramp starts at X = −4.18) | DVL and camera agree | ±0.2 m |
| Ramp | 17.0° (0.31 m/m) | Lane lines reprojected into 1,800 frames, binned by y; DVL hits at the ramp foot | ±0.7° |
| Shallow floor | 1.90 m (ramp top at X = +1.59) | Camera, grazing views only | ±0.2 m |
| Length | 22.86 m (25 yd) | **Assumed** from the CMU website. Only the deep end wall was seen; the far wall in the down-pool view fits anything from 20.5 to 25 m. | — |
| Freeboard (deck) | 0.30 m | **Assumed** | — |

## Markings (all dark 1" tile)

- **Long lines:** 3 lines along X at Y = −2.95, 0 and +2.95. Measured at odom x = 6.25 and 9.20 by reprojection; the third (≈3.3) is seen only on the ramp, and its position follows from the 2.95 m spacing. The lines run from the deep wall, up the ramp, onto the shallow section. Their end at the shallow wall was never seen, so it is modelled as a T bar 2 m from the wall (FINA).
- **Cross lines:** 3 lines along Y at X = 0.82, 3.02 and 5.17, each spanning Y ±5.55 with T bars, which leaves 1.5 m to the walls.
  - The first (on the ramp) was measured in 4 frames, at X 0.82 ± 0.1.
  - The second was located from its wall plus, at X 3.02 ± 0.2.
  - The third is **assumed** at the same 2.15 m (7 ft) spacing.
- **Wall pluses:** at each cross line, centred 0.7 m below the surface. They were seen on the +Y (window) wall only; the model mirrors them onto −Y.
- **Waterline band:** 10" tall, centred on the surface.
- **Not modelled:**
  - Lane ropes, which run along Y. They were seen at odom y = −3.9, −6.0 and −8.2, i.e. model X = −4.1, −2.0 and +0.2, about 2.13 m (7 ft) apart.
  - Gutters, starting blocks and the floor drain.

## Features

- **Underwater window:** on the +Y wall at X = −9.26, centred 1.5 m deep, 0.9 × 1.0 m, with a stainless frame.
- **Ladder:** on the +Y wall at X = −10.64 to −10.18. The bottom rung is about 1.25 m deep.
- **Walls and floor:** light 1" tile. The floor-to-wall cove is not modelled; the corners are sharp.

## Method (scripts in `bags/main/analysis/pool_reconstruction/`)

1. **Drift:** the EKF along-x drift model from `bags/main/analysis` (3.1 % of along-x transit, up to 1.6 m by the end) is removed from odom. Before this, every floor line showed up doubled 0.6–0.7 m apart; after it each is a single line.
2. **Floor depth from the DVL:** the four beam ranges are projected with the EKF attitude. The beam azimuths were self-calibrated: beam 0 at 135° brings the 4 beams to 2.4 cm median spread across ±20° pitch, against 9–12 cm for the other candidates. All six submerged dives saw only the flat deep section.
3. **Floor markings from the camera:** line pixels (blackhat filter) are reprojected onto the floor and fitted with a parametric profile and per-bin heights. The cross line and the ropes come from Hough segments. The ropes float, so they are intersected with the surface plane; the cross line is intersected with the floor profile.
4. **Wall features:** the corner, window, ladder and pluses are triangulated against the stereo-fitted wall plane. The camera's angular scale reads about 6 % large underwater: the floor/wall junction triangulates 0.23 m below the DVL floor, which matches the 4.7 % stereo-vs-DVL scale found earlier. The lateral camera measurements are corrected by 0.94.
5. **Validation:** the finished model is projected back into real frames (`validation_overlay.png`). The window, corner, floor/wall junctions, ramp knee, lane lines on the deep floor and the ramp, the cross line and the pluses all land on the imaged features.

## Known gaps

- **Shallow end:** its depth (±0.2 m), the pool length, and the far wall's details were viewed only from about 20 m away at grazing angles.
- **Lateral (y) EKF drift:** it cannot be observed from the end walls. The lane-line maps from separate time windows agree to about 0.1 m, so it is small.
- **Water surface vs odom zero:** taken as +0.10 m, from the floating vehicle reading z ≈ +0.07 … +0.15. This shifts all depths together.
