# Wrist Enclosure v11 (Radar + PPG)

3D-printed wrist-worn enclosure for the radial-pulse prototype. It stacks the radar board **PCB_FYP_R1** (Infineon BGT60TR13C) above the optical board **PCB_PPG** (ams OSRAM SFH 7018A LED + 2 × Vishay VEMD8080 photodiodes). Both sensors face the skin over the radial artery, and the device is worn on a standard 22 mm watch strap.

v11 has been printed and test-fitted: the boards, the 3 mm radar spacing and the lid all fit.

![Exploded view of the v11 enclosure](Images/exploded_view.png)

*Exploded view (top to bottom): M3 screws, top enclosure cover, Li-Po battery with JST-XH plug, radar PCB, PPG PCB, brass heat-set inserts, bottom enclosure with PPG snap latches, spring bars. A vector version is in `Images/exploded_view.pdf`.*

## Key numbers

| Item | Value |
| --- | --- |
| Body (L × W × H) | 54.3 × 39.7 × 18.7 mm (50.1 mm across the strap lugs) |
| Radar antenna face to skin | 3.36 mm in the model; the printed part fits the 3 mm target |
| Radar window | Open aperture, no plastic in the beam (±40° cone + 0.5 mm margin) |
| PPG LED to skin | Flush with the skin face (0.00 mm) |
| PPG photodiodes to skin | 0.07 mm |
| Floor under the PPG board | 0.60 mm |
| Photodiode centre to radar antenna | 13.0 mm along the artery |
| Base / lid split | Z = 4.26 mm (radar board component face) |
| Strap | 22 mm spring bars, lugs centred between the two sensors |

The coordinate frame used throughout: **X** along the forearm (radial artery), **Y** across the wrist (strap direction), **Z** up from the skin, with Z = 0 the skin-contact face.

## Folder contents

| Folder / file | What it is |
| --- | --- |
| `CAD/wrist_enclosure_base_v11.step` | Bottom enclosure (PPG holder, radar seat, insert bosses, strap lugs) |
| `CAD/wrist_enclosure_lid.step` | Top enclosure cover with the battery cradle. Unchanged since v4, so a lid printed for v4–v9 can be reused |
| `CAD/wrist_enclosure_assembly_v11.step` | Full assembly: base, lid, both PCBs, battery, screws, inserts, spring bars |
| `Print/wrist_enclosure_base_v11.stl` | Print file, skin face down on the bed |
| `Print/wrist_enclosure_lid.stl` | Print file, already flipped: flat top face down on the bed |
| `Images/` | Exploded-view figure (PNG 600 dpi + PDF), section view, PPG holder, detail views, wrist-side view |
| `Generator/wrist_enclosure.py` | Parametric generator that builds every file above and runs the design checks |
| `Generator/meshcsg_fallback.py` | Pure-Python CSG kernel used when CadQuery is not installed |
| `Generator/export_stl.py` | Writes the watertight print STLs |
| `Validation/validation.md`, `.json` | Results of the 51 automated design checks |

The STEP and STL files come from the built-in faceted kernel, so round features (holes, fillets) are made of flat facets. This makes no practical difference at print resolution.

## Bill of materials (enclosure hardware)

| Qty | Part | Notes |
| --- | --- | --- |
| 1 | Bottom enclosure (printed) | `Print/wrist_enclosure_base_v11.stl` |
| 1 | Top enclosure cover (printed) | `Print/wrist_enclosure_lid.stl` |
| 3 | M3 × 14 socket head cap screw, ISO 4762 | From the top, through the lid and radar PCB |
| 3 | M3 brass heat-set insert (TA1749, H 3 mm, OD 4.2 mm) | In Ø4.0 × 3.5 mm pockets; 2.9 mm of thread engagement |
| 1 | Li-Po battery 702035 (3.7 V) with JST-XH 2-pin plug | Clips into the cradle in the lid |
| 1 | 6-pin, 0.5 mm pitch FFC | PPG J1 → radar J3, through the +Y wall channel |
| 2 | 22 mm watch spring bars | Bar axis at Z = 3.0 mm |
| 1 | 22 mm watch strap | |

## Assembly

1. Cut the radar board's P1 header pins to ≤ 1.0 mm below the board.
2. Heat-press the 3 brass inserts into the base, flush with the PCB seat.
3. Plug the FFC into the PPG board and close the J1 connector lid flat. A raised lid hits radar part C3.
4. Press the PPG board onto its two pegs, connector toward the lift notch, until all 5 latches click.
5. Lay the radar board on the base rim, with the printed pin through the +X/+Y hole. Plug the FFC into J3.
6. Clip the battery into the lid cradle, plug it into J1, and close the lid straight down.
7. Fit the 3 × M3 × 14 screws. Fit the spring bars and strap.

## Design notes

- **Stacked layout.** The PPG board sits under the radar board, so the body stays 54 mm long. The radar height is set by the tallest pair of parts that overlap between the two boards: radar U5 over PPG U1, both 1.13 mm TSSOP in the models. The resulting stack is 0.6 mm floor + 1.2 mm PPG board + 1.13 + 0.2 gap + 1.13, which puts the radar board at Z 4.26 and the antenna face at 3.36 mm in the model.
- **PPG holder.** Two cone pegs locate the board. It is held by 3 end latches and 2 radar-side latches, each on a 5.8 × 0.8 mm beam that flexes sideways. The snap-in strain is 1.0–1.6 %, 2.3 % worst case. The LED and photodiodes sit in their own windows, with a light barrier between them.
- **Fixing.** Three M3 screws clamp the radar board between the lid and the base inserts. The fourth board hole takes a printed locating pin.
- **Strap lugs.** These sit between the two sensors, so the −X lug clears the USB-C plug.
- **Closest clearance.** One check is flagged: radar U5 is 0.20 mm above PPG U1 by bounding box, below the 0.5 mm design margin but not touching. The other 50 checks pass. See `Validation/validation.md`.

## Regenerating the files

Requires Python 3 with `numpy` and `matplotlib`. CadQuery is optional; with it installed, the STEP files have exact curved surfaces.

```bash
cd Enclosures/Wrist_Enclosure_v11/Generator
python wrist_enclosure.py --out out              # STEP files, validation report, previews
python export_stl.py                             # print STLs into ../Print
```

The generator reads the two PCB models from this repository (`PCB/Fabrication/PCB_FYP_R1.step` and `PCB/PPG_DEV_Board/Fabrication/PCB_PPG.step`) to build the assembly. Use `--pcb-dir <folder>` to point it at other copies. Dimensions are parameters at the top of `wrist_enclosure.py`, and can be overridden from the command line, for example `--set radar_gap=3.5`.

## Revision history

| Version | Change |
| --- | --- |
| v4–v8 | Earlier iterations. The lid is unchanged from v4 on |
| v9 | PPG latches moved onto sideways-flexing beams; radar 4.75 mm from the skin |
| v10 | Alternative with the PPG beside the radar (exactly 3.0 mm, but 70.9 mm long). Not adopted |
| v11 | Still stacked; radar 3.36 mm in the model. LED flush with the skin, PPG 1.2 mm closer to the radar, strap lugs moved. Base only. **Printed and fitted** |
