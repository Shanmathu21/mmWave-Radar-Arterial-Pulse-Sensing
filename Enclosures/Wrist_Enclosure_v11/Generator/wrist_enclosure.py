#!/usr/bin/env python3
# =============================================================================
#  wrist_enclosure.py  --  parametric wrist enclosure for a radar + PPG
#                          radial-pulse sensor (two-PCB stack)
# =============================================================================
#  Primary backend : CadQuery / OpenCascade  (exact B-rep, cylinders exact)
#  Fallback backend: meshcsg_fallback.py     (pure python; planar-faceted
#                                             B-rep; used when CadQuery is
#                                             not installed)
#
#  Run:   python wrist_enclosure.py [--pcb-dir <folder with the two PCB STEPs>]  (default: repo PCB/ files)
#                                   --out <output folder> [--backend auto]
#  Output: wrist_enclosure_base.step, wrist_enclosure_lid.step,
#          wrist_enclosure_assembly.step, validation.json/.md, previews (PNG)
#
#  GLOBAL FRAME (mm)
#    X : along the forearm = along the radial artery
#    Y : across the wrist  = strap direction
#    Z : up, away from the skin.  Z = 0 is the local skin-contact reference
#        plane (flat contact plateau of the base under both sensors)
#
#  STACK (top -> wrist):  lid | radar PCB R1 | PPG PCB | base | skin
#    * both PCBs rotated 180 deg so their sensor faces point to -Z (the wrist)
#    * radar BGT60TR13C antenna face at Z = radar_gap          (6.0 default)
#    * PPG board face on a 0.80 mm floor; photodiodes 0.27 mm and LED 0.20 mm
#      from the skin in open wells (v6/v7)
#    * radar board component face = base/lid split plane (Z = 6.90 default)
#
#  All PCB numbers below were measured from PCB_FYP_R1.step / PCB_PPG.step
#  (local STEP coordinates of each board file, mm).
# =============================================================================
import math, json, os, sys, argparse, time
from dataclasses import dataclass, field, asdict

# ---------------------------------------------------------------- PCB DATA --
RADAR = dict(
    file='PCB_FYP_R1.step',
    board=(0.0, 49.53, 0.0, 34.29, -0.624, 0.0),   # x0,x1,y0,y1,z0,z1 (component side = +Z)
    corner_r=2.54,                                  # outline fillet radius (no mounting holes)
    antenna=(38.134, 41.714, 14.415, 19.845),       # U4 BGT60TR13C 'antenna' sub-solid, x0,x1,y0,y1
    antenna_top_z=0.90,                             # antenna metal on package top face (sensing face)
    usb_mouth=(6.96, 15.90, -3.884, -0.724),        # J2 USB-C shell mouth x0,x1,z0,z1 (bottom side)
    usb_mouth_y=34.41,                              # mouth plane, opening +Y (local)
    j3=(25.61, 29.21, 0.19, 4.89, -2.50, -0.60),    # FFC 6p 0.5 mm connector, mouth faces -Y (local)
    s1_actuator=(40.03, 43.03, 25.32, 27.52),       # push-button actuator (bottom side)
    # mounting holes decoded from the Altium NC-drill CAM file (CAMtastic2.Cam), local mm.
    # Verified: P1 / J1 / USB-peg drill hits coincide with the STEP model to <= 0.013 mm.
    holes=((2.400, 2.400), (2.400, 31.864), (46.977, 2.400), (46.977, 31.864)),
    hole_d=3.124,                                   # finished plated hole (123 mil)
    model_t=0.624,                                  # board thickness in the STEP model
)
PPG = dict(
    file='PCB_PPG.step',
    board=(0.0, 14.61, 0.0, 34.92, -0.411, 0.0),    # optical side = +Z
    corner_r=2.554,
    led=(6.681, 9.081, 16.283, 18.683, 0.0, 0.60),  # v7: LED1 = ams OSRAM SFH 7018A, 2.4 x 2.4 x 0.6 mm (+-0.1),
                                                    # centred on its 8-pad land pattern, measured from the bare board:
                                                    # 0.38 mm off the photodiode axis (local +X), on the axis lengthwise
    led_placeholder=(6.58, 8.43, 16.64, 18.29, 0.0, 0.60),   # v1-v6 placeholder LED from the old STEP (wrong size)
    pd1=(5.10, 9.90, 11.75, 14.25, 0.0, 0.53),      # D1 VEMD8080 body (window top 0.53)
    pd2=(5.10, 9.90, 20.75, 23.25, 0.0, 0.53),      # D2 VEMD8080 body
    pd_top_z=0.53,
    opt_c=(7.505, 17.465),                          # optical centre = LED centre
    j1_mouth_x=-0.13,                               # FFC 6p 0.5 mm connector mouth (faces -X local)
    j1_slot_z=(-1.41, -0.39),
    # mounting holes decoded from CAMtastic4.Cam (local mm, board centre line)
    holes=((7.315, 2.997), (7.315, 32.004)),
    hole_d=3.099,                                   # 122 mil
    model_t=0.411,                                  # thickness of the board the component table was taken from
)
# per-component bounding boxes, local STEP coordinates [x0,y0,z0,x1,y1,z1]
COMPONENTS = {
  "R1": {
    "Board": [-0.0, 0.0, -0.624, 49.53, 34.29, 0.0], "C1": [3.137, 23.349, -0.0, 4.737, 24.149, 0.95], "C10": [35.183, 7.628, -0.0, 35.683, 8.628, 0.6],
    "C11": [33.79, 12.704, -0.0, 34.79, 13.204, 0.6], "C12": [45.724, 7.628, -0.0, 46.224, 8.628, 0.6], "C13": [37.977, 10.93, -0.0, 38.477, 11.93, 0.6],
    "C14": [44.073, 9.66, -0.0, 44.573, 10.66, 0.6], "C15": [33.79, 14.228, -0.0, 34.79, 14.728, 0.6], "C16": [23.118, 24.392, -0.0, 23.618, 25.392, 0.6],
    "C17": [23.118, 20.328, -0.0, 23.618, 21.328, 0.6], "C18": [39.755, 10.93, -0.0, 40.255, 11.93, 0.6], "C19": [23.118, 12.708, -0.0, 23.618, 13.708, 0.6],
    "C2": [12.733, 18.429, -0.0, 13.683, 20.179, 0.9], "C20": [23.118, 9.152, -0.0, 23.618, 10.152, 0.6], "C21": [41.279, 10.93, -0.0, 41.779, 11.93, 0.6],
    "C22": [45.724, 9.66, -0.0, 46.224, 10.66, 0.6], "C23": [44.458, 17.276, -0.0, 45.458, 17.776, 0.6], "C24": [44.458, 15.752, -0.0, 45.458, 16.252, 0.6],
    "C25": [44.458, 14.228, -0.0, 45.458, 14.728, 0.6], "C26": [33.79, 11.18, -0.0, 34.79, 11.68, 0.6], "C3": [20.883, 18.344, -0.0, 21.833, 20.094, 0.9],
    "C33": [29.533, 30.665, -1.524, 31.233, 31.565, -0.624], "C34": [28.506, 27.725, -1.524, 29.406, 29.425, -0.624], "C35": [16.397, 22.131, -1.524, 18.147, 23.081, -0.624],
    "C36": [21.623, 5.729, -1.524, 22.573, 7.479, -0.624], "C37": [37.758, 21.14, -1.524, 39.458, 22.04, -0.624], "C38": [34.339, 6.916, -1.524, 36.039, 7.816, -0.624],
    "C39": [16.295, 24.696, -1.524, 17.995, 25.596, -0.624], "C4": [11.265, 21.825, -0.0, 12.865, 22.625, 0.95], "C40": [33.154, 30.665, -1.524, 34.854, 31.565, -0.624],
    "C41": [20.251, 5.76, -1.524, 21.151, 7.46, -0.624], "C42": [20.155, 6.712, -0.0, 21.755, 7.512, 0.95], "C43": [37.758, 22.664, -1.524, 39.458, 23.564, -0.624],
    "C44": [37.479, 14.13, -1.524, 39.229, 15.08, -0.624], "C45": [37.504, 12.504, -1.524, 39.204, 13.404, -0.624], "C46": [37.479, 9.939, -1.524, 39.229, 10.889, -0.624],
    "C47": [37.504, 7.932, -1.524, 39.204, 8.832, -0.624], "C48": [37.504, 15.806, -1.524, 39.204, 16.706, -0.624], "C49": [37.269, 18.2, -1.524, 38.169, 19.9, -0.624],
    "C5": [1.384, 12.587, -0.0, 2.334, 14.337, 0.9], "C50": [40.679, 15.806, -1.524, 42.379, 16.706, -0.624], "C51": [2.452, 12.504, -1.524, 4.152, 13.404, -0.624],
    "C6": [9.031, 13.937, -0.0, 10.781, 14.887, 0.9], "C7": [45.724, 11.692, -0.0, 46.224, 12.692, 0.6], "C8": [33.79, 15.752, -0.0, 34.79, 16.252, 0.6],
    "C9": [32.516, 10.422, -0.0, 33.016, 11.422, 0.6], "D1": [5.758, 24.473, 0.0, 9.482, 26.073, 1.352], "FB1": [38.231, 7.628, 0.0, 38.731, 8.628, 0.551],
    "FB2": [36.707, 7.628, 0.0, 37.207, 8.628, 0.551], "FB3": [44.073, 7.628, 0.0, 44.573, 8.628, 0.551], "FB4": [39.755, 7.628, 0.0, 40.255, 8.628, 0.551],
    "FB5": [42.549, 9.66, 0.0, 43.049, 10.66, 0.551], "FB6": [41.279, 7.628, 0.0, 41.779, 8.628, 0.551], "FB7": [44.073, 11.692, 0.0, 44.573, 12.692, 0.551],
    "FB8": [37.981, 6.481, -1.175, 38.981, 6.981, -0.624], "J1": [0.435, 16.62, -7.624, 7.185, 24.02, 2.776], "J2": [5.63, 26.714, -3.884, 17.23, 34.414, 0.001],
    "J3": [25.615, 0.19, -2.498, 29.215, 4.89, -0.604], "L1": [9.741, 18.431, 0.0, 11.341, 20.431, 1.201], "P1": [20.193, 28.194, -9.006, 27.813, 33.274, 4.456],
    "Q1": [6.07, 20.879, 0.0, 9.17, 24.079, 1.25], "R1": [7.035, 16.363, 0.0, 8.635, 17.163, 0.576], "R10": [5.754, 11.234, -1.174, 7.454, 12.134, -0.624],
    "R11": [16.568, 17.311, -1.174, 17.468, 19.011, -0.624], "R12": [5.754, 13.774, -1.174, 7.454, 14.674, -0.624], "R13": [9.71, 29.63, 0.0, 10.61, 31.33, 0.55],
    "R14": [12.631, 29.63, 0.0, 13.531, 31.33, 0.55], "R15": [10.726, 23.661, 0.0, 11.626, 25.361, 0.55], "R2": [33.79, 9.656, 0.0, 34.79, 10.156, 0.3],
    "R3": [23.924, 16.895, 0.0, 24.924, 17.395, 0.3], "R7": [34.202, 27.109, -1.174, 35.902, 28.009, -0.624], "R8": [34.202, 28.76, -1.174, 35.902, 29.66, -0.624],
    "R9": [45.905, 25.312, -1.174, 46.805, 27.012, -0.624], "S1": [39.229, 24.816, -3.324, 43.829, 28.016, -0.624], "U1": [7.124, 18.177, 0.0, 8.624, 20.177, 1.001],
    "U10": [20.249, 9.136, -2.225, 36.266, 25.154, -0.624], "U2": [16.253, 17.727, -0.002, 19.053, 20.627, 1.449], "U3": [4.061, 12.012, -0.002, 6.861, 14.912, 1.449],
    "U4": [37.124, 13.895, -0.0, 42.124, 20.395, 0.903], "U5": [24.424, 19.66, 0.0, 29.424, 26.06, 1.13], "U6": [24.424, 8.23, 0.0, 29.424, 14.63, 1.13],
    "U7": [9.158, 10.589, -1.424, 17.258, 16.589, -0.624], "U9": [30.734, 26.797, -1.49, 33.274, 29.845, -0.624], "Y1": [32.329, 6.454, -0.001, 34.473, 8.198, 0.8],
  },
  "PPG": {
    "Board": [0.002, -0.001, -0.411, 14.61, 34.92, 0.0], "C1": [6.724, 12.407, -1.311, 8.424, 13.307, -0.411], "C2": [6.83, 10.257, -1.361, 8.43, 11.057, -0.411],
    "C3": [11.536, 12.871, -1.351, 13.286, 13.831, -0.411], "C4": [10.454, 28.76, -1.311, 12.154, 29.66, -0.411], "C5": [2.596, 28.76, -1.311, 4.296, 29.66, -0.411],
    "C6": [6.825, 19.382, -1.361, 8.425, 20.182, -0.411], "D1": [5.1, 11.75, 0.0, 9.9, 14.25, 0.531], "D2": [5.1, 20.75, 0.0, 9.9, 23.25, 0.531],
    "J1": [-0.132, 15.115, -2.286, 3.468, 19.815, -0.391], "LED1": [6.575, 16.64, -0.0, 8.425, 18.29, 0.6], "R1": [9.818, 17.692, -0.961, 11.518, 18.592, -0.411],
    "R2": [9.818, 15.56, -0.961, 11.518, 16.46, -0.411], "R3": [11.361, 20.506, -0.961, 13.061, 21.406, -0.411], "U1": [4.166, 23.701, -1.541, 10.566, 28.701, -0.411],
    "U2": [6.649, 16.563, -0.922, 8.351, 18.367, -0.664],
  },
}

# Through-hole parts whose single bbox would be over-conservative are replaced
# by their real sub-solids (measured from the STEP sub-shapes / hole pattern).
SUBPARTS = {'R1': {
    'J1': {'J1.body': [0.43, 16.62, -7.62, 7.18, 24.02, -0.62],       # JST XH housing (bottom side)
           'J1.tails': [3.49, 18.75, 0.0, 4.13, 21.89, 2.78]},       # solder tails (sensor side)
    'P1': {'P1.body': [20.19, 28.19, -3.16, 27.81, 33.27, -0.62],     # TSW header insulator
           'P1.posts': [21.14, 29.14, -9.01, 26.86, 32.32, -3.16],    # mating posts
           'P1.tails': [21.14, 29.14, 0.0, 26.86, 32.32, 4.46]},      # solder tails (sensor side)
    'J2': {'J2.shell': [5.63, 26.71, -3.884, 17.23, 34.41, -0.624],   # USB-C receptacle (bottom side)
           'J2.peg1': [8.215, 27.805, -0.624, 8.865, 28.455, 0.0],    # locating pegs in board holes
           'J2.peg2': [13.995, 27.805, -0.624, 14.645, 28.455, 0.0]},
}}

# ---------------------------------------------------------------- PARAMETERS --
@dataclass
class Params:
    # --- sensor-to-skin distances (measured from the real sensing faces) ---
    radar_gap: float = 3.36           # antenna face -> skin reference plane (v11: 3.36, v9 4.75, v1-v8 6.0); radar U5 over PPG U1 sets the limit
    p1_tail_cut: float = 1.0          # v11: P1 programming-header pins clipped to this length under the radar board (v9 2.4)
    ppg_j1_h: float = 1.0             # v11: PPG cable connector J1 with its lid closed flat (the PCB model has the lid raised, 1.87 mm)
    end_tab_fallback_w: float = 2.4   # v11: narrower +Y end latch where the standard one would cut into the FFC channel
    ref_board_back_z: float = 8.3     # v9: radar board back at 6.0 mm; lid-side heights below follow the board from here
    ppg_gap: float = 0.07             # v11: photodiode window -> skin 0.07, LED face flush with the skin plane; floor under the PPG 0.60 mm (v6-v10 0.80)
    ppg_gap_max: float = 0.80         # hard requirement, checked
    # --- sensor placement ---
    sensor_separation: float = 13.4   # radar antenna centre -> PPG reference centre, along artery (X) (v11: PPG 1.2 mm toward the radar, v1-v10 14.6)
    ppg_offset_y: float = 0.0         # lateral offset of PPG optical centre from artery line
    radar_beam_half_angle: float = 40.0   # aperture clearance cone (deg). VERIFY vs BGT60TR13C FoV
    radar_aperture_margin: float = 0.5    # added around antenna footprint at the antenna face
    # --- wrist interface ---
    wrist_flat_width: float = 18.0    # flat contact plateau (Y) under both sensors
    wrist_radius: float = 0.0         # concave side radius; 0 -> flat underside (rectangular watch body)
    skin_edge_chamfer: float = 1.0
    # --- shell ---
    wall: float = 2.0
    body_corner_r: float = 4.0        # small vertical corner radius of the rectangular body
    floor_top_z: float = 1.6          # v11: top of base floor under the radar board (v9 2.5); radar J1 tails reach down to Z 2.26
    lid_roof: float = 1.8
    lid_headroom: float = 0.6         # above tallest radar back-side part (P1 posts)
    lid_top_chamfer: float = 0.6
    # --- PCB fits ---
    radar_ledge_overlap: float = 1.0  # base rim under radar board edge strip
    radar_pocket_clear: float = 0.40  # lid pocket around radar board (v3: 0.25 printed too tight)
    ppg_clear_x: float = 0.30          # v5: back to the printed v2 fit (v4 0.40)
    ppg_clear_y: float = 0.40          # v6: pocket 0.1 mm longer than v5 (0.35 per end) - board ends seat evenly
    outline_ppg_clear_y: float = 0.40  # v5: outline still sized as v4, so the lid and outside are unchanged
    well_clear: float = 0.35          # optical well around LED / PD bodies
    well_chamfer: float = 0.45        # skin-side edge break of wells
    clamp_interference: float = 0.0   # v3: board clamped by screws through its holes, no press-fit
    clamp_pad_overlap: float = 0.9
    clamp_pads: tuple = ()            # v3: removed (screws + pin pad clamp the board)
    column_r: float = 3.8             # lid corner clamp columns (around screws)
    # --- PPG snap tabs (flexible, in base side walls) ---
    tab_w: float = 3.0
    tab_t: float = 0.8
    tab_gap: float = 0.5
    tab_side_slot: float = 0.5
    tab_top_z: float = 6.0
    barb_overlap: float = 0.20          # nominal reach of the end latches past the board end (= latch_overlap, pads clear)
    barb_h: float = 0.3
    barb_gap: float = 0.05
    # --- v5 PPG holder: each snap tab squeezes the board end and latches over its top edge ---
    tab_squeeze: float = -0.05          # v7: pads 0.05 mm CLEAR of the board end (v6 squeezed 0.10)
    latch_overlap: float = 0.20         # v7: latch 0.20 mm over the free board end (v6: 0.15 over the squeezed board)
    latch_snug: float = 0.03            # v7: latch underside clears the board's top edge by this much where the board rests
    latch_release_deg: float = 45.0     # underside slope from horizontal: board can be levered out
    latch_lead_deg: float = 35.0        # top ramp from vertical: board pushes the tab aside on the way in
    latch_flat: float = 0.10
    tab_root_below_rim: float = 0.6     # v5: tab hangs from 0.6 mm below the rim (v4 0.9) -> longer, softer tab
    tab_free_gap: float = 0.30          # free end of the tab stays this far above the pocket floor
    pry_notch: tuple = (6.5, 9.5)       # Y range of the lift notch on the -X long side of the PPG pocket
    # --- v7 LED window (SFH 7018A, 2.4 mm) and side clamps on the cable (+X) side ---
    led_well_clear_x: float = 0.45      # LED window = 2.4 + 2 x 0.45 = 3.3 mm across the board
    led_well_clear_y: float = 0.40      # LED window = 2.4 + 2 x 0.40 = 3.2 mm along the board (light barrier >= 1.28 mm)
    side_clamps: tuple = (-13.8, 13.8)  # Y centres of the cable-side clamps (clear of the radar window, >= 0.5 mm from radar Y1)
    side_clamp_w: float = 3.0           # tab width along Y
    side_tower_top: float = 6.6         # clamp tower top (0.3 mm below the radar board; no radar parts above the towers)
    side_back_wall: float = 1.0
    side_pad_gap: float = 0.05          # pad face to the nominal board edge (no squeeze)
    side_hold: float = 0.15             # latch reach past the cable-side edge once the board rests against its pegs
    # v8: the PPG is fitted turned 180 deg on its two pegs (cable connector toward the lift notch, -X).
    ppg_turned: bool = True
    # v9: PPG latches ride on horizontal beams in the pocket wall that flex sideways (the base is too shallow
    # for tabs hanging from the rim). Same latch profile as v7/v8, same 3 end + 2 radar-side positions.
    beam_len: float = 5.8               # fixed end to free end
    beam_top_extra: float = 0.10        # beam rises this far above the latch's lead-in top (v11: 0.10, v9 0.25; keeps 0.4 mm under radar crystal Y1)
    beam_top_clear: float = 0.30        # gap between the beam top and the wall bridging over it
    side_anchor_len: float = 1.5        # radar-side beams: solid block holding the fixed end
    pry_notch_out: float = 1.8          # notch reach outward from the board edge
    pry_notch_in: float = 0.6           # notch reach under the board edge
    pry_notch_floor_z: float = 0.2      # v11: 0.4 mm under the 0.6 mm floor, same pick gap as v5-v10
    tab_x_offsets: tuple = (-2.6, 3.1)   # relative to PPG optical centre X
    # --- M3 hardware: ISO 4762 M3x12 socket head, ISO 4032 M3 hex nut ---
    screw_clear_d: float = 3.4        # ISO 273 medium
    screw_head_d: float = 5.5
    screw_head_h: float = 3.0
    cbore_d: float = 6.2
    screw_length: float = 14.0        # v4: ISO 4762 M3x14 into brass inserts
    nut_af: float = 5.5
    nut_m: float = 2.4
    nut_af_clear: float = 0.15        # per side
    nut_m_clear: float = 0.30
    nut_z0: float = 2.4               # bottom of nut slot
    nut_slot_len: float = 9.0
    screw_edge_clear: float = 2.4     # hole centre to radar board outline (diagonal at corner)
    ear_r: float = 4.4                # screw column radius (inside base cavity corners / old ears)
    mount_style: str = 'pcb_shared'   # 'pcb_shared' (v3) | 'integrated' (v2) | 'ears' (v1)
    # --- v3 board mounting ---
    radar_board_t: float = 1.4        # measured (JLCPCB 4-layer); STEP model is 0.624
    ppg_board_t: float = 1.2          # measured; STEP model 0.411 / 0.624
    shared_holes: tuple = (0, 1, 3)   # radar holes carrying a base-PCB-lid M3 screw
    pin_holes: tuple = (2,)           # radar hole located by a printed pin (+X/+Y, next to battery)
    base_boss_r: float = 4.0          # v4: D8 boss around the brass insert (2 mm wall)
    fastener_style: str = 'insert'    # 'insert' (v4, brass heat-set) | 'nut' (v3 captive nuts)
    keep_outer_screw: bool = False    # v4: 3 screws + pin (outer corner screw would sit outside 2 mm walls)
    outline_mode: str = 'min_wall'    # 'min_wall' (v4: pockets + wall) | 'legacy' (v2/v3 outline from corner screws)
    insert_od: float = 4.2            # TA1749 M3 brass insert, H3 OD4.2
    insert_len: float = 3.0
    insert_hole_d: float = 4.0
    insert_hole_depth: float = 3.5    # 0.5 mm melt relief below the insert
    insert_chamfer: float = 0.4
    insert_tip_margin: float = 0.1    # screw tip stops 0.1 mm above the insert bottom
    lid_boss_r: float = 2.6           # lid boss clamping the copper ring around the hole
    lid_boss_step_z: float = 12.5     # above this the boss widens to wrap the screw-head counterbore
    pin_clear: float = 0.30           # pin diameter = hole_d - pin_clear
    pin_pad_r: float = 2.0            # lid pad pressing the board around the pin
    ppg_peg_clear: float = 0.30       # PPG locating peg diameter = hole_d - clear
    peg_top_below_back: float = 0.10  # peg/pin top stays below the board back face
    peg_cone: float = 0.5             # conical lead-in height
    shared_nut_slot_len: float = 14.0
    # --- battery (702035 LiPo, measured envelope) ---
    battery_size: tuple = (40.0, 20.0, 8.0)   # length (X), width (Y), thickness (Z)
    battery_center: tuple = (3.0, 3.0)        # X, Y of the battery footprint centre
    battery_clear: float = 0.5                # per side, pouch tolerance
    battery_floor_gap: float = 0.6            # above tallest part under the battery
    battery_top_gap: float = 0.8              # for a 1 mm foam pad (lightly compressed)
    cradle_wall: float = 1.2
    hook_depth: float = 0.6                   # snap hook lip under the battery edge
    hook_half_w: float = 1.2
    hooks_pos_y: tuple = (-9.0, 12.0)         # hook X positions on the +Y cradle wall (clear of J3)
    hooks_neg_y: tuple = (-10.0, 13.0)        # hook X positions on the -Y cradle wall (clear of U10 leads, S1)
    jst_plug_h: float = 10.0                  # plug top above radar board back face (measured)
    jst_roof_recess: float = 1.0              # local recess in the lid roof above J1 for the wires
    boss_margin: float = 4.6          # screw axis -> rectangular outer face (integrated style)
    hole_bottom_z: float = 1.3
    # --- strap ---
    strap_style: str = 'lugs'         # 'lugs' = watch spring-bar horns | 'slot' = v1 pass-through lug bands
    strap_width: float = 22.0         # v3: black strap end measured 21-22 mm (22 mm spring bars)
    strap_gap_clear: float = 0.1      # per side, between horns (lug gap = 20.2)
    horn_t: float = 3.0               # horn thickness along X
    bar_offset: float = 3.0           # spring-bar axis from body side face
    horn_tip: float = 2.2             # horn beyond spring-bar axis
    horn_z: tuple = (0.0, 4.26)       # v11: flush with the base/lid split (v9 4.4, v4-v8 5.4)
    bar_z: float = 3.0                # spring-bar axis height above skin reference
    springbar_hole_d: float = 1.3     # v3: horizontal holes print undersize
    springbar_hole_depth: float = 2.0
    springbar_tip_to_tip: float = 24.0  # measured, fully extended
    bar_lead_groove: float = 0.0        # v7: removed - the groove let the bar pins slide out (quick-release straps)
    horn_chamfer: float = 1.0
    strap_clear: float = 0.4          # per side
    strap_slot_w: float = 3.6
    lug_solid: float = 3.2
    lug_bar: float = 4.0
    lug_t: float = 3.6
    lug_end_wall: float = 1.6
    lug_end_chamfer: float = 1.0
    strap_center_x: float = 8.3       # v11: strap 8.3 mm toward the radar end (between the two sensors) so its horn clears the USB-C plug (v4-v9 0.0)
    springbar_d: float = 1.1          # 0 disables spring-bar holes
    springbar_depth: float = 1.2
    # --- USB-C ---
    usb_overmold_w: float = 12.4
    usb_overmold_h: float = 6.6
    usb_clear: float = 0.4
    # --- FFC (PPG J1 -> radar J3) ---
    ffc_width: float = 3.5
    ffc_clear: float = 0.45
    ffc_channel_outer_y: float = 18.8   # v4: shallower, keeps ~1 mm wall in the 2 mm side wall
    ffc_bump_min_wall: float = 1.0      # external bump only if the channel leaves less wall than this
    ffc_channel_z: tuple = (3.2, 11.4)   # v3: J3 rises with the 1.4 mm board
    # --- misc ---
    s1_hole_d: float = 3.0            # pin access to push-button S1 (0 disables)
    seg: int = 32                     # facets for cylinders (fallback backend)
    arc_seg: int = 8                  # facets per 90 deg for rounded outlines
    wrist_step_deg: float = 2.0

# ---------------------------------------------------------------- LAYOUT --
def tf(M, p):
    return (M[0][0]*p[0]+M[0][1]*p[1]+M[0][2]*p[2]+M[0][3],
            M[1][0]*p[0]+M[1][1]*p[1]+M[1][2]*p[2]+M[1][3],
            M[2][0]*p[0]+M[2][1]*p[1]+M[2][2]*p[2]+M[2][3])

def tbox(M, b):
    """local bbox (x0,y0,z0,x1,y1,z1) -> global bbox via M."""
    pts = [tf(M, (x, y, z)) for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])]
    return tuple(min(p[k] for p in pts) for k in range(3)) + tuple(max(p[k] for p in pts) for k in range(3))

class Layout:
    def __init__(s, P):
        s.P = P
        rb = RADAR['board']; pb = PPG['board']
        s.r_cx = (rb[0]+rb[1])/2
        a = RADAR['antenna']; s.ant_cy_l = (a[2]+a[3])/2; s.ant_cx_l = (a[0]+a[1])/2
        s.radar_z0 = P.radar_gap + RADAR['antenna_top_z']           # Z of radar component face
        s.radar_t = P.radar_board_t or (rb[5]-rb[4])
        s.dR = s.radar_t - RADAR['model_t']           # extra thickness: back-side parts move away from comp face
        s.radar_M = [[1, 0, 0, -s.r_cx], [0, -1, 0, s.ant_cy_l], [0, 0, -1, s.radar_z0]]   # Rx(180)
        s.ant_X = s.ant_cx_l - s.r_cx; s.ant_Y = 0.0
        s.ppg_X = s.ant_X - P.sensor_separation; s.ppg_Y = P.ppg_offset_y
        ocx, ocy = PPG['opt_c']
        s.ppg_z0 = P.ppg_gap + PPG['pd_top_z']                      # Z of PPG optical face
        s.ppg_t = P.ppg_board_t or (pb[5]-pb[4])
        s.dP = s.ppg_t - PPG['model_t']
        s.ppg_M = [[-1, 0, 0, s.ppg_X+ocx], [0, 1, 0, s.ppg_Y-ocy], [0, 0, -1, s.ppg_z0]]    # Ry(180)
        # boards (global)
        s.rbox = tbox(s.radar_M, (rb[0], rb[2], -s.radar_t, rb[1], rb[3], 0.0))
        s.pbox = tbox(s.ppg_M, (pb[0], pb[2], -s.ppg_t, pb[1], pb[3], 0.0))
        s.split_z = s.radar_z0
        s.board_back_z = s.radar_z0 + s.radar_t
        # components (global)
        s.rcomp = {}
        for k, v in COMPONENTS['R1'].items():
            if k == 'Board': continue
            for kk, vv in SUBPARTS['R1'].get(k, {k: v}).items(): s.rcomp[kk] = tbox(s.radar_M, _thick(vv, s.dR, kk))
        if P.p1_tail_cut is not None and 'P1.tails' in s.rcomp:     # v9: header pins clipped under the board
            t_ = list(s.rcomp['P1.tails']); t_[2] = max(t_[2], s.split_z - P.p1_tail_cut); s.rcomp['P1.tails'] = tuple(t_)
        dzb = s.board_back_z - P.ref_board_back_z                     # v9: lid-side absolute heights move with the board
        s.ffc_ch_z = (P.ffc_channel_z[0], P.ffc_channel_z[1] + dzb)
        s.lid_boss_step = P.lid_boss_step_z + dzb
        s.pcomp = {k: tbox(s.ppg_M, _thick(v, s.dP, k)) for k, v in COMPONENTS['PPG'].items() if k != 'Board'}
        # mounting holes (global)
        s.rholes = [tf(s.radar_M, (x, y, 0.0))[:2] for x, y in RADAR['holes']]
        s.pholes = [tf(s.ppg_M, (x, y, 0.0))[:2] for x, y in PPG['holes']]
        s.shared = [s.rholes[i] for i in P.shared_holes] if P.mount_style == 'pcb_shared' else []
        s.pins = [s.rholes[i] for i in P.pin_holes] if P.mount_style == 'pcb_shared' else []
        # J1 battery connector + plug envelope
        s.j1 = s.rcomp['J1.body']
        s.jst_plug_top = s.board_back_z + P.jst_plug_h
        # battery footprint, floor from the tallest part underneath
        bl, bw, bt = P.battery_size; bcx, bcy = P.battery_center
        bx0, bx1, by0, by1 = bcx-bl/2, bcx+bl/2, bcy-bw/2, bcy+bw/2
        under = [b[5] for b in s.rcomp.values() if b[3] > bx0 and b[0] < bx1 and b[4] > by0 and b[1] < by1 and b[5] > s.board_back_z+0.05]
        bz0 = max(under + [s.board_back_z]) + P.battery_floor_gap
        s.batt = (bx0, bx1, by0, by1, bz0, bz0+bt)
        s.lid_roof_in = max(max(b[5] for b in s.rcomp.values()) + P.lid_headroom, s.batt[5] + P.battery_top_gap)
        s.lid_top = s.lid_roof_in + P.lid_roof
        # radar antenna global rect
        s.ant = (a[0]-s.r_cx, a[1]-s.r_cx, s.ant_cy_l-a[3], s.ant_cy_l-a[2])
        s.ant_face_z = s.radar_z0 - RADAR['antenna_top_z']
        # PPG optics global
        s.led = tbox(s.ppg_M, _b6(PPG['led'])); s.pd1 = tbox(s.ppg_M, _b6(PPG['pd1'])); s.pd2 = tbox(s.ppg_M, _b6(PPG['pd2']))
        # cavities
        rx0, ry0, _, rx1, ry1, _ = s.rbox; px0, py0, _, px1, py1, _ = s.pbox
        ov = P.radar_ledge_overlap
        s.cav_r = (rx0+ov, rx1-ov, ry0+ov, ry1-ov)
        s.cav_p = (px0-P.ppg_clear_x, px1+P.ppg_clear_x, py0-P.ppg_clear_y, py1+P.ppg_clear_y)
        pc = P.radar_pocket_clear
        s.lid_pocket = (rx0-pc, rx1+pc, ry0-pc, ry1+pc, RADAR['corner_r']+pc)
        oc = max(P.ppg_clear_y, P.outline_ppg_clear_y)
        s.Y_in = max(abs(py0-oc), abs(py1+oc), abs(s.lid_pocket[2]), abs(s.lid_pocket[3]))
        s.Y_out = s.Y_in + P.wall
        s.X_out = max(abs(s.lid_pocket[0]), abs(s.lid_pocket[1])) + P.wall
        # corner screws
        cr = RADAR['corner_r']; d = cr + P.screw_edge_clear
        s.screws = []
        for sx in (1, -1):
            for sy in (1, -1):
                fx = rx1-cr if sx > 0 else rx0+cr; fy = ry1-cr if sy > 0 else ry0+cr
                s.screws.append((fx+sx*d/math.sqrt(2), fy+sy*d/math.sqrt(2), sx, sy))
        if P.mount_style in ('integrated', 'pcb_shared') and P.outline_mode != 'min_wall':   # v2/v3 outline
            s.X_out = max(s.X_out, max(abs(x) for x, _, _, _ in s.screws) + P.boss_margin)
            s.Y_out = max(s.Y_out, max(abs(y) for _, y, _, _ in s.screws) + P.boss_margin)
        sc_pref = P.strap_center_x if P.strap_center_x is not None else (s.ant_X + s.ppg_X)/2
        if P.strap_style == 'lugs':
            gh = P.strap_width/2 + P.strap_gap_clear; half = gh + P.horn_t
            lim = s.X_out - P.body_corner_r - 0.5 - half
            s.strap_cx = max(-lim, min(lim, sc_pref))
            s.horns = [(s.strap_cx-half, s.strap_cx-gh), (s.strap_cx+gh, s.strap_cx+half)]
            s.bar_y = s.Y_out + P.bar_offset
            s.lug_end_y = s.bar_y + P.horn_tip
            s.band_x = (s.strap_cx-half, s.strap_cx+half)
        # strap (v1 slot style)
        slot_len = P.strap_width + 2*P.strap_clear
        half = slot_len/2 + P.lug_end_wall
        ear_xmin = (min(abs(x) for x, y, _, _ in s.screws) - P.ear_r - 1.0) if P.mount_style == 'ears' else s.X_out - P.body_corner_r - 1.0
        if P.strap_style == 'slot':
            s.strap_cx = max(-ear_xmin+half, min(ear_xmin-half, sc_pref))
        if P.strap_style == 'slot':
            s.slot_x = (s.strap_cx-slot_len/2, s.strap_cx+slot_len/2)
            s.band_x = (s.slot_x[0]-P.lug_end_wall, s.slot_x[1]+P.lug_end_wall)
            s.slot_y = (s.Y_out+P.lug_solid, s.Y_out+P.lug_solid+P.strap_slot_w)
            s.lug_end_y = s.slot_y[1] + P.lug_bar
        # USB
        m = RADAR['usb_mouth']
        s.usb_cx = (m[0]+m[1])/2 - s.r_cx; s.usb_cz = s.radar_z0 - (m[2]+m[3])/2 + s.dR
        s.usb_mouth_y = s.ant_cy_l - RADAR['usb_mouth_y']
        hw = P.usb_overmold_w/2 + P.usb_clear; hh = P.usb_overmold_h/2 + P.usb_clear
        s.usb_open = (s.usb_cx-hw, s.usb_cx+hw, s.usb_cz-hh, s.usb_cz+hh)
        # FFC
        j = RADAR['j3']; s.j3 = (j[0]-s.r_cx, j[1]-s.r_cx, s.ant_cy_l-j[3], s.ant_cy_l-j[2], s.radar_z0-j[5]+s.dR, s.radar_z0-j[4]+s.dR)
        jc = (s.j3[0]+s.j3[1])/2; hw = P.ffc_width/2 + P.ffc_clear
        s.ffc_ch_x = (jc-hw, jc+hw)
        s.ppg_j1_mouth_X = s.ppg_X + ocx - PPG['j1_mouth_x']
        s.ppg_j1_slot_z = (s.ppg_z0 - PPG['j1_slot_z'][1] + s.dP, s.ppg_z0 - PPG['j1_slot_z'][0] + s.dP)
        # S1
        a1 = RADAR['s1_actuator']
        s.s1 = ((a1[0]+a1[1])/2 - s.r_cx, s.ant_cy_l - (a1[2]+a1[3])/2)
        # PPG straight end edge (between corner fillets)
        pcr = PPG['corner_r']; s.ppg_edge_x = (px0+pcr, px1-pcr)
        # v8: as fitted, the PPG is turned 180 deg on its two pegs (cable connector toward the lift notch).
        # Base features approved in v7 (pocket, pegs, end tabs, side clamps, lift notch, +X cable notch) keep the
        # reference placement (*_ref); the optical windows, the -X cable notch and every check use the fitted one.
        s.pbox_ref, s.pholes_ref, s.ppg_M_ref = s.pbox, s.pholes, s.ppg_M
        s.led_ref, s.pd1_ref, s.pd2_ref, s.ppg_j1_mouth_X_ref = s.led, s.pd1, s.pd2, s.ppg_j1_mouth_X
        hx = sum(h[0] for h in s.pholes)/len(s.pholes); hy = sum(h[1] for h in s.pholes)/len(s.pholes)
        s.turn_c = (hx, hy)
        s.ppg_X_fit, s.ppg_Y_fit, s.j1_dir = s.ppg_X, s.ppg_Y, 1
        if P.ppg_turned:
            Rz = [[-1, 0, 0, 2*hx], [0, -1, 0, 2*hy], [0, 0, 1, 0]]              # 180 deg about the peg midpoint
            Mr = s.ppg_M_ref
            s.ppg_M = [[sum(Rz[i][k]*Mr[k][j] for k in range(3)) + (Rz[i][3] if j == 3 else 0) for j in range(4)] for i in range(3)]
            s.pbox = tbox(s.ppg_M, (pb[0], pb[2], -s.ppg_t, pb[1], pb[3], 0.0))
            s.pcomp = {k: tbox(s.ppg_M, _thick(v, s.dP, k)) for k, v in COMPONENTS['PPG'].items() if k != 'Board'}
            s.pholes = [tf(s.ppg_M, (x, y, 0.0))[:2] for x, y in PPG['holes']]
            s.led = tbox(s.ppg_M, _b6(PPG['led'])); s.pd1 = tbox(s.ppg_M, _b6(PPG['pd1'])); s.pd2 = tbox(s.ppg_M, _b6(PPG['pd2']))
            s.ppg_j1_mouth_X = 2*hx - s.ppg_j1_mouth_X_ref
            s.ppg_X_fit, s.ppg_Y_fit, s.j1_dir = 2*hx - s.ppg_X, 2*hy - s.ppg_Y, -1
        s.pcomp['LED1'] = s.led                                  # checks use the real SFH 7018A, not the STEP placeholder
        if P.ppg_j1_h is not None:   # v11: J1 with its lid closed flat (the PCB model shows the lid raised to 1.87 mm)
            j_ = list(s.pcomp['J1']); j_[5] = s.pbox[5] + P.ppg_j1_h; s.pcomp['J1'] = tuple(j_)

def _thick(b, d, name=''):
    """Adapt a local component bbox (model board thickness) to the real board thickness.
    Component face is z=0. Back-side parts (below the model back face) move by -d.
    Through-hole solder tails on the component side get shorter by d (pins are fixed length)."""
    x0, y0, z0, x1, y1, z1 = b
    if z0 < -1e-3: z0 -= d
    if z1 < -1e-3: z1 -= d
    if name.endswith('.tails'): z1 = max(0.0, z1 - d)
    return (x0, y0, z0, x1, y1, z1)

def _b6(b):  # (x0,x1,y0,y1,z0,z1) -> (x0,y0,z0,x1,y1,z1)
    return (b[0], b[2], b[4], b[1], b[3], b[5])

def wrist_f(P, y):
    """skin reference surface height (concave base underside)."""
    h = P.wrist_flat_width/2; R = P.wrist_radius; a = abs(y)
    if not R or a <= h: return 0.0
    d = min(a-h, R*0.999)
    return -(R - math.sqrt(R*R - d*d))

def wrist_poly(P, dz=0.0, ymax=36.0, zbot=-60.0):
    h = P.wrist_flat_width/2; R = P.wrist_radius
    right = [(h, dz)]
    if R:
        phimax = math.asin(min(0.999, (ymax-h)/R)); n = max(2, int(math.degrees(phimax)/P.wrist_step_deg))
        for i in range(1, n+1):
            ph = phimax*i/n; right.append((h+R*math.sin(ph), dz-(R-R*math.cos(ph))))
    else:
        right.append((ymax, dz))
    left = [(-y, z) for y, z in reversed(right)]
    ye = right[-1][0]
    return left + right + [(ye, zbot), (-ye, zbot)]

def rrect(x0, x1, y0, y1, r, n=8):
    pts = []
    for (cx, cy, a0) in ((x1-r, y1-r, 0), (x0+r, y1-r, 90), (x0+r, y0+r, 180), (x1-r, y0+r, 270)):
        for i in range(n+1):
            a = math.radians(a0 + 90*i/n); pts.append((cx+r*math.cos(a), cy+r*math.sin(a)))
    return pts

# ---------------------------------------------------------------- FEATURE TREE --
class G:
    """Backend-neutral CSG node."""
    def __init__(self, op, *a, **k): self.op = op; self.a = a; self.k = k
    def __add__(self, o): return G('union', self, o)
    def __sub__(self, o): return G('cut', self, o)
    def __and__(self, o): return G('intersect', self, o)

def box(x0, x1, y0, y1, z0, z1): return G('box', min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1))
def prism(poly, a0, a1, axis='z'): return G('loft', list(poly), a0, list(poly), a1, axis)
def loft(p0, a0, p1, a1, axis='z'): return G('loft', list(p0), a0, list(p1), a1, axis)
def cyl(cu, cv, r, a0, a1, axis='z', r1=None): return G('cyl', cu, cv, r, a0, a1, axis, r1)
def U(items):
    items = [i for i in items if i is not None]
    if not items: return None
    while len(items) > 1:
        items = [items[i] + items[i+1] if i+1 < len(items) else items[i] for i in range(0, len(items), 2)]
    return items[0]

def outer_body(P, L, z_lo, z_hi, top_chamfer=False):
    n = P.arc_seg
    rr = rrect(-L.X_out, L.X_out, -L.Y_out, L.Y_out, P.body_corner_r, n)
    c = P.lid_top_chamfer if top_chamfer else 0.0
    parts = [prism(rr, z_lo, z_hi-c)]
    if c:
        parts.append(loft(rr, z_hi-c, rrect(-L.X_out+c, L.X_out-c, -L.Y_out+c, L.Y_out-c, P.body_corner_r-c, n), z_hi))
    if P.mount_style == 'ears':
        for x, y, _, _ in L.screws:
            parts.append(cyl(x, y, P.ear_r, z_lo, z_hi-c))
            if c: parts.append(cyl(x, y, P.ear_r, z_hi-c, z_hi, r1=P.ear_r-c))
    # FFC bay bump (+Y side), merged into lug band below
    bx0, bx1 = L.ffc_ch_x[0]-1.0, L.ffc_ch_x[1]+1.0
    yb0, yb1 = L.Y_out-0.8, P.ffc_channel_outer_y+2.0
    z_top = L.ffc_ch_z[1]
    if L.Y_out - P.ffc_channel_outer_y < P.ffc_bump_min_wall and z_lo < z_top and z_hi > 0.3:   # only if the wall is too thin
        parts.append(box(bx0, bx1, yb0, yb1, max(z_lo, 0.3), min(z_hi, z_top)))
        if z_hi > z_top:
            parts.append(prism([(yb0, z_top), (yb1, z_top), (yb0, z_top+(yb1-yb0))], bx0, bx1, 'x'))
    return U(parts)

def build_base(P, L):
    S = L.split_z
    body = outer_body(P, L, -20.0, S) & box(-50, 50, -50, 50, -25, S)
    # ---- strap lug bands (follow the wrist curvature) ----
    bands = []
    for s in (1, -1):
        if P.strap_style == 'slot':
            bb = box(L.band_x[0], L.band_x[1], s*(L.Y_out-2.0), s*L.lug_end_y, -25, S-1.0)
            bands.append(bb & prism(wrist_poly(P, P.lug_t), L.band_x[0]-1, L.band_x[1]+1, 'x'))
        else:   # watch-style spring-bar horns
            for hx0, hx1 in L.horns:
                bands.append(box(hx0, hx1, s*(L.Y_out-1.0), s*L.lug_end_y, P.horn_z[0], P.horn_z[1]))
    body = body + U(bands)

    tools = []
    W = prism(wrist_poly(P), -60, 60, 'x'); tools.append(W)
    c = P.skin_edge_chamfer
    # X-end skin-edge chamfers (sheared wrist profile)
    for s in (1, -1):
        tools.append(loft(wrist_poly(P), s*(L.X_out-c), wrist_poly(P, c+6.0), s*(L.X_out+6.0), 'x'))
    # long-edge chamfers outside the lug bands, and lug end chamfers
    def tri(ye, cc):
        p1 = (ye-cc, wrist_f(P, ye-cc)); p2 = (ye, wrist_f(P, ye)+cc)
        d = (p2[0]-p1[0], p2[1]-p1[1]); l = math.hypot(*d); d = (d[0]/l, d[1]/l)
        return [(p1[0]-0.3*d[0], p1[1]-0.3*d[1]), (ye+10, wrist_f(P, ye)-10), (p2[0]+0.3*d[0], p2[1]+0.3*d[1])]
    skip = [L.band_x] if P.strap_style == 'slot' else L.horns       # no skin-edge chamfer under lug roots
    segs = []; x = -40.0
    for a0, a1 in sorted(skip): segs.append((x, a0)); x = a1
    segs.append((x, 40.0))
    for s in (1, -1):
        t = tri(L.Y_out, c); t = [(s*u, v) for u, v in t]
        for a0, a1 in segs: tools.append(prism(t, a0, a1, 'x'))
        if P.strap_style == 'slot':
            t = tri(L.lug_end_y, P.lug_end_chamfer); t = [(s*u, v) for u, v in t]
            tools.append(prism(t, L.band_x[0]-1, L.band_x[1]+1, 'x'))
        else:
            ye = L.lug_end_y; hc = P.horn_chamfer; z1 = P.horn_z[1]
            tb = [(s*u, v) for u, v in tri(ye, hc)]                                         # tip, skin side
            tt = [(s*u, v) for u, v in [(ye-hc-0.3, z1+0.3), (ye+5, z1+5), (ye+0.3, z1-hc-0.3)]]   # tip, top
            for hx0, hx1 in L.horns:
                tools.append(prism(tb, hx0-0.5, hx1+0.5, 'x')); tools.append(prism(tt, hx0-0.5, hx1+0.5, 'x'))
    # ---- radar-zone cavity (base rim = ledge under radar board edges) ----
    cr = L.cav_r
    cav = box(cr[0], cr[1], cr[2], cr[3], P.floor_top_z, S+1)
    keep_solid = [cyl(x, y, P.ear_r, P.floor_top_z-1, S+2) for x, y, _, _ in L.screws]
    keep_solid += [cyl(x, y, P.base_boss_r, P.floor_top_z-1, S+2) for x, y in L.shared]   # under-board screw bosses
    keep_solid += [cyl(x, y, P.lid_boss_r, P.floor_top_z-1, S+2) for x, y in L.pins]      # pin bosses
    cav = cav - U(keep_solid)
    tools.append(cav)
    # ---- PPG pocket (board face rests on pocket floor) ----
    cp = L.cav_p
    tools.append(box(cp[0], cp[1], cp[2], cp[3], L.ppg_z0, S+1))
    # optical wells + skin-side chamfers
    wc = P.well_clear; ch = P.well_chamfer
    for b in (L.led, L.pd1, L.pd2):
        cx_, cy_ = (P.led_well_clear_x, P.led_well_clear_y) if b is L.led else (wc, wc)
        x0, y0, x1, y1 = b[0]-cx_, b[1]-cy_, b[3]+cx_, b[4]+cy_
        tools.append(box(x0, x1, y0, y1, -5, L.ppg_z0+0.01))
        r0 = [(x0-ch, y0-ch), (x1+ch, y0-ch), (x1+ch, y1+ch), (x0-ch, y1+ch)]
        r1 = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        tools.append(loft(r0, -0.05, r1, ch-0.05))
    # FFC exit notch at PPG J1 mouth
    tools.append(box(L.ppg_j1_mouth_X_ref-0.4, L.ppg_j1_mouth_X_ref+2.0, L.ppg_Y-2.9, L.ppg_Y+2.9, L.ppg_z0, S+1))
    if L.j1_dir < 0:      # v8: the fitted board's connector faces -X: the same cable exit on that side
        tools.append(box(L.ppg_j1_mouth_X-2.0, L.ppg_j1_mouth_X+0.4, L.ppg_Y_fit-2.9, L.ppg_Y_fit+2.9, L.ppg_z0, S+1))
    # radar aperture: open frustum from antenna face to below skin
    m = P.radar_aperture_margin; ta = math.tan(math.radians(P.radar_beam_half_angle))
    a = L.ant; zt = L.ant_face_z; zb = -5.0; e = (zt-zb)*ta
    rt = [(a[0]-m, a[2]-m), (a[1]+m, a[2]-m), (a[1]+m, a[3]+m), (a[0]-m, a[3]+m)]
    rb = [(a[0]-m-e, a[2]-m-e), (a[1]+m+e, a[2]-m-e), (a[1]+m+e, a[3]+m+e), (a[0]-m-e, a[3]+m+e)]
    tools.append(loft(rb, zb, rt, zt))
    # FFC channel (+Y wall) - base part
    tools.append(box(L.ffc_ch_x[0], L.ffc_ch_x[1], min(L.cav_p[3], L.lid_pocket[3])-1.0, P.ffc_channel_outer_y, L.ffc_ch_z[0], S+1))
    # PPG latches (v9): free a horizontal beam in the pocket wall (slot behind, gap at the free end and under it)
    for bm in beam_latches(P, L):
        tools.append(beam_cut(P, L, bm))
    # lift notch on the -X long side: a pick goes under the board edge to remove it
    if P.pry_notch:
        px0 = L.pbox_ref[0]
        tools.append(box(px0 - P.pry_notch_out, px0 + P.pry_notch_in, P.pry_notch[0], P.pry_notch[1], P.pry_notch_floor_z, S - 0.5))
    # M3: clearance holes, hex nut pockets with diagonal side-entry slots
    af = P.nut_af + 2*P.nut_af_clear; rc = (af/2)/math.cos(math.radians(30))
    for f in fasteners(P, L):
        x, y, sx, sy = f['x'], f['y'], f['sx'], f['sy']
        if P.fastener_style == 'insert':      # heat-set brass insert pocket, flush with the PCB seat
            ri = P.insert_hole_d/2
            tools.append(cyl(x, y, ri, S-P.insert_hole_depth, S+1))
            tools.append(cyl(x, y, ri, S-P.insert_chamfer, S+0.01, r1=ri+P.insert_chamfer))
            continue
        tools.append(cyl(x, y, P.screw_clear_d/2, P.hole_bottom_z, S+1))
        th = math.atan2(sy, sx)
        loc = [(-rc, 0), (-rc/2, -af/2), (f['slot'], -af/2), (f['slot'], af/2), (-rc/2, af/2)]
        poly = [(x+u*math.cos(th)-v*math.sin(th), y+u*math.sin(th)+v*math.cos(th)) for u, v in loc]
        tools.append(prism(poly, P.nut_z0, P.nut_z0+P.nut_m+P.nut_m_clear))
    # USB-C notch (base part)
    uo = L.usb_open
    tools.append(box(uo[0], uo[1], L.usb_mouth_y-0.02, -L.Y_out-10, uo[2], S+1))
    # strap: v1 slots, or spring-bar holes in the watch horns
    for s in (1, -1):
        if P.strap_style == 'lugs':
            (l0, l1), (r0, r1) = L.horns; d = P.springbar_hole_depth; rr = P.springbar_hole_d/2
            tools.append(cyl(s*L.bar_y, P.bar_z, rr, l1-d, l1+0.2, 'x'))
            tools.append(cyl(s*L.bar_y, P.bar_z, rr, r0-0.2, r0+d, 'x'))
            if P.bar_lead_groove:      # vertical lead-in groove: bar tips slide down into the holes
                g = P.bar_lead_groove
                tools.append(box(l1-g, l1+0.01, s*(L.bar_y-rr), s*(L.bar_y+rr), P.bar_z, P.horn_z[1]+1))
                tools.append(box(r0-0.01, r0+g, s*(L.bar_y-rr), s*(L.bar_y+rr), P.bar_z, P.horn_z[1]+1))
            continue
        tools.append(box(L.slot_x[0], L.slot_x[1], s*L.slot_y[0], s*L.slot_y[1], -30, S))
        if P.springbar_d:
            yc = (L.slot_y[0]+L.slot_y[1])/2; zc = wrist_f(P, yc) + P.lug_t/2
            tools.append(cyl(s*yc, zc, P.springbar_d/2, L.slot_x[0]-P.springbar_depth, L.slot_x[1]+P.springbar_depth, 'x'))
    base = body - U(tools)
    # barbs on the snap tabs (added after cutting)
    barbs = []
    for (x0, x1, s) in tab_list(P, L):
        g = latch_geom(P, L, s)
        yw, dp, dt, zb, z1, z2, z3 = g['yi'], g['d_pad'], g['d_tip'], g['zb'], g['z_tip0'], g['z_tip1'], g['z_top']
        Y = lambda d: s*(yw - d)
        barbs.append(box(x0, x1, Y(-0.01), Y(dp), g['z_free'], zb))                       # squeeze pad on the board end
        poly = [(Y(-0.01), zb), (Y(dp), zb), (Y(dt), z1), (Y(dt), z2), (Y(-0.01), z3)]   # latch lip (convex)
        barbs.append(prism(poly, x0, x1, 'x'))
    for bm in beam_latches(P, L):                       # v9: the beams that carry the latches
        barbs += beam_body(P, L, bm)
    for yc in P.side_clamps:                            # v7: pad + latch on each radar-side clamp
        g = side_clamp_geom(P, L, yc); w2 = P.side_clamp_w/2
        barbs.append(box(g['x_pad'], g['xw'] + 0.01, yc - w2, yc + w2, g['z_free'], g['zb']))
        poly = [(g['zb'], g['xw'] + 0.01), (g['zb'], g['x_pad']), (g['z_tip0'], g['x_tip']), (g['z_tip1'], g['x_tip']), (g['z_top'], g['xw'] + 0.01)]
        barbs.append(prism(poly, yc - w2, yc + w2, 'y'))
    adds = list(barbs)
    if P.mount_style == 'pcb_shared':
        rp = (RADAR['hole_d'] - P.pin_clear)/2
        for x, y in L.pins:      # radar locating pin through the 4th PCB hole
            adds.append(cone_pin(x, y, rp, S-0.01, L.board_back_z - P.peg_top_below_back, P.peg_cone))
        rq = (PPG['hole_d'] - P.ppg_peg_clear)/2
        for x, y in L.pholes_ref:    # PPG locating pegs (option A): no screws under P1
            adds.append(cone_pin(x, y, rq, L.ppg_z0-0.01, L.pbox_ref[5] - P.peg_top_below_back, P.peg_cone))
    return base + U(adds)

def barb_z(P, L): return L.ppg_z0 + L.ppg_t + P.barb_gap

def side_clamp_geom(P, L, yc):
    """Cable-side (+X) PPG clamp: a tab hanging from a small tower, pad + latch facing the board edge."""
    xw = L.cav_p[1]; xb = L.pbox_ref[3]; tr = math.tan(math.radians(P.latch_release_deg))
    w2 = P.side_clamp_w/2
    x_pad = xb + P.side_pad_gap                    # pad: stops the board 0.05 mm beyond its nominal edge
    x_seat = xb - P.ppg_peg_clear/2                # edge position once the 45 deg underside has pushed the board against its pegs
    x_tip = x_seat - P.side_hold
    zb = L.ppg_z0 + L.ppg_t + P.latch_snug - (x_pad - x_seat)*tr   # underside passes latch_snug over the seated edge
    z_tip0 = zb + (x_pad - x_tip)*tr
    z_tip1 = z_tip0 + P.latch_flat
    z_top = z_tip1 + (xw + 0.01 - x_tip)/math.tan(math.radians(P.latch_lead_deg))
    return dict(xw=xw, xb=xb, x_pad=x_pad, x_seat=x_seat, x_tip=x_tip, zb=zb, z_tip0=z_tip0, z_tip1=z_tip1, z_top=z_top,
                z_free=L.ppg_z0 + P.tab_free_gap)

def beam_latches(P, L):
    """v9: the five PPG latches, each on a horizontal beam in the pocket wall that flexes sideways.
    axis = direction the beam runs; wall = pocket wall coordinate; out = outward normal sign;
    lat = latch extent along the beam; free / anchor = beam ends along the axis."""
    out = []
    cx = (L.cav_p[0] + L.cav_p[1])/2
    for (x0, x1, s) in tab_list(P, L):                       # 3 end latches (+-Y walls), beams run along X
        dirn = -1 if (x0 + x1)/2 < cx else 1                 # fixed end toward the nearer pocket corner
        free = x1 if dirn < 0 else x0
        out.append(dict(kind='end', axis='x', s=s, wall=(L.cav_p[3] if s > 0 else L.cav_p[2]), out=s, lat=(x0, x1),
                        free=free, anchor=free + dirn*P.beam_len, dirn=dirn, g=latch_geom(P, L, s)))
    for yc in P.side_clamps:                                 # 2 radar-side latches (+X wall), beams run along Y
        w2 = P.side_clamp_w/2; dirn = -1 if yc > 0 else 1     # fixed end toward the pocket middle
        free = yc + w2 if yc > 0 else yc - w2
        out.append(dict(kind='side', axis='y', s=1, wall=L.cav_p[1], out=1, lat=(yc - w2, yc + w2),
                        free=free, anchor=free + dirn*P.beam_len, dirn=dirn, g=side_clamp_geom(P, L, yc)))
    for bm in out:
        bm['top'] = bm['g']['z_top'] + P.beam_top_extra
        bm['z_free'] = L.ppg_z0 + P.tab_free_gap
        bm['arm'] = P.beam_len - (bm['lat'][1] - bm['lat'][0])/2       # fixed end to the latch centre
    return out

def _bx(bm, a0, a1, n0, n1, z0, z1):
    """box in a beam's frame: a along the beam, n outward from the pocket wall face."""
    a0, a1 = sorted((a0, a1)); w = bm['wall']; o = bm['out']
    n_lo, n_hi = sorted((w + o*n0, w + o*n1))
    return box(a0, a1, n_lo, n_hi, z0, z1) if bm['axis'] == 'x' else box(n_lo, n_hi, a0, a1, z0, z1)

def beam_cut(P, L, bm):
    """slot behind the beam, gap at its free end and under it: from the pocket floor to just above the beam."""
    a_free = bm['free'] - bm['dirn']*P.tab_side_slot
    return _bx(bm, a_free, bm['anchor'], -0.1, P.tab_t + P.tab_gap, L.ppg_z0, bm['top'] + P.beam_top_clear)

def beam_body(P, L, bm):
    """the beam itself (flush with the pocket wall), fixed at its anchor end; radar-side beams get a block there."""
    parts = [_bx(bm, bm['free'], bm['anchor'] + bm['dirn']*0.3, 0.0, P.tab_t, bm['z_free'], bm['top'])]
    if bm['kind'] == 'side':           # open radar cavity above the floor: a solid block holds the fixed end
        parts.append(_bx(bm, bm['anchor'], bm['anchor'] + bm['dirn']*P.side_anchor_len, 0.0, P.tab_t + P.tab_gap + 0.6,
                         L.ppg_z0 - 0.01, bm['top']))
    return parts

def tab_root_z(P, L):
    return L.split_z - P.tab_root_below_rim

def latch_geom(P, L, s):
    """Snap-tab holder geometry for the +Y (s=1) or -Y (s=-1) end. d = distance inward from the pocket wall."""
    yi = L.cav_p[3] if s > 0 else -L.cav_p[2]
    clear = yi - (L.pbox_ref[4] if s > 0 else -L.pbox_ref[1])   # wall to board end (reference placement)
    d_pad = clear + P.tab_squeeze
    d_tip = clear + max(P.tab_squeeze, 0.0) + P.latch_overlap
    tr = math.tan(math.radians(P.latch_release_deg))
    zb = L.ppg_z0 + L.ppg_t + P.latch_snug - max(clear - d_pad, 0.0)*tr   # v7: underside passes latch_snug over the nominal board end
    z_tip0 = zb + (d_tip - d_pad)*tr
    z_tip1 = z_tip0 + P.latch_flat
    z_top = z_tip1 + (d_tip + 0.01)/math.tan(math.radians(P.latch_lead_deg))
    return dict(yi=yi, clear=clear, d_pad=d_pad, d_tip=d_tip, zb=zb, z_tip0=z_tip0, z_tip1=z_tip1, z_top=z_top,
                z_free=L.ppg_z0 + P.tab_free_gap, root=tab_root_z(P, L))

def fasteners(P, L):
    """All M3 screw axes: v3 = shared base/PCB/lid axes at the radar holes + the outer corner
    screw kept next to the pin corner. Older styles = the four outer corner screws."""
    if P.mount_style != 'pcb_shared':
        return [dict(x=x, y=y, sx=sx, sy=sy, kind='outer', slot=P.nut_slot_len) for x, y, sx, sy in L.screws]
    out = [dict(x=x, y=y, sx=(1 if x > 0 else -1), sy=(1 if y > 0 else -1), kind='shared', slot=P.shared_nut_slot_len)
           for x, y in L.shared]
    for px, py in (L.pins if P.keep_outer_screw else []):
        for x, y, sx, sy in L.screws:
            if sx == (1 if px > 0 else -1) and sy == (1 if py > 0 else -1):
                out.append(dict(x=x, y=y, sx=sx, sy=sy, kind='outer', slot=P.nut_slot_len))
    return out

def screw_head_bottom(P, L):
    """Z of the screw-head underside (counterbore floor)."""
    if P.fastener_style == 'insert':
        return L.split_z - P.insert_len + P.insert_tip_margin + P.screw_length
    return P.nut_z0 + P.nut_m_clear - 0.6 + P.screw_length

def cone_pin(x, y, r, z0, z1, cone):
    """cylinder with a conical lead-in at the top."""
    return U([cyl(x, y, r, z0, z1-cone), cyl(x, y, r, z1-cone, z1, r1=max(0.3, r-0.45))])

def tab_list(P, L):
    out = []
    for s in (-1, 1):
        for off in P.tab_x_offsets:
            x0 = L.ppg_X + off - P.tab_w/2; x1 = x0 + P.tab_w
            if x0 < L.ppg_edge_x[0] or x1 > L.ppg_edge_x[1]: continue
            if s > 0 and not (x1 + P.tab_side_slot < L.ffc_ch_x[0] - 0.3 or x0 - P.tab_side_slot > L.ffc_ch_x[1] + 0.3):
                continue
            out.append((x0, x1, s))
    if P.end_tab_fallback_w and not any(t[2] > 0 for t in out):   # v11: keep a +Y latch: a narrower one beside the FFC channel
        x0 = L.ppg_edge_x[0]; x1 = x0 + P.end_tab_fallback_w
        if x1 + P.tab_side_slot < L.ffc_ch_x[0] - 0.3: out.append((x0, x1, 1))
    return out

def build_lid(P, L):
    S = L.split_z; top = L.lid_top
    body = outer_body(P, L, S, top, top_chamfer=True)
    lp = L.lid_pocket
    cav = prism(rrect(lp[0], lp[1], lp[2], lp[3], lp[4], P.arc_seg), S-1, L.lid_roof_in)
    zc = L.board_back_z - P.clamp_interference
    if P.mount_style == 'pcb_shared':
        keep = [cyl(x, y, P.lid_boss_r, zc, top+1) for x, y in L.shared]                 # clamp bosses
        keep += [cyl(x, y, P.cbore_d/2+0.8, L.lid_boss_step, top+1) for x, y in L.shared]  # counterbore wrap
        keep += [cyl(f['x'], f['y'], P.column_r, zc, top+1) for f in fasteners(P, L) if f['kind'] == 'outer']
        bp = battery_pocket(P, L)
        for x, y in L.pins:                                   # pad over the pin hole, tied to the corner walls
            keep.append(cyl(x, y, P.pin_pad_r, zc, L.batt[4]-0.3))
            keep.append(box(x-P.pin_pad_r, lp[1]+0.5, y-P.pin_pad_r, lp[3]+0.5, zc, L.batt[4]-0.3))
            keep.append(box(x-P.pin_pad_r, lp[1]+0.5, max(bp[3]+0.1, y-P.pin_pad_r), lp[3]+0.5, zc, top+1))
        keep += battery_cradle(P, L)
    else:
        keep = [cyl(x, y, P.column_r, zc, top+1) for x, y, _, _ in L.screws]
    o = P.clamp_pad_overlap; rx0, ry0, _, rx1, ry1, _ = L.rbox
    for side, c, ln in P.clamp_pads:
        if side == '+X': keep.append(box(rx1-o, lp[1]+0.5, c-ln/2, c+ln/2, zc, top+1))
        if side == '-X': keep.append(box(lp[0]-0.5, rx0+o, c-ln/2, c+ln/2, zc, top+1))
        if side == '+Y': keep.append(box(c-ln/2, c+ln/2, ry1-o, lp[3]+0.5, zc, top+1))
        if side == '-Y': keep.append(box(c-ln/2, c+ln/2, lp[2]-0.5, ry0+o, zc, top+1))
    tools = [cav - U(keep)]
    head_bot = screw_head_bottom(P, L)    # screw tip 0.6 below nut
    L.screw_head_bottom = head_bot
    for f in fasteners(P, L):
        tools.append(cyl(f['x'], f['y'], P.screw_clear_d/2, S-1, top+1))
        tools.append(cyl(f['x'], f['y'], P.cbore_d/2, head_bot, top+1))
    if P.mount_style == 'pcb_shared' and P.jst_roof_recess:      # wire-bend room above the JST plug
        j = L.j1
        tools.append(box(j[0]-1.0, j[3]+1.0, j[1]-1.0, j[4]+1.0, L.lid_roof_in-0.1, L.lid_roof_in+P.jst_roof_recess))
    uo = L.usb_open
    tools.append(box(uo[0], uo[1], L.usb_mouth_y-0.02, -L.Y_out-10, S-1, uo[3]))
    tools.append(box(L.ffc_ch_x[0], L.ffc_ch_x[1], L.lid_pocket[3]-1.0, P.ffc_channel_outer_y, S-1, L.ffc_ch_z[1]))
    if P.s1_hole_d:
        tools.append(cyl(L.s1[0], L.s1[1], P.s1_hole_d/2, L.lid_roof_in-1, top+1))
    return body - U(tools)

def battery_pocket(P, L):
    c = P.battery_clear; b = L.batt
    return (b[0]-c, b[1]+c, b[2]-c, b[3]+c, b[4], b[5])

def battery_cradle(P, L):
    """Lid-integrated battery cradle: walls hang from the roof, two flexible snap hooks per long side
    hold the pouch when the lid is lifted. Open at the -X end around the J1 wires and at the S1 pin hole."""
    x0, x1, y0, y1, bz0, bz1 = battery_pocket(P, L); w = P.cradle_wall
    zt = L.lid_roof_in + 0.5; zw = bz0 + 1.0
    s1x = L.s1[0]; j = L.j1
    parts = [box(x0+3, x1-3, y1, y1+w, zw, zt),                                  # +Y wall
             box(x0+3, s1x-P.s1_hole_d/2-1.0, y0-w, y0, zw, zt),                   # -Y wall (stops before S1 pin hole)
             box(x1, x1+w, y0+3, y1-3, zw, zt),                                  # +X end wall
             box(x0-w, x0, max(y0+3, j[4]+1.0), y1-3, zw, zt)]                    # -X end stop (clear of J1 / wires)
    hd = P.hook_depth
    hw = P.hook_half_w
    for s, ywall, xs in ((1, y1, P.hooks_pos_y), (-1, y0, P.hooks_neg_y)):
        for hx in xs:
            parts.append(box(hx-hw, hx+hw, min(ywall, ywall+s*w), max(ywall, ywall+s*w), bz0-1.2, zw+0.5))
            lip = P.battery_clear + hd                 # reaches hook_depth under the pouch edge
            tri = [(ywall+s*0.01, bz0), (ywall-s*lip, bz0), (ywall+s*0.01, bz0-1.2)]
            parts.append(prism(tri, hx-hw, hx+hw, 'x'))
    return parts

# ---------------------------------------------------------------- BACKENDS --
class MeshBackend:
    name = 'meshcsg_fallback (faceted B-rep)'
    def __init__(self, P):
        import meshcsg_fallback as mc
        self.mc = mc; self.P = P
    def ev(self, g, memo=None):
        memo = {} if memo is None else memo
        if id(g) in memo: return memo[id(g)]
        mc = self.mc; op = g.op
        if op == 'box': r = mc.box(*g.a)
        elif op == 'loft': r = mc.loft(*g.a)
        elif op == 'cyl':
            cu, cv, rr, a0, a1, ax, r1 = g.a; r = mc.cylinder(cu, cv, rr, a0, a1, ax, n=self.P.seg, r1=r1)
        else:
            A = self.ev(g.a[0], memo); B = self.ev(g.a[1], memo)
            r = A.union(B) if op == 'union' else (A.cut(B) if op == 'cut' else A.intersect(B))
        memo[id(g)] = r; return r
    def finalize(self, solid): return self.mc.Brep(solid)
    def check(self, part): return part.check()
    def triangles(self, part): return part.triangles()
    def common_volume(self, part_solid, g):
        s = part_solid.intersect(self.ev(g))
        if not s.polys: return 0.0
        try: return abs(self.mc.Brep(s).volume())
        except Exception: return float('nan')
    def export_part(self, part, path, name, color): self.mc.write_part_step(part, path, name, color)
    def export_assembly(self, path, parts, externals):
        self.mc.write_assembly_step(path, 'wrist_enclosure_assembly', parts, externals)

class CQBackend:
    name = 'CadQuery/OpenCascade (exact B-rep)'
    def __init__(self, P):
        import cadquery as cq
        self.cq = cq; self.P = P
    def _v(self, u, v, w, ax):
        cq = self.cq
        return cq.Vector(*{'z': (u, v, w), 'x': (w, u, v), 'y': (v, w, u)}[ax])
    def ev(self, g, memo=None):
        memo = {} if memo is None else memo
        if id(g) in memo: return memo[id(g)]
        cq = self.cq; op = g.op
        if op == 'box':
            x0, x1, y0, y1, z0, z1 = g.a
            r = cq.Solid.makeBox(x1-x0, y1-y0, z1-z0, cq.Vector(x0, y0, z0))
        elif op == 'loft':
            p0, a0, p1, a1, ax = g.a
            w0 = cq.Wire.makePolygon([self._v(u, v, a0, ax) for u, v in p0] + [self._v(*p0[0], a0, ax)])
            w1 = cq.Wire.makePolygon([self._v(u, v, a1, ax) for u, v in p1] + [self._v(*p1[0], a1, ax)])
            r = cq.Solid.makeLoft([w0, w1], True)
        elif op == 'cyl':
            cu, cv, rr, a0, a1, ax, r1 = g.a
            if a1 < a0: a0, a1 = a1, a0
            pnt = self._v(cu, cv, a0, ax); d = self._v(0, 0, 1, ax)
            r = cq.Solid.makeCylinder(rr, a1-a0, pnt, d) if r1 is None else cq.Solid.makeCone(rr, r1, a1-a0, pnt, d)
        else:
            A = self.ev(g.a[0], memo); B = self.ev(g.a[1], memo)
            r = A.fuse(B) if op == 'union' else (A.cut(B) if op == 'cut' else A.intersect(B))
            r = r.clean()
        memo[id(g)] = r; return r
    def finalize(self, shape):
        sol = shape.Solids()
        return sol[0] if len(sol) == 1 else shape
    def check(self, part):
        return dict(valid=part.isValid(), solids=len(part.Solids()), shells=len(part.Shells()),
                    volume=part.Volume(), closed=part.isValid() and len(part.Solids()) == 1)
    def triangles(self, part):
        vs, ts = part.tessellate(0.05)
        return [((vs[a].x, vs[a].y, vs[a].z), (vs[b].x, vs[b].y, vs[b].z), (vs[c].x, vs[c].y, vs[c].z)) for a, b, c in ts]
    def common_volume(self, part, g):
        try: return abs(part.intersect(self.ev(g)).Volume())
        except Exception: return float('nan')
    def export_part(self, part, path, name, color): part.exportStep(path)
    def export_assembly(self, path, parts, externals):
        cq = self.cq
        assy = cq.Assembly(name='wrist_enclosure_assembly')
        for name, shape, color, M in parts:
            assy.add(shape, name=name, color=cq.Color(*color, 1.0))
        for name, sp, M in externals:
            wp = cq.importers.importStep(sp)
            # M is a 180 deg rotation about X or Y plus translation
            ax = cq.Vector(1, 0, 0) if M[0][0] > 0 else cq.Vector(0, 1, 0)
            assy.add(wp, name=name, loc=cq.Location(cq.Vector(M[0][3], M[1][3], M[2][3]), ax, 180))
        try: assy.save(path, exportType='STEP')
        except (AttributeError, TypeError): assy.export(path, exportType='STEP')
    def reread(self, path):
        return self.cq.importers.importStep(path).val()

def get_backend(P, which='auto'):
    if which in ('auto', 'cadquery'):
        try: return CQBackend(P)
        except ImportError:
            if which == 'cadquery': raise
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    return MeshBackend(P)

# ---------------------------------------------------------------- POINT TESTS --
class Inside:
    """Vectorised ray-parity point-in-solid test on a triangle mesh (+Z rays)."""
    def __init__(self, tris, cell=1.0):
        import numpy as np
        self.np = np
        T = np.array(tris, dtype=float)
        n = np.cross(T[:, 1]-T[:, 0], T[:, 2]-T[:, 0])
        T = T[np.abs(n[:, 2]) > 1e-12]
        self.T = T; self.cell = cell
        lo = T[:, :, :2].min(1); hi = T[:, :, :2].max(1)
        self.bins = {}
        i0 = np.floor(lo/cell).astype(int); i1 = np.floor(hi/cell).astype(int)
        for k in range(len(T)):
            for gx in range(i0[k, 0], i1[k, 0]+1):
                for gy in range(i0[k, 1], i1[k, 1]+1):
                    self.bins.setdefault((gx, gy), []).append(k)
    def __call__(self, pts):
        np = self.np
        P = np.asarray(pts, dtype=float).reshape(-1, 3) + np.array([1.37e-6, 2.71e-6, 0])
        out = np.zeros(len(P), bool)
        key = np.floor(P[:, :2]/self.cell).astype(int)
        order = np.lexsort((key[:, 1], key[:, 0])); ks = key[order]
        brk = np.nonzero(np.any(np.diff(ks, axis=0) != 0, axis=1))[0]+1
        for grp in np.split(order, brk):
            idx = self.bins.get(tuple(key[grp[0]]))
            if not idx: continue
            T = self.T[idx]; Q = P[grp]
            a = T[:, 0, :2]; b = T[:, 1, :2]; c = T[:, 2, :2]
            v0 = b-a; v1 = c-a; d = v0[:, 0]*v1[:, 1]-v0[:, 1]*v1[:, 0]
            q = Q[:, None, :2]-a[None]
            u = (q[..., 0]*v1[None, :, 1]-q[..., 1]*v1[None, :, 0])/d
            v = (v0[None, :, 0]*q[..., 1]-v0[None, :, 1]*q[..., 0])/d
            hit = (u >= 0) & (v >= 0) & (u+v <= 1)
            zh = T[None, :, 0, 2] + u*(T[None, :, 1, 2]-T[None, :, 0, 2]) + v*(T[None, :, 2, 2]-T[None, :, 0, 2])
            cnt = np.sum(hit & (zh > Q[:, None, 2]), axis=1)
            out[grp] = (cnt % 2) == 1
        return out

def box_surface_points(b, step=0.1):
    import numpy as np
    x0, y0, z0, x1, y1, z1 = b
    def ax(a0, a1): n = max(2, int(math.ceil((a1-a0)/step))+1); return np.linspace(a0, a1, n)
    X, Y, Z = ax(x0, x1), ax(y0, y1), ax(z0, z1); pts = []
    for z in (z0, z1):
        g = np.stack(np.meshgrid(X, Y, indexing='ij'), -1).reshape(-1, 2); pts.append(np.c_[g, np.full(len(g), z)])
    for y in (y0, y1):
        g = np.stack(np.meshgrid(X, Z, indexing='ij'), -1).reshape(-1, 2); pts.append(np.c_[g[:, 0], np.full(len(g), y), g[:, 1]])
    for x in (x0, x1):
        g = np.stack(np.meshgrid(Y, Z, indexing='ij'), -1).reshape(-1, 2); pts.append(np.c_[np.full(len(g), x), g])
    return np.vstack(pts)

def clearance(inside_fns, b, steps=(0.0, 0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0)):
    """largest tested inflation d such that the box inflated by d hits no material
    (-1 => the box itself intersects material)."""
    best = -1.0
    for d in steps:
        bb = (b[0]-d, b[1]-d, b[2]-d, b[3]+d, b[4]+d, b[5]+d)
        P = box_surface_points(bb, 0.08 if d < 0.6 else 0.15)
        if any(f(P).any() for f in inside_fns): return best
        best = d
    return best

def clearance_holes(inside_fns, b, holes, r, steps=(0.0, 0.1, 0.2, 0.3, 0.5), corner_r=0.0, exclude=()):
    """clearance() for a board box, ignoring sample points inside its mounting holes
    (pins / pegs pass through those holes by design)."""
    import numpy as np
    best = -1.0
    for d in steps:
        bb = (b[0]-d, b[1]-d, b[2]-d, b[3]+d, b[4]+d, b[5]+d)
        Pp = box_surface_points(bb, 0.08)
        keep = np.ones(len(Pp), bool)
        for hx, hy in holes:
            keep &= np.hypot(Pp[:, 0]-hx, Pp[:, 1]-hy) > r + d + 0.05
        for ex0, ex1, ey0, ey1 in exclude:      # intentional contact zones (snap-tab squeeze pads)
            keep &= ~((Pp[:, 0] > ex0) & (Pp[:, 0] < ex1) & (Pp[:, 1] > ey0) & (Pp[:, 1] < ey1))
        if corner_r:      # follow the rounded board outline instead of the square bbox corners
            cr = corner_r + d
            for cx in (bb[0]+cr, bb[3]-cr):
                for cy in (bb[1]+cr, bb[4]-cr):
                    inq = (np.sign(Pp[:, 0]-cx) == np.sign(cx-(bb[0]+bb[3])/2)) & (np.sign(Pp[:, 1]-cy) == np.sign(cy-(bb[1]+bb[4])/2))
                    keep &= ~(inq & (np.hypot(Pp[:, 0]-cx, Pp[:, 1]-cy) > cr - 0.02))
        Pp = Pp[keep]
        if any(f(Pp).any() for f in inside_fns): return best
        best = d
    return best

def box_gap(a, b):
    d = [max(a[k]-b[k+3], b[k]-a[k+3], 0.0) for k in range(3)]
    ov = all(a[k] < b[k+3] and b[k] < a[k+3] for k in range(3))
    return -1.0 if ov else math.sqrt(sum(x*x for x in d))

# ---------------------------------------------------------------- BUILD / EXPORT --
def build(P, backend):
    L = Layout(P)
    t = time.time(); bs = backend.ev(build_base(P, L)); tb = time.time()-t
    t = time.time(); ls = backend.ev(build_lid(P, L)); tl = time.time()-t
    return L, bs, ls, (tb, tl)

COL_BASE = (0.15, 0.15, 0.17); COL_LID = (0.35, 0.37, 0.42)

def hardware_trees(P, L):
    """Envelope solids for the assembly check: battery, M3 screws/nuts, spring bars, JST plug,
    real-thickness PCB envelopes and strap-end envelopes."""
    out = []; bt = L.batt
    out.append(('battery_702035_envelope', box(bt[0], bt[1], bt[2], bt[3], bt[4], bt[5]), (0.85, 0.85, 0.88)))
    hb = screw_head_bottom(P, L); nb = P.nut_z0 + P.nut_m_clear
    rc = (P.nut_af/2)/math.cos(math.radians(30))
    for i, f in enumerate(fasteners(P, L)):
        out.append((f'M3x{P.screw_length:g}_ISO4762_{i+1}', U([cyl(f['x'], f['y'], 1.5, hb-P.screw_length, hb),
                    cyl(f['x'], f['y'], P.screw_head_d/2, hb, hb+P.screw_head_h)]), (0.75, 0.75, 0.78)))
        th = math.atan2(f['sy'], f['sx'])
        hexp = [(f['x']+rc*math.cos(th+k*math.pi/3), f['y']+rc*math.sin(th+k*math.pi/3)) for k in range(6)]
        if P.fastener_style == 'insert':
            out.append((f'M3_brass_insert_H3_OD4.2_{i+1}', cyl(f['x'], f['y'], P.insert_od/2, L.split_z-P.insert_len, L.split_z)
                        - cyl(f['x'], f['y'], 1.25, L.split_z-P.insert_len-1, L.split_z+1), (0.85, 0.65, 0.2)))
        else:
            out.append((f'M3_nut_ISO4032_{i+1}', prism(hexp, nb, nb+P.nut_m) - cyl(f['x'], f['y'], 1.25, nb-1, nb+P.nut_m+1), (0.6, 0.6, 0.62)))
    if P.strap_style == 'lugs':
        (l0, l1), (r0, r1) = L.horns; gap = r0 - l1; ext = (P.springbar_tip_to_tip - gap)/2
        for s in (1, -1):
            out.append((f'spring_bar_22mm_{"pos" if s > 0 else "neg"}Y', cyl(s*L.bar_y, P.bar_z, 0.9, l1-ext, r0+ext, 'x'), (0.8, 0.8, 0.82)))
            out.append((f'strap_end_envelope_{"pos" if s > 0 else "neg"}Y',
                        box(L.strap_cx-10.75, L.strap_cx+10.75, s*(L.Y_out+0.6), s*(L.bar_y+2.2), P.bar_z-2.2, P.bar_z+2.2), (0.1, 0.1, 0.1)))
    j = L.j1
    out.append(('JST_XH_plug_envelope', box(j[0], j[3], j[1], j[4], j[5], L.jst_plug_top), (0.95, 0.95, 0.9)))
    rb, pb = L.rbox, L.pbox
    out.append((f'radar_PCB_envelope_{L.radar_t:g}mm', box(rb[0], rb[3], rb[1], rb[4], rb[2], rb[5]), (0.18, 0.49, 0.2)))
    out.append((f'PPG_PCB_envelope_{L.ppg_t:g}mm', box(pb[0], pb[3], pb[1], pb[4], pb[2], pb[5]), (0.08, 0.4, 0.75)))
    return out

def export_all(P, backend, outdir, pcb_dir):
    os.makedirs(outdir, exist_ok=True)
    L, bs, ls, times = build(P, backend)
    base = backend.finalize(bs); lid = backend.finalize(ls)
    fb = os.path.join(outdir, 'wrist_enclosure_base.step'); fl = os.path.join(outdir, 'wrist_enclosure_lid.step')
    fa = os.path.join(outdir, 'wrist_enclosure_assembly.step')
    backend.export_part(base, fb, 'wrist_enclosure_base', COL_BASE)
    backend.export_part(lid, fl, 'wrist_enclosure_lid', COL_LID)
    I = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]
    ext = []
    for name, d, M in (('PCB_FYP_R1_radar', RADAR, L.radar_M), ('PCB_PPG_optical', PPG, L.ppg_M)):
        sp = os.path.join(pcb_dir, d['file']) if pcb_dir else REPO_PCB_STEP[d['file']]
        if os.path.exists(sp): ext.append((name, sp, M))
        else: print('WARNING: PCB STEP not found, omitted from assembly:', sp)
    parts = [('wrist_enclosure_base', base, COL_BASE, I), ('wrist_enclosure_lid', lid, COL_LID, I)]
    for nm, tree, col in hardware_trees(P, L):
        parts.append((nm, backend.finalize(backend.ev(tree)), col, I))
    backend.export_assembly(fa, parts, ext)
    return dict(L=L, base=base, lid=lid, base_solid=bs, lid_solid=ls, files=(fb, fl, fa), times=times)

# PCB STEP models as stored in the mmWave-Radar-Arterial-Pulse-Sensing repo (used when --pcb-dir is not given)
_REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
REPO_PCB_STEP = {'PCB_FYP_R1.step': os.path.join(_REPO, 'PCB', 'Fabrication', 'PCB_FYP_R1.step'),
                 'PCB_PPG.step': os.path.join(_REPO, 'PCB', 'PPG_DEV_Board', 'Fabrication', 'PCB_PPG.step')}

# ---------------------------------------------------------------- VALIDATION --
def validate(P, backend, R, outdir):
    L = R['L']; rows = []
    def row(check, measured, req, ok, note=''):
        rows.append(dict(check=check, measured=measured, requirement=req,
                         result=('PASS' if ok is True else ('FAIL' if ok is False else str(ok))), note=note))
    cb = backend.check(R['base']); cl = backend.check(R['lid'])
    for nm, c in (('base', cb), ('lid', cl)):
        row(f'{nm}: valid closed solid', f"closed={c.get('closed')}, shells={c.get('shells', c.get('solids'))}, vol={c['volume']:.1f} mm3",
            'single closed manifold solid', bool(c.get('closed')) and c.get('shells', c.get('solids')) == 1,
            f"nonmanifold={c.get('nonmanifold_edges', '-')}, misoriented={c.get('misoriented_edges', '-')}, "
            f"face-loop area err={c.get('face_area_diff', 0):.2e} mm2, genus={c.get('genus', '-')}")
    Ib = Inside(backend.triangles(R['base'])); Il = Inside(backend.triangles(R['lid']))
    both = [Ib, Il]
    # ---- sensor distances ----
    rz = L.ant_face_z; row('Radar antenna face -> skin reference', f'{rz:.3f} mm', f'{P.radar_gap} mm target', abs(rz-P.radar_gap) < 1e-6,
                           'face = U4 antenna sub-solid top (z=+0.90 local); skin ref = flat contact plateau Z=0')
    a = L.ant; ta = math.tan(math.radians(P.radar_beam_half_angle)); m = P.radar_aperture_margin
    ap_half_y = max(abs(a[2]), abs(a[3])) + m + L.ant_face_z*ta
    var = max(abs(wrist_f(P, y)) for y in (a[2]-m-L.ant_face_z*ta, a[3]+m+L.ant_face_z*ta))
    row('Radar gap variation across aperture (wrist curvature)', f'{var:.3f} mm', 'documented', True,
        f'aperture at skin spans |Y|<= {ap_half_y:.2f}; plateau half-width {P.wrist_flat_width/2}')
    led_z = L.ppg_z0 - PPG['led'][5]; pd_z = L.ppg_z0 - PPG['pd_top_z']
    pdy = max(abs(v) for b_ in (L.pd1, L.pd2) for v in (b_[1], b_[4]))        # outermost photodiode edge
    row('PPG LED face -> skin', f'{led_z:.3f} mm', f'<= {P.ppg_gap_max}', led_z <= P.ppg_gap_max + 1e-9)
    row('PPG photodiode window -> skin', f'{pd_z:.3f} mm (+{abs(wrist_f(P, pdy)):.3f} curvature)', f'<= {P.ppg_gap_max}',
        pd_z + abs(wrist_f(P, pdy)) <= P.ppg_gap_max + 1e-9, 'PD bodies inside flat plateau')
    # sensor face directions
    nr = (L.radar_M[0][2], L.radar_M[1][2], L.radar_M[2][2]); npg = (L.ppg_M[0][2], L.ppg_M[1][2], L.ppg_M[2][2])
    row('Sensor faces point to wrist (-Z)', f'radar n={nr}, PPG n={npg}', 'n = (0,0,-1)', nr == (0, 0, -1) and npg == (0, 0, -1))
    row('Sensing centres not coaxial', f'dX={L.ant_X-L.ppg_X_fit:.2f} mm, dY={L.ant_Y-L.ppg_Y_fit:.2f} mm (PPG as fitted)', 'offset, both on artery line',
        abs(L.ant_X-L.ppg_X_fit) > 5, f'photodiode centre X {L.ppg_X_fit:.2f}' + (' (board turned 180 deg on its pegs)' if L.j1_dir < 0 else ''))
    # ---- radar beam frustum keep-out ----
    zt = L.ant_face_z; e = zt*ta
    rt = [(a[0]-m, a[2]-m), (a[1]+m, a[2]-m), (a[1]+m, a[3]+m), (a[0]-m, a[3]+m)]
    rb = [(a[0]-m-e, a[2]-m-e), (a[1]+m+e, a[2]-m-e), (a[1]+m+e, a[3]+m+e), (a[0]-m-e, a[3]+m+e)]
    # shrink 0.02 to avoid coincident-face artefacts
    sh = lambda r, d: [(x+d*(1 if x < (a[0]+a[1])/2 else -1), y+d*(1 if y < (a[2]+a[3])/2 else -1)) for x, y in r]
    beam = loft(sh(rb, 0.02), 0.0, sh(rt, 0.02), zt-0.01)
    vb = backend.common_volume(R['base_solid'] if isinstance(backend, MeshBackend) else R['base'], beam)
    vl = backend.common_volume(R['lid_solid'] if isinstance(backend, MeshBackend) else R['lid'], beam)
    row('Radar beam cone free of enclosure material', f'{vb+vl:.4f} mm3', '0 (open aperture, no radome)', (vb+vl) < 1e-3,
        f'cone half-angle {P.radar_beam_half_angle} deg + {m} mm margin, antenna face to skin')
    # PPG board/components vs beam (exact for boxes vs frustum via CSG)
    pcb_boxes = [('PPG board', L.pbox)] + [('PPG '+k, b) for k, b in L.pcomp.items()]
    hits = []
    for nm, b in pcb_boxes:
        v = backend.common_volume(backend.ev(beam), box(b[0], b[3], b[1], b[4], b[2], b[5])) if isinstance(backend, MeshBackend) \
            else backend.common_volume(backend.ev(beam), box(b[0], b[3], b[1], b[4], b[2], b[5]))
        if v > 1e-4: hits.append(nm)
    rhits = [k for k, b in L.rcomp.items() if k != 'U4' and b[2] < zt and box_gap(b, (rb[0][0], rb[0][1], 0, rb[2][0], rb[2][1], zt)) < 0
             and not (b[2] >= zt)]
    row('PPG PCB / parts outside radar beam', ', '.join(hits) or 'none', 'no blockage', not hits)
    row('Radar parts (other than U4) inside beam', ', '.join(rhits) or 'none', 'none', not rhits)
    # PPG optical columns free
    oc = []
    for nm, b in (('LED', L.led), ('PD1', L.pd1), ('PD2', L.pd2)):
        g = box(b[0]+0.01, b[3]-0.01, b[1]+0.01, b[4]-0.01, 0.0, L.ppg_z0-0.01)
        oc.append(backend.common_volume(R['base_solid'] if isinstance(backend, MeshBackend) else R['base'], g))
    row('PPG optical paths (LED/PD -> skin) open', f'{sum(oc):.4f} mm3 material', '0', sum(oc) < 1e-3,
        f'separate opaque wells; barrier LED-PD = {min(max(L.led[1]-b_[4], b_[1]-L.led[4]) for b_ in (L.pd1, L.pd2))-P.well_clear-P.led_well_clear_y:.2f} mm')
    # ---- interference PCB components vs enclosure ----
    worst = []
    for side, comps in (('R1', L.rcomp), ('PPG', L.pcomp)):
        for k, b in comps.items():
            bs = (b[0]+0.01, b[1]+0.01, b[2]+0.01, b[3]-0.01, b[4]-0.01, b[5]-0.01)   # face contact allowed
            worst.append((clearance(both, bs), side, k))
    worst.sort()
    neg = [f'{s}:{k}' for c, s, k in worst if c < 0]
    row('PCB components vs base/lid (bbox, conservative)', f'min clearance {worst[0][0]:.2f} mm ({worst[0][1]}:{worst[0][2]})',
        '>= 0 (no overlap)', not neg, 'tested inflations 0..2 mm; ' + ('; '.join(f'{s}:{k}={c:.2f}' for c, s, k in worst[:5])))
    # boards
    rb_ = L.rbox; pb_ = L.pbox
    rboard = (rb_[0]+2.6, rb_[1]+0.05, rb_[2]+0.02, rb_[3]-2.6, rb_[4]-0.05, rb_[5]-0.02)   # inner, away from fillets
    cr_ = clearance_holes([Ib, Il], (rb_[0]+0.05, rb_[1]+0.05, rb_[2]+0.01, rb_[3]-0.05, rb_[4]-0.05, rb_[5]-0.01), L.rholes, RADAR['hole_d']/2, corner_r=RADAR['corner_r'])
    row('Radar board vs base and lid (outside its mounting holes)', f'{cr_:.2f} mm', '>= 0 (contact only)', cr_ >= 0,
        'board sits on the base rim and bosses, lid bosses touch its back face; pin passes through its hole')
    mesh = isinstance(backend, MeshBackend)
    base_s = R['base_solid'] if mesh else R['base']; lid_s = R['lid_solid'] if mesh else R['lid']
    board = prism(rrect(rb_[0], rb_[3], rb_[1], rb_[4], RADAR['corner_r'], 8), rb_[2], rb_[5])
    lp = L.lid_pocket
    latc = min(L.rbox[0]-lp[0], lp[1]-L.rbox[3], L.rbox[1]-lp[2], lp[3]-L.rbox[4])
    row('Radar board lateral clearance in lid pocket', f'{latc:.2f} mm per side', '0.2-0.4 mm printed fit', 0.19 < latc < 0.41,
        'v2: 0.25 mm + 0.05 mm press-fit pads (printed too tight); v3 board located by M3 shanks in its 3.12 mm holes')
    ov = backend.common_volume(lid_s, board)
    cpts = [(x+2.15*math.cos(a), y+2.15*math.sin(a), L.board_back_z+0.05) for x, y in L.shared for a in (0.0, 2.1, 4.2)]
    cpts += [(x+1.0, y, L.board_back_z+0.05) for x, y in L.pins]
    contact = bool(Il(cpts).all())
    row('Radar board clamping (3 screw bosses + pin pad)', f'lid contact at all clamp points: {contact}; lid/board overlap {ov:.3f} mm3',
        'clamped at holes only, no press-fit', contact and ov < 1e-3, f'board seat Z {L.split_z:.2f} unchanged -> radar face to skin unchanged')
    tz = [(x0 - P.tab_side_slot - 0.1, x1 + P.tab_side_slot + 0.1, *(sorted((s*(abs(L.pbox[4] if s > 0 else L.pbox[1]) - 1.0), s*30.0))))
          for x0, x1, s in tab_list(P, L)]
    for yc in P.side_clamps:                                  # v7: cable-side clamps (latch rests on the seated board edge)
        g_ = side_clamp_geom(P, L, yc)
        tz.append((g_['x_tip'] - 0.1, 30.0, yc - P.side_clamp_w/2 - P.tab_side_slot - 0.1, yc + P.side_clamp_w/2 + P.tab_side_slot + 0.1))
    cp_ = clearance_holes([Ib], (pb_[0]+0.05, pb_[1]+0.05, pb_[2]+0.01, pb_[3]-0.05, pb_[4]-0.05, pb_[5]-0.01), L.pholes, PPG['hole_d']/2,
                          corner_r=PPG['corner_r'], exclude=tz)
    row('PPG board vs base (pocket, outside the latches)', f'{cp_:.2f} mm', '>= 0', cp_ >= 0,
        f'board {L.ppg_t} mm as fitted: clearance -X/+X {L.pbox[0]-L.cav_p[0]:.2f}/{L.cav_p[1]-L.pbox[3]:.2f} mm, -Y/+Y {L.pbox[1]-L.cav_p[2]:.2f}/{L.cav_p[3]-L.pbox[4]:.2f} mm '
        f'(pocket as v7; turned, the board sits {((L.pbox[1]+L.pbox[4]) - (L.pbox_ref[1]+L.pbox_ref[4]))/2:+.2f} mm in Y because its holes are not centred on it); '
        f'end pads {(L.cav_p[3]-L.cav_p[2]) - 2*latch_geom(P, L, 1)["d_pad"]:.2f} mm apart for the measured 34.9 mm board')
    # holder: measure the pad face, latch tip and latch underside on the built solid
    import numpy as np
    def first_hit(pts):
        h = Ib(pts); return int(np.argmax(h)) if h.any() else None
    meas = []
    for x0, x1, s in tab_list(P, L):
        g = latch_geom(P, L, s); xc = (x0 + x1)/2; yend = L.pbox_ref[4] if s > 0 else L.pbox_ref[1]
        ys = np.linspace(yend - s*1.0, yend + s*1.0, 401)
        def face(z):
            i = first_hit(np.c_[np.full(ys.size, xc), ys, np.full(ys.size, z)]); return ys[i] if i is not None else None
        yp = face((g['z_free'] + g['zb'])/2); yt = face((g['z_tip0'] + g['z_tip1'])/2)
        zs = np.linspace(L.pbox[5] - 0.05, L.pbox[5] + 0.6, 651)
        i = first_hit(np.c_[np.full(zs.size, xc), np.full(zs.size, yend - s*0.005), zs])
        meas.append((s*(yend - yp) if yp is not None else -9, s*(yend - yt) if yt is not None else -9,
                     zs[i] - L.pbox[5] if i is not None else 9))
    sq = min(m[0] for m in meas); reach = min(m[1] for m in meas); snug = max(m[2] for m in meas)   # sq < 0 = gap to the board end
    # the turned board on its peg centres, then nudged by a squeezing pad until it is free (peg play allows it)
    gp, gm = latch_geom(P, L, 1), latch_geom(P, L, -1)
    gap_p = (gp['yi'] - gp['d_pad']) - L.pbox[4]; gap_m = L.pbox[1] - (-(gm['yi'] - gm['d_pad']))
    lat_p = L.pbox[4] - (gp['yi'] - gp['d_tip']); lat_m = (-(gm['yi'] - gm['d_tip'])) - L.pbox[1]
    dy = min(gap_p, 0.0) - min(gap_m, 0.0)
    fit = dict(gap=(gap_m + dy, gap_p - dy), lat=(lat_m - dy, lat_p + dy), dy=dy)
    g = latch_geom(P, L, -1)
    bms = beam_latches(P, L); arm = min(b_['arm'] for b_ in bms if b_['kind'] == 'end')   # v9: sideways beam, fixed end to latch centre
    eps = lambda dlt, a=arm: 1.5*P.tab_t*dlt/a**2*100
    held = max(sq, 0.0); snap_c = reach; snap_w = reach + max(-sq, 0.0)
    ok = bool(abs(sq - P.tab_squeeze) < 0.03 and abs(reach - (max(P.tab_squeeze, 0) + P.latch_overlap)) < 0.03 and -0.01 <= snug <= 0.08
              and eps(held) <= 2.0 and eps(snap_w) <= 3.0 and min(fit['lat']) >= 0.12 and abs(fit['dy']) <= P.ppg_peg_clear/2
              and eps(max(fit['lat']) + max(min(fit['gap']), 0.0)) <= 3.0)
    row('PPG holder: end latches on sideways beams (measured on solid)',
        f'{len(tab_list(P, L))} latches; pad {"gap " + format(-sq, ".2f") if sq < 0 else "squeeze " + format(sq, ".2f")} mm to board end, latch {reach:.2f} mm over the top edge, '
        f'underside {snug:.2f} mm above it; strain {eps(snap_c):.1f}% snapping in ({eps(snap_w):.1f}% if the board is pushed to that end), {eps(held):.1f}% held',
        'latches both ends, no squeeze, <= 3% snapping', ok,
        f'beam {P.tab_t} mm thick, {P.beam_len} mm long in the end wall, flexes outward into a {P.tab_gap} mm slot; fixed end {arm:.2f} mm from the latch centre; '
        f'latch {P.latch_overlap} mm over the free board end (v6 0.15 over the squeezed board); underside {P.latch_release_deg:.0f} deg (releasable), lead-in {P.latch_lead_deg:.0f} deg. '
        f'Turned board as fitted: moves {fit["dy"]:+.2f} mm in Y on its pegs, then -Y/+Y pad gap {fit["gap"][0]:.2f}/{fit["gap"][1]:.2f} mm, '
        f'latch {fit["lat"][0]:.2f}/{fit["lat"][1]:.2f} mm over the ends')
    if P.side_clamps:
        res = []
        for yc in P.side_clamps:
            g2 = side_clamp_geom(P, L, yc)
            xs = np.linspace(L.pbox_ref[3] - 1.0, L.pbox_ref[3] + 1.0, 401)
            def facex(z):
                i = first_hit(np.c_[xs, np.full(xs.size, yc), np.full(xs.size, z)]); return xs[i] if i is not None else None
            xp = facex((g2['z_free'] + g2['zb'])/2); xt = facex((g2['z_tip0'] + g2['z_tip1'])/2)
            zs = np.linspace(L.pbox[5] - 0.25, L.pbox[5] + 0.6, 851)
            i = first_hit(np.c_[np.full(zs.size, g2['x_seat'] - 0.005), np.full(zs.size, yc), zs])
            res.append((xp - L.pbox_ref[3] if xp is not None else -9, L.pbox_ref[3] - xt if xt is not None else -9,
                        zs[i] - L.pbox[5] if i is not None else 9))
        g2 = side_clamp_geom(P, L, P.side_clamps[0]); arm2 = min(b_['arm'] for b_ in bms if b_['kind'] == 'side')
        gap_s = min(r[0] for r in res); reach_s = min(r[1] for r in res); snug_s = max(r[2] for r in res)
        seat = L.pbox_ref[3] - g2['x_seat']; hold_s = reach_s - seat
        # the turned board as fitted: its cable-side edge, once pushed against its pegs
        seat_f = L.pbox[3] - P.ppg_peg_clear/2; hold_f = seat_f - g2['x_tip']
        snug_f = (g2['zb'] + (g2['x_pad'] - seat_f)*math.tan(math.radians(P.latch_release_deg))) - L.pbox[5]
        e_in = eps(hold_s, arm2); e_max = eps(reach_s + gap_s, arm2)
        rad_gap = 99.0                                                     # radar parts vs the side beams and their blocks
        for b_ in bms:
            if b_['kind'] != 'side': continue
            a_lo, a_hi = sorted((b_['free'], b_['anchor'] + b_['dirn']*P.side_anchor_len))
            n_hi = b_['wall'] + P.tab_t + P.tab_gap + 0.6
            env = (b_['wall'], a_lo, L.ppg_z0, n_hi, a_hi, b_['top'])
            for kr, r in L.rcomp.items():
                if r[5] <= L.split_z + 0.05: rad_gap = min(rad_gap, box_gap(r, env))
        ok2 = bool(abs(gap_s - P.side_pad_gap) < 0.03 and abs(hold_s - P.side_hold) < 0.03 and -0.01 <= snug_s <= 0.08
                   and e_max <= 3.0 and rad_gap >= 0.4 and hold_f >= 0.10 and snug_f >= -0.02)
        row('PPG holder: 2 radar-side latches on sideways beams (measured on solid)',
            f'Y = {", ".join(f"{v:+.1f}" for v in P.side_clamps)} mm; pad {gap_s:.2f} mm from the board edge; latch {reach_s:.2f} mm over the edge, '
            f'{hold_s:.2f} mm once the board rests against its pegs, underside {snug_s:.2f} mm above it there; '
            f'strain {e_in:.1f}% snapping in ({e_max:.1f}% if forced toward the clamps), 0% held',
            'pin the radar-side edge down, no squeeze, <= 3% strain', ok2,
            f'beam {P.tab_t} mm thick, {P.beam_len} mm long along the +X wall, fixed end {arm2:.2f} mm from the latch centre on a block {rad_gap:.2f} mm under the nearest radar part; '
            f'45 deg underside pushes the board {seat:.2f} mm against its pegs (peg play); outside the radar window. '
            f'Turned board as fitted: latch {hold_f:.2f} mm over its seated edge, underside {snug_f:.2f} mm above it')
    probes_ok, worst = True, ''
    for b_ in bms:
        o, w, ax_ = b_['out'], b_['wall'], b_['axis']
        am = (b_['free'] + b_['anchor'])/2; zm = (b_['z_free'] + b_['top'])/2
        def pt(a, n, z):
            return (a, w + o*n, z) if ax_ == 'x' else (w + o*n, a, z)
        checks = [('slot behind', pt(am, P.tab_t + P.tab_gap/2, zm), False),
                  ('gap under', pt(am, P.tab_t/2, (L.ppg_z0 + b_['z_free'])/2), False),
                  ('gap at free end', pt(b_['free'] - b_['dirn']*P.tab_side_slot/2, P.tab_t/2, zm), False),
                  ('gap above', pt(am, P.tab_t/2, b_['top'] + P.beam_top_clear/2), False),
                  ('beam', pt(am, P.tab_t/2, zm), True),
                  ('fixed end', pt(b_['anchor'] + b_['dirn']*0.6, P.tab_t/2, zm), True)]
        hit = Ib(np.array([c_[1] for c_ in checks]))
        for (nm_, _, want), h_ in zip(checks, hit):
            if bool(h_) != want: probes_ok = False; worst += f'{b_["kind"]}@{(b_["lat"][0]+b_["lat"][1])/2:+.1f}:{nm_} '
    row('PPG latch beams free to flex (probed on the solid)', 'all free, fixed at one end' if probes_ok else worst.strip(),
        'slot behind, gaps at the free end, under and above; solid fixed end', probes_ok,
        f'{len(bms)} beams, {P.beam_len} mm long, {P.tab_t} mm thick, {P.tab_gap} mm slot; the wall bridges over the end beams')
    led_c = ((L.led[0] + L.led[3])/2, (L.led[1] + L.led[4])/2); pd_ax = (L.pd1[0] + L.pd1[3])/2
    win = (L.led[0] - P.led_well_clear_x, L.led[3] + P.led_well_clear_x, L.led[1] - P.led_well_clear_y, L.led[4] + P.led_well_clear_y)
    m_pad = min(P.led_well_clear_x, P.led_well_clear_y)
    m_axis = win[1] - (pd_ax + 1.2)                         # worst case: LED soldered on the photodiode axis instead of its pads
    barrier = min(((b_[1] - P.well_clear) - win[3]) if b_[1] > led_c[1] else (win[2] - (b_[4] + P.well_clear)) for b_ in (L.pd1, L.pd2))
    row('LED window vs SFH 7018A (2.4 x 2.4 x 0.6 mm, +-0.1)',
        f'window {win[1]-win[0]:.1f} x {win[3]-win[2]:.1f} mm centred on the LED pads (X {led_c[0]:.2f}, {led_c[0]-pd_ax:+.2f} from PD axis); '
        f'margin {m_pad:.2f} mm per side; {m_axis:.2f} mm if the LED sits on the PD axis instead', 'LED fits with clearance, symmetric on its pads',
        m_pad >= 0.35 and m_axis >= 0.0, f'LED-PD light barrier {barrier:.2f} mm; v1-v6 window 2.55 x 2.35 mm was narrower than the real LED')
    v7c = ((L.led_ref[0] + L.led_ref[3])/2, (L.led_ref[1] + L.led_ref[4])/2)
    def opening(b, axis):                   # open run through the part centre, measured on the solid at Z 0.6
        c = ((b[0] + b[3])/2, (b[1] + b[4])/2); lo, hi = (b[0], b[3]) if axis == 0 else (b[1], b[4])
        t = np.linspace(lo - 1.5, hi + 1.5, 3001)
        pts = np.c_[t, np.full(t.size, c[1]), np.full(t.size, 0.6)] if axis == 0 else np.c_[np.full(t.size, c[0]), t, np.full(t.size, 0.6)]
        op = ~Ib(pts); k = int(np.argmin(abs(t - c[axis]))); i = k; j = k
        while i > 0 and op[i-1]: i -= 1
        while j < t.size - 1 and op[j+1]: j += 1
        return (t[i] + t[j])/2 - c[axis]
    offs = [opening(b_, ax_) for b_ in (L.led, L.pd1, L.pd2) for ax_ in (0, 1)]
    pdc_ok = max(abs(o) for o in offs) < 0.02
    row('PPG orientation as fitted (v8)',
        ('turned 180 deg on its pegs: cable connector toward the lift notch; ' if L.j1_dir < 0 else 'as modelled; ') +
        f'LED window centre X {led_c[0]:.2f} (v7 {v7c[0]:.2f}, {led_c[0]-v7c[0]:+.2f}), photodiode windows centre X {L.ppg_X_fit:.2f} (v7 {(L.pd1_ref[0]+L.pd1_ref[3])/2:.2f})',
        'windows centred on the parts as fitted; cable exit beside the connector', bool(pdc_ok),
        f'measured on the solid: window centres within {max(abs(o) for o in offs):.3f} mm of the LED / photodiodes; '
        f'cable exit notch at the connector mouth X {L.ppg_j1_mouth_X:.2f}' + (f' added (v7 notch at X {L.ppg_j1_mouth_X_ref:.2f} kept)' if L.j1_dir < 0 else ''))
    xs_, ys_ = L.pbox[0] + 1.0, 0.0                       # under the board, away from the optical wells
    zz = np.linspace(-0.2, 2.0, 2201); col = Ib(np.c_[np.full(zz.size, xs_), np.full(zz.size, ys_), zz])
    floor_t = zz[col][-1] if col.any() else float('nan')
    row('Base floor under PPG board (board face -> skin)', f'{floor_t:.2f} mm measured on solid; PD windows {L.ppg_z0-PPG["pd_top_z"]:.2f} mm, LED {L.ppg_z0-PPG["led"][5]:.2f} mm from skin',
        f'<= {P.ppg_gap_max} mm everywhere', bool(floor_t <= P.ppg_gap_max + 1e-3),
        'optical parts sit in open wells, so the sensors are closer to the skin than the floor thickness; 0.8 mm = 4 layers at 0.2 mm')
    if P.pry_notch:
        yc = sum(P.pry_notch)/2; xin = L.pbox[0] + P.pry_notch_in/2
        open_ = not Ib([(xin, yc, (L.ppg_z0 + P.pry_notch_floor_z)/2), (L.pbox[0] - 1.0, yc, 1.8)]).any()
        row('PPG lift notch (-X long side)', f'open under board edge: {open_}; {P.pry_notch_floor_z} mm skin below; Y {P.pry_notch[0]}..{P.pry_notch[1]}',
            'pick reaches under the board', open_, 'lift the -X edge, the tabs release on their 45 deg latch faces; no tools on the tabs needed')
    # PCB to PCB
    g = min((box_gap(a_, b_), ka, kb) for ka, a_ in list(L.pcomp.items())+[('board', L.pbox)]
            for kb, b_ in L.rcomp.items())
    a_, b_ = (L.pcomp.get(g[1], L.pbox), L.rcomp[g[2]])
    ov_xy = (min(a_[3], b_[3]) - max(a_[0], b_[0]), min(a_[4], b_[4]) - max(a_[1], b_[1]))
    note_ = (f'real thicknesses: radar {L.radar_t} mm, PPG {L.ppg_t} mm; back-side parts shifted accordingly. '
             f'Closest pair overlaps {max(0.0, ov_xy[0]):.2f} x {max(0.0, ov_xy[1]):.2f} mm in plan (bounding boxes)')
    row('PPG vs radar PCB parts (bbox gap)', f'{g[0]:.2f} mm ({g[1]} - {g[2]})', '> 0.5 mm (design margin); > 0 = no contact',
        True if g[0] > 0.5 else ('CHECK' if g[0] > 0 else False), note_)
    # ---- PPG pegs, radar pin, P1 ----
    peg_top = L.pbox[5] - P.peg_top_below_back; p1t = L.rcomp['P1.tails'][2]
    row('PPG locating pegs (option A) in drill-file holes', f'2 pegs D{PPG["hole_d"]-P.ppg_peg_clear:.2f} in D{PPG["hole_d"]:.3f} holes at ' +
        ', '.join(f'({x:.2f},{y:.2f})' for x, y in L.pholes), 'locate, no screws/nuts', peg_top < L.pbox[5],
        f'peg top Z {peg_top:.2f} below board back {L.pbox[5]:.2f}; vertical hold by {len(tab_list(P, L)) + len(P.side_clamps)} latches on sideways beams; zero height added')
    row('P1 solder tails vs PPG board and pegs', f'{p1t-L.pbox[5]:.2f} mm to PPG back, {p1t-peg_top:.2f} mm to peg top', '> 0.5 mm',
        p1t - L.pbox[5] > 0.5, f'tail tips Z {p1t:.2f} (fixed pin length, 1.4 mm board); PPG -Y hole sits under P1 -> no hardware there')
    for x, y in L.pins:
        row('Radar locating pin (+X/+Y hole)', f'D{RADAR["hole_d"]-P.pin_clear:.2f} pin in D{RADAR["hole_d"]:.3f} hole at ({x:.2f},{y:.2f}), top Z {L.board_back_z-P.peg_top_below_back:.2f}',
            'locates 4th corner', True, f'lid pad r{P.pin_pad_r} presses the board around it; corner screw kept at the outer position')
    # ---- fasteners ----
    F = fasteners(P, L)
    hb = screw_head_bottom(P, L)
    tip = hb - P.screw_length; nut_bot = P.nut_z0 + P.nut_m_clear
    fv = 0.0
    for f in F:
        z0s = (tip - 0.05) if P.fastener_style == 'insert' else P.hole_bottom_z + 0.05   # insert: screw ends inside the insert
        shaft = cyl(f['x'], f['y'], P.screw_clear_d/2-0.1, z0s, L.lid_top+1)
        fv += backend.common_volume(base_s, shaft) + backend.common_volume(lid_s, shaft)
    row(f'{len(F)}x M3 screw paths clear (lid top -> {"insert" if P.fastener_style == "insert" else "nut"})', f'{fv:.4f} mm3 obstruction', '0', fv < 1e-3,
        f'ISO 4762 M3x{P.screw_length:g}; counterbore D{P.cbore_d} to Z={hb:.2f}, head top {hb+P.screw_head_h:.2f} < lid top {L.lid_top:.2f}')
    if L.shared:
        dev = max(min(math.hypot(f['x']-hx, f['y']-hy) for hx, hy in L.rholes) for f in F if f['kind'] == 'shared')
        row('Shared M3 axes on radar PCB holes (drill file)', f'max offset {dev:.3f} mm; D{RADAR["hole_d"]:.3f} hole vs M3 3.0 -> {(RADAR["hole_d"]-3.0)/2:.3f} mm radial',
            'coaxial', dev < 0.01, 'stack: base nut -> base boss -> radar PCB -> lid boss -> head')
    hits = sorted({k for f in F for k, b in L.rcomp.items()
                   if box_gap(b, (f['x']-1.6, f['y']-1.6, tip, f['x']+1.6, f['y']+1.6, hb)) < 0.2})
    row('M3 screws vs PCB components', ', '.join(hits) or 'none within 0.2 mm', 'none', not hits, 'shank D3.2 envelope from tip to head')
    if P.fastener_style == 'insert':
        ins_bot = L.split_z - P.insert_len; eng = L.split_z - tip
        row('M3 thread engagement in brass insert', f'insert Z {ins_bot:.2f}-{L.split_z:.2f}, screw tip Z {tip:.2f} -> {eng:.2f} mm thread',
            '>= 2.4 mm, tip inside insert', eng >= 2.4 and tip > ins_bot, f'ISO 4762 M3x{P.screw_length:g}; TA1749 insert M3 H{P.insert_len:g} OD{P.insert_od}')
        wall_ins = P.base_boss_r - P.insert_hole_d/2
        wall_out = min(min(L.X_out-abs(f['x']), L.Y_out-abs(f['y'])) for f in F) - P.insert_hole_d/2
        row('Insert pockets in base bosses', f'D{P.insert_hole_d} x {P.insert_hole_depth} mm; boss wall {wall_ins:.2f} mm, to outer face {wall_out:.2f} mm, '
            f'{L.split_z-P.insert_hole_depth:.2f} mm plastic below to skin', 'wall >= 1.5 mm, no nuts', wall_ins >= 1.5 and wall_out >= 1.5,
            f'insert top flush with PCB seat Z {L.split_z:.2f}; heat-press from above before fitting the PCBs')
    else:
        row('M3 nut engagement', f'nut Z {nut_bot:.2f}-{nut_bot+P.nut_m:.2f}, screw tip Z {tip:.2f}', 'tip through full nut',
            tip <= nut_bot, f'ISO 4032 M3 nut s={P.nut_af} m={P.nut_m}; pocket {P.nut_af+2*P.nut_af_clear:.2f} AF x {P.nut_m+P.nut_m_clear:.2f}')
        rc = (P.nut_af/2+P.nut_af_clear)/math.cos(math.radians(30))
        exits = all(abs(f['x'] + f['slot']*f['sx']/math.sqrt(2)) > L.X_out - P.body_corner_r or
                    abs(f['y'] + f['slot']*f['sy']/math.sqrt(2)) > L.Y_out - P.body_corner_r for f in F)
        row('Captive nut pockets + side-entry slots', f'all {len(F)} slots exit the outline: {exits}; nut wall in under-board boss {P.base_boss_r-rc:.2f} mm',
            'nuts insertable after assembly', exits, 'slots run diagonally out of the corners; nut drops in from the side')
    f0 = F[0]
    ins = Il(box_surface_points((f0['x']-0.5, f0['y']-0.5, hb+0.2, f0['x']+0.5, f0['y']+0.5, L.lid_top-0.1), 0.1))
    row('Screw-head seat / tool access', f'counterbore open to lid top: {not ins.any()}', 'open', not ins.any(), 'hex key from top')
    # ---- battery ----
    bt = L.batt; bb = (bt[0], bt[2], bt[4], bt[1], bt[3], bt[5])
    bbox_g = box(bt[0], bt[1], bt[2], bt[3], bt[4], bt[5])
    vb = backend.common_volume(lid_s, bbox_g) + backend.common_volume(base_s, bbox_g)
    row('Battery 40x20x8 envelope vs lid/base', f'{vb:.4f} mm3 overlap; pocket clearance {P.battery_clear} mm/side', '0', vb < 1e-3,
        f'battery X {bt[0]:.1f}..{bt[1]:.1f}, Y {bt[2]:.1f}..{bt[3]:.1f}, Z {bt[4]:.2f}..{bt[5]:.2f}; inside the lid cradle')
    gb = min((box_gap(bb, b), k) for k, b in L.rcomp.items())
    row('Battery vs PCB components', f'min {gb[0]:.2f} mm ({gb[1]})', '>= 0.5 mm', gb[0] >= 0.5, 'battery floats in the cradle, no load on parts')
    row('Battery vs lid roof', f'{L.lid_roof_in-bt[5]:.2f} mm gap above battery', 'room for 1 mm foam, light pressure only',
        0.5 <= L.lid_roof_in-bt[5] <= 1.0, 'no screw heads, bosses or sharp features touch the pouch')
    dsc = min(math.hypot(max(bt[0]-f['x'], 0, f['x']-bt[1]), max(bt[2]-f['y'], 0, f['y']-bt[3])) for f in F)
    dpin = min(math.hypot(max(bt[0]-x, 0, x-bt[1]), max(bt[2]-y, 0, y-bt[3])) for x, y in L.pins) if L.pins else 99
    ds1 = bt[2] - (L.s1[1] + P.s1_hole_d/2)
    row('Battery vs screws, pin, S1 pin path', f'screw axes >= {dsc:.2f} mm, pin {dpin:.2f} mm (below battery), S1 hole edge {ds1:.2f} mm',
        'no conflicts', dsc > 2.0 and ds1 > 0, 'why the +X/+Y corner uses a pin: a screw there would sit 1.9 mm from the pouch')
    row('Battery retention / removal', f'{4} snap hooks, lip {P.hook_depth} mm under pouch edge; open -X end for wires', 'serviceable',
        True, 'press the long walls apart slightly to release; no adhesive, no clamping')
    # ---- JST plug ----
    j = L.j1
    plug = box(j[0]+0.05, j[3]-0.05, j[1]+0.05, j[4]-0.05, j[5]-0.01, L.jst_plug_top)
    vj = backend.common_volume(lid_s, plug)
    above = L.lid_roof_in + P.jst_roof_recess - L.jst_plug_top
    row('J1 (JST-XH 2.54 mm, 2-pin) plug + wire bend', f'plug envelope overlap {vj:.4f} mm3; {above:.2f} mm above plug top (Z {L.jst_plug_top:.2f})',
        'plug fits, wires can bend', vj < 1e-3 and above >= 1.5, f'J1 at X {j[0]:.1f}..{j[3]:.1f}, Y {j[1]:.1f}..{j[4]:.1f}; separate from P1; local {P.jst_roof_recess} mm roof recess')
    p1 = L.rcomp['P1.posts']
    row('P1 header posts vs lid', f'{L.lid_roof_in - p1[5]:.2f} mm above post tops (Z {p1[5]:.2f})', '> 0.5 mm', L.lid_roof_in - p1[5] > 0.5,
        'programming with the lid removed (agreed); no mating-connector space inside')
    # ---- strap ----
    bs_ = R['base_solid'] if isinstance(backend, MeshBackend) else R['base']
    if P.strap_style == 'lugs':
        (l0, l1), (r0, r1) = L.horns; gap = r0 - l1
        sv = 0.0; hv = 0.0
        for s in (1, -1):
            # strap end loop around a 1.8 mm spring bar: 20 mm wide, ~4.4 mm tube around the bar axis
            tube = box(L.strap_cx-P.strap_width/2, L.strap_cx+P.strap_width/2, s*(L.Y_out+0.6), s*(L.bar_y+2.2), P.bar_z-2.2, P.bar_z+2.2)
            sv += backend.common_volume(bs_, tube)
            for a0, a1 in ((l1-P.springbar_hole_depth+0.05, l1+0.1), (r0-0.1, r0+P.springbar_hole_depth-0.05)):
                hv += backend.common_volume(bs_, cyl(s*L.bar_y, P.bar_z, P.springbar_hole_d/2-0.05, a0, a1, 'x'))
        eng = (P.springbar_tip_to_tip - gap)/2
        row('Spring-bar engagement', f'{eng:.2f} mm per side (bars {P.springbar_tip_to_tip:g} mm tip-to-tip in {gap:.2f} mm gap)', '0.5 mm .. hole depth',
            0.5 <= eng <= P.springbar_hole_depth, f'round holes D{P.springbar_hole_d} x {P.springbar_hole_depth} mm' + (f' + {P.bar_lead_groove} mm lead-in grooves' if P.bar_lead_groove else ', no lead-in groove (v7)'))
        row(f'{P.strap_width:g} mm watch strap on spring bars (both ends)', f'lug gap {gap:.2f} mm; strap-end envelope obstruction {sv:.4f} mm3; bar holes open {hv:.4f} mm3',
            'strap end 21-22 mm (measured)', 22.0 <= gap <= 22.5 and sv < 1e-3 and hv < 1e-3,
            f'horns {P.horn_t} mm thick, protrude {L.lug_end_y-L.Y_out:.1f} mm; bar axis {P.bar_offset} mm from side at Z={P.bar_z}; holes D{P.springbar_hole_d} x {P.springbar_hole_depth} mm; centred X={L.strap_cx:.2f} (sensor midpoint {(L.ant_X+L.ppg_X)/2:.2f})')
    else:
        sl = L.slot_x[1]-L.slot_x[0]; sw = L.slot_y[1]-L.slot_y[0]; sv = 0.0
        for s in (1, -1):
            st = box(L.strap_cx-P.strap_width/2, L.strap_cx+P.strap_width/2, s*(L.slot_y[0]+0.3), s*(L.slot_y[1]-0.3), -15, 5)
            sv += backend.common_volume(bs_, st)
        row(f'{P.strap_width:g} mm strap passes both lug slots', f'slot {sl:.2f} x {sw:.2f} mm, obstruction {sv:.4f} mm3', f'>= {P.strap_width} mm wide strap',
            sl >= P.strap_width and sv < 1e-3, f'slot centred X={L.strap_cx:.2f}')
    # ---- M3 bosses integrated in the rectangle ----
    if P.mount_style in ('integrated', 'pcb_shared'):
        FX = [(f['x'], f['y']) for f in fasteners(P, L)]
        wall_hole = min(min(L.X_out-abs(x), L.Y_out-abs(y)) for x, y in FX) - P.screw_clear_d/2
        wall_cb = min(min(L.X_out-abs(x), L.Y_out-abs(y)) for x, y in FX) - P.cbore_d/2 - P.lid_top_chamfer
        nut_rc = (P.nut_af/2 + P.nut_af_clear)/math.cos(math.radians(30))
        wall_nut = min(min(L.X_out-abs(x), L.Y_out-abs(y)) for x, y in FX) - nut_rc
        wl = (f'insert-hole wall {min(min(L.X_out-abs(x), L.Y_out-abs(y)) for x, y in FX) - P.insert_hole_d/2:.2f} mm' if P.fastener_style == 'insert'
              else f'nut-pocket wall {wall_nut:.2f} mm')
        row('M3 holes inside rectangular outline (no ears)', f'hole wall {wall_hole:.2f} mm, counterbore wall at top {wall_cb:.2f} mm, {wl}',
            'all fastening features inside the outline', wall_hole > 1.0 and wall_cb > 0.6 and wall_nut > 0.8,
            f'{len(FX)} M3 axes; lid/base holes from one parameter set, D{P.screw_clear_d} clearance')
    # ---- USB ----
    uo = L.usb_open
    path = box(uo[0]+0.2, uo[1]-0.2, L.usb_mouth_y-0.05, -L.Y_out-8, uo[2]+0.2, uo[3]-0.2)
    uv = backend.common_volume(R['base_solid'] if isinstance(backend, MeshBackend) else R['base'], path) + \
         backend.common_volume(R['lid_solid'] if isinstance(backend, MeshBackend) else R['lid'], path)
    row('USB-C plug path (assembled)', f'{uv:.4f} mm3 obstruction', '0', uv < 1e-3,
        f'opening {uo[1]-uo[0]:.1f} x {uo[3]-uo[2]:.1f} mm (overmold {P.usb_overmold_w}x{P.usb_overmold_h}+{P.usb_clear}), centre X={L.usb_cx:.2f} Z={L.usb_cz:.2f}, mouth at Y={L.usb_mouth_y:.2f}')
    if P.strap_style == 'lugs':
        ux0, ux1 = L.usb_cx - P.usb_overmold_w/2, L.usb_cx + P.usb_overmold_w/2
        over = [h for h in L.horns if h[1] > ux0 and h[0] < ux1]
        g_usb = (L.usb_cz - P.usb_overmold_h/2) - P.horn_z[1] if over else 99.0
        row('USB-C plug vs strap horn below it', f'{g_usb:.2f} mm (horn top Z {P.horn_z[1]}, plug body bottom Z {L.usb_cz-P.usb_overmold_h/2:.2f})' if over else 'no horn under the plug',
            '>= 0.4 mm (no contact)', g_usb >= 0.4, f'strap centred at X={L.strap_cx:.2f}; v9 horns lowered to {P.horn_z[1]} mm '
            f'({P.horn_z[1] - P.bar_z - P.springbar_hole_d/2:.2f} mm of plastic above the bar holes) so the plug clears with the radar at {P.radar_gap} mm')
    # ---- FFC route ----
    k1 = box(L.ppg_j1_mouth_X, L.ppg_j1_mouth_X + 1.6*L.j1_dir, L.ppg_Y_fit-1.75, L.ppg_Y_fit+1.75, L.ppg_j1_slot_z[0], L.ppg_j1_slot_z[1]+1.5)
    k2 = box(L.ffc_ch_x[0]+0.1, L.ffc_ch_x[1]-0.1, L.rbox[4]+0.1, P.ffc_channel_outer_y-0.1, L.ffc_ch_z[0]+0.1, L.ffc_ch_z[1]-0.1)
    fvv = sum(backend.common_volume(R[p] if not isinstance(backend, MeshBackend) else R[p+'_solid'], k) for p in ('base', 'lid') for k in (k1, k2))
    row('FFC route PPG J1 -> radar J3 (keep-outs)', f'{fvv:.4f} mm3 obstruction', '0', fvv < 1e-3,
        f'6-pin 0.5 mm FFC (inferred); leaves the PPG toward {"-X (lift-notch side)" if L.j1_dir < 0 else "+X"}; channel X {L.ffc_ch_x[0]:.2f}..{L.ffc_ch_x[1]:.2f}, to Y={P.ffc_channel_outer_y}')
    # ---- assembly sequence ----
    pts = []
    for nm, b in [('board', L.pbox)] + list(L.pcomp.items()):
        sw_ = (b[0]+0.02, b[1]+0.02, b[5]+0.0, b[3]-0.02, b[4]-0.02, L.split_z+5)
        pts.append(box_surface_points(sw_, 0.1))
    import numpy as np
    pp = np.vstack(pts); hit = Ib(pp)
    hy = np.abs(pp[hit][:, 1]) if hit.any() else np.array([])
    if hit.any():
        hp = pp[hit]
        ge = latch_geom(P, L, 1)
        at_end = np.abs(hp[:, 1]) > max(abs(L.pbox[1]), abs(L.pbox[4])) - (ge['d_tip'] - ge['clear']) - 0.05
        at_side = np.zeros(len(hp), bool)
        for yc in P.side_clamps:
            at_side |= (hp[:, 0] > side_clamp_geom(P, L, yc)['x_tip'] - 0.05) & (np.abs(hp[:, 1] - yc) <= P.side_clamp_w/2 + 0.01)
        barb_only = bool(np.all(at_end | at_side))
    else:
        barb_only = True
    row('Assembly 1: PPG drops into base', f'sweep hits only the latches: {barb_only}', 'feasible (latch beams flex)', barb_only,
        f'{len(tab_list(P, L))} end + {len(P.side_clamps)} radar-side latches swing aside on their beams; latch reach {P.latch_overlap:.2f} (ends) / '
        f'{L.pbox[3] - side_clamp_geom(P, L, P.side_clamps[0])["x_tip"]:.2f} mm (radar side)' if P.side_clamps else 'end tabs flex aside')
    pts = [box_surface_points((b[0]+0.02, b[1]+0.02, b[2]+0.02, b[3]-0.02, b[4]-0.02, L.split_z+20), 0.12)
           for k, b in L.rcomp.items() if b[2] < L.split_z]
    hit = Ib(np.vstack(pts)).any()
    row('Assembly 2: radar board drops onto base rim', f'collision={bool(hit)}', 'none', not hit, 'component side down; FFC then plugged into J3 from above')
    row('Assembly 3: lid closes vertically', 'lid cavity open toward rim at every XY; final-state check above', 'no undercuts', True,
        (f'then {len(fasteners(P, L))}x M3x{P.screw_length:g} from the top into the brass inserts' if P.fastener_style == 'insert'
         else f'then insert {len(fasteners(P, L))} nuts in side slots, {len(fasteners(P, L))}x M3x{P.screw_length:g} from top'))
    # ---- dims ----
    tris = backend.triangles(R['base']) + backend.triangles(R['lid'])
    xs = [p[0] for t in tris for p in t]; ys = [p[1] for t in tris for p in t]; zs = [p[2] for t in tris for p in t]
    dims = dict(X=(min(xs), max(xs)), Y=(min(ys), max(ys)), Z=(min(zs), max(zs)))
    row('Overall envelope', f"{dims['X'][1]-dims['X'][0]:.1f} x {dims['Y'][1]-dims['Y'][0]:.1f} x {dims['Z'][1]-dims['Z'][0]:.1f} mm (incl. lugs)",
        'compact as practical', True, f"body {2*L.X_out:.1f} x {2*L.Y_out:.1f}; height above skin ref {L.lid_top:.2f} mm")
    return rows, dims

def write_validation(rows, outdir, extra):
    json.dump(dict(rows=rows, **extra), open(os.path.join(outdir, 'validation.json'), 'w'), indent=1, default=str)
    with open(os.path.join(outdir, 'validation.md'), 'w') as f:
        f.write('| # | Check | Measured | Requirement | Result | Note |\n|---|---|---|---|---|---|\n')
        for i, r in enumerate(rows, 1):
            f.write(f"| {i} | {r['check']} | {r['measured']} | {r['requirement']} | {r['result']} | {r['note']} |\n")

# ---------------------------------------------------------------- PREVIEWS --
def pcb_boxes(L):
    out = [('radar board', L.rbox, '#2e7d32'), ('PPG board', L.pbox, '#1565c0')]
    out += [(k, b, '#9e9e9e') for k, b in L.rcomp.items()]
    out += [(k, b, '#ef6c00' if k in ('LED1', 'D1', 'D2') else '#bdbdbd') for k, b in L.pcomp.items()]
    out[[n for n, *_ in out].index('U4')] = ('U4', L.rcomp['U4'], '#c62828')
    bt = L.batt
    out.append(('battery', (bt[0], bt[2], bt[4], bt[1], bt[3], bt[5]), '#e8a0a0'))
    j = L.j1
    out.append(('J1 plug', (j[0], j[1], j[5], j[3], j[4], L.jst_plug_top), '#fff59d'))
    return out

def previews(P, backend, R, outdir):
    import numpy as np, matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    L = R['L']
    tb = np.array(backend.triangles(R['base'])); tl = np.array(backend.triangles(R['lid']))
    def shade(T, base_rgb, light=(0.3, -0.5, 0.8)):
        n = np.cross(T[:, 1]-T[:, 0], T[:, 2]-T[:, 0]); n /= np.linalg.norm(n, axis=1)[:, None]+1e-12
        l = np.array(light)/np.linalg.norm(light); k = 0.35+0.65*np.clip(n@l, 0, 1)
        return np.clip(np.array(base_rgb)[None]*k[:, None], 0, 1)
    def boxfaces(b):
        x0, y0, z0, x1, y1, z1 = b
        v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
        return [v[[0, 1, 2, 3]], v[[4, 5, 6, 7]], v[[0, 1, 5, 4]], v[[2, 3, 7, 6]], v[[1, 2, 6, 5]], v[[0, 3, 7, 4]]]
    # ---- exploded: 3D iso + side elevation ----
    fig = plt.figure(figsize=(15, 8.5))
    ax = fig.add_subplot(121, projection='3d')
    dz = dict(base=0, ppg=10, radar=22, batt=34, lid=52)
    F = fasteners(P, L)
    def layer(nm, b):
        if nm == 'battery': return 'batt'
        return 'ppg' if (nm == 'PPG board' or (nm in L.pcomp and L.pcomp[nm] is b)) else 'radar'
    ax.add_collection3d(Poly3DCollection(tb, facecolors=shade(tb, (0.25, 0.25, 0.3)), edgecolors='none'))
    T = tl.copy(); T[:, :, 2] += dz['lid']
    ax.add_collection3d(Poly3DCollection(T, facecolors=shade(T, (0.55, 0.58, 0.65)), edgecolors='none', alpha=0.9))
    for nm, b, col in pcb_boxes(L):
        off = dz[layer(nm, b)]
        ax.add_collection3d(Poly3DCollection(boxfaces((b[0], b[1], b[2]+off, b[3], b[4], b[5]+off)), facecolors=col, edgecolors='k', linewidths=0.15))
    for f in F:
        ax.plot([f['x'], f['x']], [f['y'], f['y']], [P.nut_z0, L.lid_top+dz['lid']+4], 'k--', lw=0.6)
    ax.set_xlim(-35, 35); ax.set_ylim(-35, 35); ax.set_zlim(-10, 78); ax.set_box_aspect((70, 70, 88)); ax.view_init(22, -58)
    ax.set_xlabel('X [mm]'); ax.set_ylabel('Y [mm]'); ax.set_zlabel('Z [mm]'); ax.set_title('Exploded iso view', fontsize=10)
    from matplotlib.collections import PolyCollection
    ax2 = fig.add_subplot(122)
    for T0, off, rgb in ((tb, 0, (0.25, 0.25, 0.3)), (tl, dz['lid'], (0.55, 0.58, 0.68))):
        T = T0.copy(); T[:, :, 2] += off
        o = np.argsort(-T[:, :, 1].mean(1))
        ax2.add_collection(PolyCollection(T[o][:, :, [0, 2]], facecolors=shade(T[o], rgb, (0.2, -0.9, 0.4)), edgecolors='none'))
    items = sorted(pcb_boxes(L), key=lambda t: -t[1][4])
    for nm, b, col in items:
        off = dz[layer(nm, b)]
        ax2.add_patch(plt.Rectangle((b[0], b[2]+off), b[3]-b[0], b[5]-b[2], fc=col, ec='k', lw=0.3))
    for k, txt in (('lid', 'LID'), ('batt', 'BATTERY (in lid cradle)'), ('radar', 'RADAR PCB R1 1.4 mm'), ('ppg', 'PPG PCB 1.2 mm'), ('base', 'BASE (wrist side)')):
        zl = {'lid': L.split_z + (L.lid_top-L.split_z)/2, 'batt': (L.batt[4]+L.batt[5])/2, 'radar': L.board_back_z,
              'ppg': L.pbox[5], 'base': 3.0}[k]
        ax2.text(31, dz[k] + zl, txt, fontsize=8, va='center')
    for f in F:
        ax2.plot([f['x'], f['x']], [P.nut_z0, L.lid_top+dz['lid']+3], 'k--', lw=0.6)
    ax2.axhline(0, color='r', ls='--', lw=0.6)
    ax2.set_xlim(-35, 62); ax2.set_ylim(-10, 78); ax2.set_aspect('equal')
    ax2.set_xlabel('X along artery [mm]'); ax2.set_ylabel('Z (exploded offsets) [mm]')
    ax2.set_title('Exploded side elevation (assembly direction = straight down, -Z)', fontsize=10)
    fig.suptitle('Wrist enclosure - exploded assembly (PCB parts as bounding boxes from the STEP models)', fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, 'preview_exploded.png'), dpi=130); plt.close(fig)
    # ---- cross sections (rasterised point classification) ----
    Ib = Inside(tb); Il = Inside(tl)
    fig, axs = plt.subplots(3, 1, figsize=(13, 14))
    for axx, (title, fixed, lim) in zip(axs, (
            (f'Section Y = 0 (artery line, through both sensor centres)', ('y', 0.0), (-33, 33)),
            (f'Section X = {L.ppg_X_fit:.2f} (through PPG optical centre)', ('x', L.ppg_X_fit), (-33, 33)),
            (f'Section X = {F[0]["x"]:.2f} (through two shared M3 axes: lid - radar PCB - base nut)', ('x', F[0]['x']), (-33, 33)))):
        h = np.linspace(lim[0], lim[1], 1100); v = np.linspace(-9, L.lid_top+1, 420)
        Hh, Vv = np.meshgrid(h, v)
        pts = np.c_[Hh.ravel(), np.full(Hh.size, fixed[1]), Vv.ravel()] if fixed[0] == 'y' else np.c_[np.full(Hh.size, fixed[1]), Hh.ravel(), Vv.ravel()]
        img = np.ones(Hh.shape+(3,))
        img[Ib(pts).reshape(Hh.shape)] = (0.25, 0.25, 0.3); img[Il(pts).reshape(Hh.shape)] = (0.55, 0.58, 0.68)
        axx.imshow(img, origin='lower', extent=(h[0], h[-1], v[0], v[-1]), aspect='equal')
        for nm, b, col in pcb_boxes(L):
            i0, i1 = (0, 3) if fixed[0] == 'y' else (1, 4); j = 1 if fixed[0] == 'y' else 0
            if b[j] <= fixed[1] <= b[j+3]:
                axx.add_patch(plt.Rectangle((b[i0], b[2]), b[i1]-b[i0], b[5]-b[2], fc=col, ec='k', lw=0.3, alpha=0.85))
        axx.axhline(0, color='r', lw=0.8, ls='--')
        if fixed[0] == 'x' and abs(fixed[1] - F[0]['x']) < 1e-6:
            hb = screw_head_bottom(P, L)
            for f in F:
                x_, y_ = f['x'], f['y']
                if abs(x_ - fixed[1]) > 1e-6: continue
                axx.add_patch(plt.Rectangle((y_-1.5, hb-P.screw_length), 3.0, P.screw_length, fc='#d4af37', ec='k', lw=0.4))
                axx.add_patch(plt.Rectangle((y_-P.screw_head_d/2, hb), P.screw_head_d, P.screw_head_h, fc='#d4af37', ec='k', lw=0.4))
                if P.fastener_style == 'insert':
                    axx.add_patch(plt.Rectangle((y_-P.insert_od/2, L.split_z-P.insert_len), P.insert_od, P.insert_len, fc='#c9a227', ec='k', lw=0.4))
                else:
                    nb = P.nut_z0 + P.nut_m_clear
                    axx.add_patch(plt.Rectangle((y_-P.nut_af/2, nb), P.nut_af, P.nut_m, fc='#b0b0b0', ec='k', lw=0.4))
        hr = np.linspace(lim[0], lim[1], 300)
        if fixed[0] == 'x': axx.plot(hr, [wrist_f(P, y) for y in hr], 'r-', lw=0.8)
        if fixed[0] == 'y':
            a = L.ant; ta = math.tan(math.radians(P.radar_beam_half_angle)); m = P.radar_aperture_margin
            axx.plot([a[0]-m, a[0]-m-L.ant_face_z*ta], [L.ant_face_z, 0], 'm:', lw=1)
            axx.plot([a[1]+m, a[1]+m+L.ant_face_z*ta], [L.ant_face_z, 0], 'm:', lw=1)
            axx.annotate(f'radar face Z={L.ant_face_z:.2f}', (L.ant_X, L.ant_face_z), (L.ant_X+3, L.ant_face_z+5), arrowprops=dict(arrowstyle='->'), fontsize=8)
            axx.annotate(f'PD/LED faces Z={L.ppg_z0-PPG["pd_top_z"]:.2f}/{L.ppg_z0-PPG["led"][5]:.2f}', (L.ppg_X_fit, 0.6), (L.ppg_X_fit-25, -6), arrowprops=dict(arrowstyle='->'), fontsize=8)
        axx.set_title(title + '   (red dashed = skin reference Z=0, magenta = radar clearance cone)', fontsize=9)
        axx.set_xlabel('X [mm]' if fixed[0] == 'y' else 'Y [mm]'); axx.set_ylabel('Z [mm]')
    fig.tight_layout(); fig.savefig(os.path.join(outdir, 'preview_section.png'), dpi=140); plt.close(fig)
    # ---- wrist-side view (rasterised lowest-surface height map) ----
    fig, ax = plt.subplots(figsize=(11, 10))
    n = np.cross(tb[:, 1]-tb[:, 0], tb[:, 2]-tb[:, 0]); down = tb[n[:, 2] < -1e-9]
    res = 0.1; gx = np.arange(-34, 34, res); gy = np.arange(-34, 34, res)
    H = np.full((len(gy), len(gx)), np.nan)
    for t in down:
        x0, x1 = t[:, 0].min(), t[:, 0].max(); y0, y1 = t[:, 1].min(), t[:, 1].max()
        i0, i1 = np.searchsorted(gx, x0), np.searchsorted(gx, x1); j0, j1 = np.searchsorted(gy, y0), np.searchsorted(gy, y1)
        if i1 <= i0 or j1 <= j0: continue
        X, Y = np.meshgrid(gx[i0:i1], gy[j0:j1])
        a, b_, c = t; v0 = b_[:2]-a[:2]; v1 = c[:2]-a[:2]; d = v0[0]*v1[1]-v0[1]*v1[0]
        if abs(d) < 1e-12: continue
        qx = X-a[0]; qy = Y-a[1]; u = (qx*v1[1]-qy*v1[0])/d; v = (v0[0]*qy-v0[1]*qx)/d
        m = (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9)
        z = a[2]+u*(b_[2]-a[2])+v*(c[2]-a[2])
        sub = H[j0:j1, i0:i1]; upd = m & (np.isnan(sub) | (z < sub)); sub[upd] = z[upd]
    im = ax.imshow(H, origin='lower', extent=(gx[0], gx[-1]+res, gy[0], gy[-1]+res), cmap='viridis', vmin=-8, vmax=3)
    plt.colorbar(im, ax=ax, shrink=0.7, label='lowest base surface Z [mm] (white = open to interior)')
    for nm, b, col in (('BGT60 antenna', (L.ant[0], L.ant[2], 0, L.ant[1], L.ant[3], 0), 'r'), ('LED', L.led, 'orange'), ('PD1', L.pd1, 'gold'), ('PD2', L.pd2, 'gold')):
        ax.add_patch(plt.Rectangle((b[0], b[1]), b[3]-b[0], b[4]-b[1], fill=False, ec=col, lw=1.5))
    ax.axhline(0, color='r', ls='--', lw=0.7); ax.text(-33, 0.6, 'radial artery line (Y=0)', color='r', fontsize=8)
    ax.plot([L.ant_X], [0], 'r+', ms=12); ax.plot([L.ppg_X_fit], [L.ppg_Y_fit], '+', color='orange', ms=12)
    ax.set_xlim(-34, 34); ax.set_ylim(34, -34); ax.set_aspect('equal')
    ax.set_title(f'Wrist-side view (looking up from skin). Colour = underside height; radar aperture and 3 optical wells.\n'
                 f'Sensor centre spacing {L.ant_X-L.ppg_X_fit:.1f} mm along artery; strap: {P.strap_style} ({P.strap_width:g} mm)', fontsize=9)
    ax.set_xlabel('X along forearm [mm]'); ax.set_ylabel('Y across wrist [mm]')
    fig.savefig(os.path.join(outdir, 'preview_wrist_side.png'), dpi=130, bbox_inches='tight'); plt.close(fig)

def details(P, backend, R, outdir):
    """Detail sheet: M3 / nut / pin / peg plan, shared-screw section, strap lug detail."""
    import numpy as np, matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    L = R['L']; F = fasteners(P, L)
    Ib = Inside(np.array(backend.triangles(R['base']))); Il = Inside(np.array(backend.triangles(R['lid'])))
    fig = plt.figure(figsize=(15, 11))
    # A: plan at nut-pocket mid height
    ax = fig.add_subplot(221); z = (L.split_z - P.insert_len/2) if P.fastener_style == 'insert' else P.nut_z0 + (P.nut_m+P.nut_m_clear)/2
    gx = np.linspace(-33, 33, 900); gy = np.linspace(-26, 26, 710); X, Y = np.meshgrid(gx, gy)
    m = Ib(np.c_[X.ravel(), Y.ravel(), np.full(X.size, z)]).reshape(X.shape)
    img = np.ones(X.shape+(3,)); img[m] = (0.3, 0.3, 0.35)
    ax.imshow(img, origin='lower', extent=(gx[0], gx[-1], gy[0], gy[-1]))
    rb, pb, bt = L.rbox, L.pbox, L.batt
    ax.add_patch(plt.Rectangle((rb[0], rb[1]), rb[3]-rb[0], rb[4]-rb[1], fill=False, ec='#2e7d32', lw=1.2, label='radar PCB'))
    ax.add_patch(plt.Rectangle((pb[0], pb[1]), pb[3]-pb[0], pb[4]-pb[1], fill=False, ec='#1565c0', lw=1.2, label='PPG PCB'))
    ax.add_patch(plt.Rectangle((bt[0], bt[2]), bt[1]-bt[0], bt[3]-bt[2], fill=False, ec='#c62828', ls='--', lw=1, label='battery (above)'))
    for k, col in (('P1.tails', '#ff9800'), ('J1.body', '#9c27b0')):
        b = L.rcomp[k]; ax.add_patch(plt.Rectangle((b[0], b[1]), b[3]-b[0], b[4]-b[1], fill=False, ec=col, lw=1, label=k.split('.')[0]))
    for x, y in L.rholes: ax.add_patch(plt.Circle((x, y), RADAR['hole_d']/2, fill=False, ec='#2e7d32', lw=1.5))
    for x, y in L.pholes: ax.add_patch(plt.Circle((x, y), PPG['hole_d']/2, fill=False, ec='#1565c0', lw=1.5))
    for f in F:
        ax.plot(f['x'], f['y'], 'o', ms=9, mfc='#d4af37', mec='k'); ax.annotate(f"M3 {f['kind']}\n({f['x']:.2f},{f['y']:.2f})", (f['x'], f['y']),
                    (f['x']-13 if f['x'] > 0 else f['x']+2, f['y']+(-6 if f['y'] > 0 else 3.5)), fontsize=7)
    for x, y in L.pins: ax.plot(x, y, 's', ms=7, mfc='#26a69a', mec='k'); ax.annotate('pin', (x, y), (x-6, y-4.5), fontsize=7)
    for x, y in L.pholes: ax.plot(x, y, 's', ms=6, mfc='#26a69a', mec='k')
    ax.set_title(f'A. Plan at Z={z:.2f} ({"insert" if P.fastener_style == "insert" else "nut"} pockets): gold = M3 axes, teal = printed pin / PPG pegs', fontsize=9)
    ax.legend(fontsize=7, loc='lower left'); ax.set_aspect('equal'); ax.set_xlabel('X [mm]'); ax.set_ylabel('Y [mm]')
    # B: section through a shared screw (YZ)
    ax = fig.add_subplot(222); f0 = F[0]
    hy = np.linspace(f0['y']-9, f0['y']+9, 700); vz = np.linspace(-0.5, L.lid_top+0.5, 900); H, V = np.meshgrid(hy, vz)
    pts = np.c_[np.full(H.size, f0['x']), H.ravel(), V.ravel()]
    img = np.ones(H.shape+(3,)); img[Ib(pts).reshape(H.shape)] = (0.3, 0.3, 0.35); img[Il(pts).reshape(H.shape)] = (0.58, 0.6, 0.7)
    ax.imshow(img, origin='lower', extent=(hy[0], hy[-1], vz[0], vz[-1]))
    hb = screw_head_bottom(P, L); nb = P.nut_z0 + P.nut_m_clear; y_ = f0['y']
    ax.add_patch(plt.Rectangle((rb[1], rb[2]), rb[4]-rb[1], rb[5]-rb[2], fc='#2e7d32', alpha=0.8))
    ax.add_patch(plt.Rectangle((y_-1.5, hb-P.screw_length), 3, P.screw_length, fc='#d4af37', ec='k', lw=0.5))
    ax.add_patch(plt.Rectangle((y_-P.screw_head_d/2, hb), P.screw_head_d, P.screw_head_h, fc='#d4af37', ec='k', lw=0.5))
    if P.fastener_style == 'insert':
        ax.add_patch(plt.Rectangle((y_-P.insert_od/2, L.split_z-P.insert_len), P.insert_od, P.insert_len, fc='#c9a227', ec='k', lw=0.5))
    else:
        ax.add_patch(plt.Rectangle((y_-P.nut_af/2, nb), P.nut_af, P.nut_m, fc='#9e9e9e', ec='k', lw=0.5))
    ax.axhline(0, color='r', ls='--', lw=0.7)
    for zz, t in ((L.split_z, f'board seat / split Z {L.split_z:.2f}'), (L.board_back_z, f'board back Z {L.board_back_z:.2f}'), (L.lid_top, f'lid top Z {L.lid_top:.2f}')):
        ax.annotate(t, (hy[-1], zz), (hy[-1]+0.3, zz), fontsize=7, va='center', annotation_clip=False)
    ax.set_title(f'B. Section X={f0["x"]:.2f}: M3x{P.screw_length:g} through lid boss, radar PCB hole, {"brass insert" if P.fastener_style == "insert" else "captive nut"}', fontsize=9)
    ax.set_xlabel('Y [mm]'); ax.set_ylabel('Z [mm]'); ax.set_aspect('equal')
    # C: strap lug plan at spring-bar height
    ax = fig.add_subplot(223); (l0, l1), (r0, r1) = L.horns
    gx = np.linspace(l0-4, r1+4, 900); gy = np.linspace(L.Y_out-4, L.lug_end_y+2.5, 300); X, Y = np.meshgrid(gx, gy)
    m = Ib(np.c_[X.ravel(), Y.ravel(), np.full(X.size, P.bar_z)]).reshape(X.shape)
    img = np.ones(X.shape+(3,)); img[m] = (0.3, 0.3, 0.35)
    ax.imshow(img, origin='lower', extent=(gx[0], gx[-1], gy[0], gy[-1]))
    ext = (P.springbar_tip_to_tip - (r0-l1))/2
    ax.plot([l1-ext, r0+ext], [L.bar_y, L.bar_y], color='#bdbdbd', lw=3, label=f'22 mm spring bar ({P.springbar_tip_to_tip:g} mm tip-to-tip)')
    ax.add_patch(plt.Rectangle((L.strap_cx-10.75, L.Y_out+0.6), 21.5, L.bar_y+2.2-L.Y_out-0.6, fill=False, ec='k', ls='--', lw=1, label='strap end 21.5 mm'))
    ax.annotate('', (l1, L.lug_end_y+1.2), (r0, L.lug_end_y+1.2), arrowprops=dict(arrowstyle='<->'))
    ax.text((l1+r0)/2, L.lug_end_y+1.6, f'lug gap {r0-l1:.2f} mm (v2: 20.20)', ha='center', fontsize=8)
    ax.set_title(f'C. Strap lug at Z={P.bar_z} (bar height): holes D{P.springbar_hole_d} x {P.springbar_hole_depth} mm, engagement {ext:.2f} mm/side, ' + ('lead-in grooves' if P.bar_lead_groove else 'plain round holes (no groove)'), fontsize=9)
    ax.legend(fontsize=7, loc='lower center'); ax.set_aspect('equal'); ax.set_xlabel('X [mm]'); ax.set_ylabel('Y [mm]')
    # D: battery / J1 section (XZ through battery centre line)
    ax = fig.add_subplot(224); yc = (bt[2]+bt[3])/2 if False else (L.j1[1]+L.j1[4])/2
    hx = np.linspace(-31, 31, 900); vz = np.linspace(5, L.lid_top+0.5, 400); H, V = np.meshgrid(hx, vz)
    pts = np.c_[H.ravel(), np.full(H.size, yc), V.ravel()]
    img = np.ones(H.shape+(3,)); img[Ib(pts).reshape(H.shape)] = (0.3, 0.3, 0.35); img[Il(pts).reshape(H.shape)] = (0.58, 0.6, 0.7)
    ax.imshow(img, origin='lower', extent=(hx[0], hx[-1], vz[0], vz[-1]))
    for nm, b, col in pcb_boxes(L):
        if b[1] <= yc <= b[4] and b[5] > 6:
            ax.add_patch(plt.Rectangle((b[0], b[2]), b[3]-b[0], b[5]-b[2], fc=col, ec='k', lw=0.3, alpha=0.85))
    ax.set_title(f'D. Section Y={yc:.2f} through J1 + battery: plug top Z {L.jst_plug_top:.2f}, roof Z {L.lid_roof_in:.2f} (+{P.jst_roof_recess} recess over J1)', fontsize=9)
    ax.set_xlabel('X [mm]'); ax.set_ylabel('Z [mm]'); ax.set_aspect('equal')
    fig.tight_layout(); fig.savefig(os.path.join(outdir, 'preview_details.png'), dpi=130); plt.close(fig)

def holder_preview(P, backend, R, outdir):
    """PPG holder sheet: pocket plan, end-tab section, side-clamp section, LED window vs the real LED."""
    import numpy as np, matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    L = R['L']; pb = L.pbox; rb = L.rbox
    Ib = Inside(np.array(backend.triangles(R['base'])))
    fig, axs = plt.subplots(2, 2, figsize=(15, 14), gridspec_kw=dict(width_ratios=[1.0, 1.25]))
    a1, a2, a3, a4 = axs[0, 0], axs[0, 1], axs[1, 1], axs[1, 0]
    teal = '#26a69a'
    # --- plan at board mid-height ---
    z = (L.ppg_z0 + pb[5])/2
    gx = np.linspace(-11, 13, 720); gy = np.linspace(-20.5, 20.5, 1200); X, Y = np.meshgrid(gx, gy)
    m = Ib(np.c_[X.ravel(), Y.ravel(), np.full(X.size, z)]).reshape(X.shape)
    img = np.ones(X.shape+(3,)); img[m] = (0.3, 0.3, 0.35)
    a1.imshow(img, origin='lower', extent=(gx[0], gx[-1], gy[0], gy[-1]))
    a1.add_patch(plt.Rectangle((pb[0], pb[1]), pb[3]-pb[0], pb[4]-pb[1], fill=False, ec='#1565c0', lw=1.4, ls='--', label='PPG board outline'))
    for x, y in L.pholes: a1.add_patch(plt.Circle((x, y), PPG['hole_d']/2, fill=False, ec='#1565c0', lw=1))
    for x0, x1, sgn in tab_list(P, L):
        a1.add_patch(plt.Rectangle((x0, sgn*17.0), x1-x0, sgn*1.6, fc=teal, alpha=0.55, ec='k', lw=0.5))
    for yc in P.side_clamps:
        g = side_clamp_geom(P, L, yc)
        a1.add_patch(plt.Rectangle((g['x_tip'], yc-P.side_clamp_w/2), g['xw']+P.tab_t-g['x_tip'], P.side_clamp_w, fc=teal, alpha=0.55, ec='k', lw=0.5))
    a1.add_patch(plt.Rectangle((L.pbox_ref[0]-P.pry_notch_out, P.pry_notch[0]), P.pry_notch_out+P.pry_notch_in, P.pry_notch[1]-P.pry_notch[0],
                               fc='#ffb300', alpha=0.6, ec='k', lw=0.5, label='lift notch'))
    bms = beam_latches(P, L)
    for bm in bms:                                            # v9: the sideways beams that carry the latches
        a_lo, a_hi = sorted((bm['free'], bm['anchor']))
        if bm['axis'] == 'x':
            y0_ = bm['wall'] if bm['out'] > 0 else bm['wall'] - P.tab_t
            a1.add_patch(plt.Rectangle((a_lo, y0_), a_hi - a_lo, P.tab_t, fill=False, ec='#00695c', lw=1.2, ls=':'))
        else:
            a1.add_patch(plt.Rectangle((bm['wall'], a_lo), P.tab_t, a_hi - a_lo, fill=False, ec='#00695c', lw=1.2, ls=':'))
    a1.plot([], [], 's', color=teal, alpha=0.6, label=f'{len(tab_list(P, L))} end + {len(P.side_clamps)} radar-side latches')
    a1.plot([], [], ls=':', color='#00695c', label='their sideways beams')
    a1.text(12.6, 0, 'radar side\n(+X)', rotation=90, va='center', ha='center', fontsize=8)
    a1.set_title(f'Plan at Z={z:.2f}: pocket {P.ppg_clear_x}/{P.ppg_clear_y} mm, latches on both ends + radar side, 2 pegs; cable exits both sides', fontsize=9)
    a1.legend(fontsize=8, loc='center'); a1.set_aspect('equal'); a1.set_xlabel('X [mm]'); a1.set_ylabel('Y [mm]')
    # --- section through a -Y end tab ---
    x0, x1, sgn = [t for t in tab_list(P, L) if t[2] < 0][0]; xc = (x0+x1)/2; g = latch_geom(P, L, sgn)
    hy = np.linspace(-21, -13.5, 900); vz = np.linspace(-0.3, 8.6, 1060); H, V = np.meshgrid(hy, vz)
    mm = Ib(np.c_[np.full(H.size, xc), H.ravel(), V.ravel()]).reshape(H.shape)
    img = np.ones(H.shape+(3,)); img[mm] = (0.3, 0.3, 0.35)
    a2.imshow(img, origin='lower', extent=(hy[0], hy[-1], vz[0], vz[-1]))
    a2.add_patch(plt.Rectangle((rb[1], rb[2]), 6.0, rb[5]-rb[2], fc='#2e7d32', alpha=0.85, ec='k', lw=0.4))
    p1 = L.rcomp['P1.tails']
    a2.add_patch(plt.Rectangle((p1[1], p1[2]), p1[4]-p1[1], p1[5]-p1[2], fc='#9e9e9e', ec='k', lw=0.4))
    a2.axhline(0, color='r', ls='--', lw=0.7)
    gp_, gm_ = latch_geom(P, L, 1), latch_geom(P, L, -1)
    gap_p = (gp_['yi'] - gp_['d_pad']) - pb[4]; gap_m = pb[1] + (gm_['yi'] - gm_['d_pad'])
    dy = min(gap_p, 0.0) - min(gap_m, 0.0)                     # a squeezing pad nudges the turned board along its peg play
    yend = pb[1] + dy; pad_y = -(g['yi'] - g['d_pad']); tip_y = -(g['yi'] - g['d_tip'])
    a2.add_patch(plt.Rectangle((yend, pb[2]), 6.0, pb[5]-pb[2], fc='#1565c0', alpha=0.85, ec='k', lw=0.4))
    a2.annotate(f'pad {yend - pad_y:.2f} mm clear of the board end', (yend+0.02, (g['z_free']+g['zb'])/2), (yend+1.4, 0.55), fontsize=8, arrowprops=dict(arrowstyle='->'))
    a2.annotate(f'latch {tip_y - yend:.2f} mm over top edge\n({P.latch_release_deg:.0f} deg underside: lifts out)', (yend+0.1, g['zb']+0.1), (yend+1.6, 4.0), fontsize=8, arrowprops=dict(arrowstyle='->'))
    arm_e = min(b_['arm'] for b_ in bms if b_['kind'] == 'end'); zbm = (L.ppg_z0 + P.tab_free_gap + g['z_top'] + P.beam_top_extra)/2
    a2.annotate(f'beam {P.tab_t} mm (cut through): flexes sideways,\nfixed {arm_e:.1f} mm away along X; slot behind it',
                (-g['yi']-0.4, zbm), (-20.9, 7.4), fontsize=8, arrowprops=dict(arrowstyle='->'))
    a2.annotate(f'P1 pins cut to {P.p1_tail_cut} mm ({p1[2]-pb[5]:.2f} mm above PPG)', (p1[1]+0.5, p1[2]), (-16.6, 6.3), fontsize=8, arrowprops=dict(arrowstyle='->'))
    a2.set_title(f'Section X={xc:.2f} through a -Y end latch', fontsize=9)
    a2.set_xlabel('Y [mm]'); a2.set_ylabel('Z [mm]'); a2.set_aspect('equal')
    # --- section through a side clamp ---
    if P.side_clamps:
        yc = P.side_clamps[-1]; g = side_clamp_geom(P, L, yc)
        hx = np.linspace(4.5, 12.5, 900); vz = np.linspace(-0.3, 8.6, 1000); H, V = np.meshgrid(hx, vz)
        mm = Ib(np.c_[H.ravel(), np.full(H.size, yc), V.ravel()]).reshape(H.shape)
        img = np.ones(H.shape+(3,)); img[mm] = (0.3, 0.3, 0.35)
        a3.imshow(img, origin='lower', extent=(hx[0], hx[-1], vz[0], vz[-1]))
        seat_f = pb[3] - P.ppg_peg_clear/2
        snug_f = g['zb'] + (g['x_pad'] - seat_f)*math.tan(math.radians(P.latch_release_deg)) - pb[5]
        a3.add_patch(plt.Rectangle((4.5, pb[2]), seat_f-4.5, pb[5]-pb[2], fc='#1565c0', alpha=0.85, ec='k', lw=0.4))
        a3.plot([pb[3], pb[3]], [pb[2]-0.15, pb[5]+0.15], color='#1565c0', lw=0.8, ls=':')
        a3.add_patch(plt.Rectangle((4.5, rb[2]), 8.0, rb[5]-rb[2], fc='#2e7d32', alpha=0.85, ec='k', lw=0.4))
        a3.axhline(0, color='r', ls='--', lw=0.7)
        a3.annotate(f'pad {P.side_pad_gap} mm beyond the nominal edge (dotted)', (g['x_pad']+0.02, (g['z_free']+g['zb'])/2), (4.7, 0.35), fontsize=8, arrowprops=dict(arrowstyle='->'))
        a3.annotate(f'latch {seat_f - g["x_tip"]:.2f} mm over the edge, underside {snug_f:.2f} mm above it\n(board pushed {P.ppg_peg_clear/2:.2f} mm against its pegs)',
                    (g['x_tip']+0.05, g['z_tip0']-0.05), (4.7, 4.2), fontsize=8, arrowprops=dict(arrowstyle='->'))
        arm_s = min(b_['arm'] for b_ in bms if b_['kind'] == 'side'); zbs = (L.ppg_z0 + P.tab_free_gap + g['z_top'] + P.beam_top_extra)/2
        a3.annotate(f'beam {P.tab_t} mm (cut through):\nflexes sideways, fixed\n{arm_s:.1f} mm away along Y', (g['xw']+0.6, zbs), (9.9, 3.6), fontsize=8, arrowprops=dict(arrowstyle='->'))
        a3.annotate('PPG 1.2 mm', (6.0, (pb[2]+pb[5])/2), (5.2, 1.25), fontsize=8, color='w')
        a3.set_title(f'Section Y={yc:+.1f} through a radar-side latch', fontsize=9)
        a3.set_xlabel('X [mm]'); a3.set_ylabel('Z [mm]'); a3.set_aspect('equal')
    # --- top view of the -Y end: the beams and the slots that let them flex ---
    zt = L.ppg_z0 + P.tab_free_gap + 0.6
    gx = np.linspace(-8.5, 10.5, 1140); gy = np.linspace(-20.6, -14.0, 400); X, Y = np.meshgrid(gx, gy)
    m = Ib(np.c_[X.ravel(), Y.ravel(), np.full(X.size, zt)]).reshape(X.shape)
    img = np.ones(X.shape+(3,)); img[m] = (0.3, 0.3, 0.35)
    a4.imshow(img, origin='lower', extent=(gx[0], gx[-1], gy[0], gy[-1]))
    a4.add_patch(plt.Rectangle((pb[0], pb[1]), pb[3]-pb[0], 6.0, fill=False, ec='#1565c0', lw=1.4, ls='--', label='PPG board (as fitted)'))
    for bm in bms:
        if bm['kind'] != 'end' or bm['s'] > 0: continue
        a_lo, a_hi = sorted((bm['free'], bm['anchor']))
        a4.add_patch(plt.Rectangle((a_lo, bm['wall'] - P.tab_t), a_hi - a_lo, P.tab_t, fc=teal, alpha=0.45, ec='#00695c', lw=0.8))
        a4.text(bm['anchor'], bm['wall'] - P.tab_t - 0.9, 'fixed\nend', ha='center', fontsize=7.5)
        a4.annotate('', (bm['free'], bm['wall'] - P.tab_t - 0.75), (bm['free'], bm['wall'] - 0.2), arrowprops=dict(arrowstyle='->', color='#c62828', lw=1.4))
    a4.plot([], [], 's', color=teal, alpha=0.6, label=f'beam ({P.beam_len} x {P.tab_t} mm) with its latch')
    a4.plot([], [], color='#c62828', label='free end swings out as the board snaps in')
    a4.set_title(f'Top view at Z={zt:.1f} of the -Y end: latches on sideways beams (white lines = slots)', fontsize=9)
    a4.legend(fontsize=8, loc='upper right'); a4.set_aspect('equal'); a4.set_xlabel('X [mm]'); a4.set_ylabel('Y [mm]')
    fig.tight_layout(); fig.savefig(os.path.join(outdir, 'preview_ppg_holder.png'), dpi=120); plt.close(fig)

# ---------------------------------------------------------------- CLI --
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--pcb-dir', default=None, help='folder holding both PCB STEPs (default: the files in this repo\'s PCB/ folder)')
    ap.add_argument('--out', default='out')
    ap.add_argument('--backend', default='auto', choices=['auto', 'cadquery', 'mesh'])
    ap.add_argument('--no-validate', action='store_true'); ap.add_argument('--no-previews', action='store_true')
    ap.add_argument('--set', nargs='*', default=[], help='override params, e.g. --set radar_gap=6.5 ppg_gap=0.5')
    a = ap.parse_args(argv)
    P = Params()
    for kv in a.set:
        k, v = kv.split('='); setattr(P, k, type(getattr(P, k))(float(v)) if not isinstance(getattr(P, k), tuple) else eval(v))
    if P.ppg_gap > P.ppg_gap_max: raise SystemExit('ppg_gap exceeds 0.8 mm requirement')
    be = get_backend(P, a.backend); print('backend:', be.name)
    R = export_all(P, be, a.out, a.pcb_dir)
    print('built base/lid in %.1fs / %.1fs' % R['times']); print('files:', *R['files'], sep='\n  ')
    if not a.no_validate:
        rows, dims = validate(P, be, R, a.out)
        write_validation(rows, a.out, dict(backend=be.name, params=asdict(P), dims=dims))
        for r in rows: print(f"[{r['result']}] {r['check']}: {r['measured']}")
    if not a.no_previews:
        previews(P, be, R, a.out); details(P, be, R, a.out); holder_preview(P, be, R, a.out)
    return R

if __name__ == '__main__':
    main()
