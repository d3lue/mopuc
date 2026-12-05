"""
Smol SlimeVR tracker case v4 (one-piece) - parametric, Blender 4.x / 5.x
-----------------------------------------------------------------------
Parts (exported as STL, 1 unit = 1 mm):
  shell   one rigid shell holding the board and the battery side by side
          (PETG/PLA, print ceiling-down, no supports)
  plate   single base plate closing both compartments (PETG/PLA, exported
          inner-face-down, ready to print). The battery compartment is recessed
          into the thick ceiling, so the plate only needs a shallow pocket for the
          battery's raised zone and stays flat outside. A lip along the battery-side
          edge hooks under a ledge in the wall; the plate then hinges shut and two
          hooks on the board-side edge click under ledges there, and two more click
          into the USB end wall, one either side of the USB port. Each hook sits on a
          spring arm cut out of the plate, so the arm bends instead of the hook or
          the ledge. No screws.
  dock    N-slot charging dock (PETG/PLA, print as oriented)
  button_ring  guard ring glued to the case top around the push button, so the
          plunger sits in a recess without thickening the whole case (exported
          top-face-down, ready to print; its collar plugs into the switch pocket
          to locate it - glue with CA or epoxy)

Frame: X = along the board (x=0 is the USB end, also the battery's lead end),
       Y = across, Z = up (z=0 is the base). Seen from above with the USB port
       at the top, the battery sits on the right (+Y).

The battery leads pass through a gap in the partition right beside the USB
port. The tracker goes in a fabric sleeve, so there are no strap loops.

Board-only variant: a second, smaller case for a board with no battery of its own, powered
over two wires from another tracker's battery. It has no battery compartment, no charging
pads and no dock; the power leads leave through a slot in the side wall beside the USB port.
Its parts are exported as shell_board_only.stl and plate_board_only.stl.

Run in Blender: Scripting tab > open this file > Run Script.
Or headless:   blender -b -P smol_butterfly_case.py
Board-only:    blender -b -P smol_butterfly_case.py -- --no-battery   (or set BATTERY = False)
Change dimensions in the PARAMETERS block only.
"""

import bpy, bmesh, os, math, sys

# =========================== PARAMETERS (mm) ===========================
OUT_DIR = os.path.join(os.path.dirname(bpy.data.filepath) if bpy.data.filepath
                       else os.path.dirname(os.path.abspath(__file__)), "smol_case_stl")

BATTERY   = "--no-battery" not in sys.argv   # False: board-only case, powered over a lead from another tracker
SUFFIX    = "" if BATTERY else "_board_only"
# Rotated layout:  blender -b -P smol_butterfly_case.py -- --rotated   (parts go to smol_case_stl/rotated/)
# The board is turned end for end relative to the battery, so the USB port is on the narrow end of the
# case (the end the battery does not reach) and the push button sits in the corner beside the battery
# instead of standing out of the outer wall. In this script's frame the board stays put (x=0 is still
# its USB end) and the battery moves: to the -Y side, at the far end. The battery leads run from the
# battery's near end along a channel past the outside of the switch, into the board bed beside the USB port.
ROTATED   = "--rotated" in sys.argv
assert BATTERY or not ROTATED, "the rotated layout is for the battery case only"
if ROTATED: OUT_DIR = os.path.join(OUT_DIR, "rotated")
CH_W      = 2.5     # rotated: width of the battery-lead channel
CH_WALL   = 0.8     # rotated: wall between that channel and the switch pocket
CH_X      = (0.6, 2.8)   # rotated: where the channel turns into the board bed, as distances from the USB end wall
ROT_ARM_W = 3.0     # rotated: spring arm width on the board's outer wall (the arms are longer there, so wider to hold as hard)
ROT_GRIP_X = (0.45, 0.85)   # rotated: grip bumps along the board, clear of the switch
ROT_LABEL_Y = -1.5  # rotated: centre of the word across the board section (clear of the spring arms, now on +Y)

# --- measured parts (ruler-measured: adjust after the first soldered tracker) ---
BOARD_L   = 33.0    # ProMicro length
BOARD_W   = 18.0    # ProMicro width
PCB_T     = 1.2     # ProMicro PCB thickness
STACK_H   = 4.0     # ProMicro + sensor board, soldered pin-to-pin without the spacer, pins trimmed
STACK_PLAY = 0.3    # spare height for the stack: the ceiling ribs stand this far above a stack of exactly STACK_H,
                    # so one that comes out taller (solder under the board, a sensor board not quite seated)
                    # still fits without pushing the plate out. The button recess shrinks by up to this much.
CHIP_H    = 0.9     # tallest chip on the sensor board, above that board's top face  << PLACEHOLDER: measure it
CHIP_CLR  = 0.2     # room left between that chip and the ceiling
CHIP_RECESS = 1.0   # extra recess in the ceiling over the chips in the middle of the sensor board,
                    # between the clamp ribs (0 = none)
CHIP_X0   = 10.0    # the recess starts this far from the USB end of the board and runs to the far end
CHIP_SKIN = 0.8     # least ceiling left over the recess
USB_W     = 9.0     # USB-C receptacle shell width
USB_H     = 3.3     # USB-C receptacle shell height above the PCB
BAT_L     = 21.5    # battery incl. protection PCB
BAT_W     = 15.0    # battery width
BAT_T     = 6.0     # battery thickness at its thickest (the raised zone on one face)
BAT_EDGE_T = 4.3    # battery thickness outside that raised zone  << PLACEHOLDER: measure it
# the raised zone on the battery face that lies against the base plate, as margins from
# the battery's edges (photo estimate): lead end, far end, partition side, outer-wall side
BAT_HUMP  = (5.3, 0.8, 3.0, 2.0)
LED_X     = 7.8     # status LEDs: distance from the USB end of the board (photo estimate)
LED_Y     = 5.5     # status LEDs: distance either side of the centre line (photo estimate)

# --- push button (SW0): 6 mm tactile switch soldered straight into the left pin row by two
#     diagonal legs, so its body overhangs the board edge into a bump in the case wall ---
BTN        = True
BTN_PINS   = (1, 4)  # holes used, counted along the row from the USB end (0 = B-): 006 and the 2nd GND
BTN_BODY_R = 3.25    # circle that encloses the switch body when it sits diagonally
BTN_BODY_H = 4.0     # top of the switch body above the PCB's top face (measured: just under 4)
BTN_DX     = -0.65   # where the switch really sits along the board, relative to the midpoint of its two holes
                     # (negative = toward the USB end); from a photo of the first print. The pocket, the
                     # wall bump, the plunger hole and the plate's tab and step all follow it.
BTN_TOP_CLR = 1.2    # room left between the switch body and the ceiling skin over it
BTN_TIP    = 5.5     # plunger tip above the PCB's top face  << PLACEHOLDER (body + 1.5): measure it
BTN_SKIN   = 0.4     # least ceiling left over the switch body, around the plunger hole
BTN_GUARD_MODE = "ceiling"   # how the plunger is kept from being pressed by accident:
                     #   "ring"     the case stays thin; the switch pocket runs out through the top and a
                     #              separate guard ring is glued around it (part: button_ring)
                     #   "ceiling"  the whole ceiling is thickened until the plunger is recessed under a skin
                     #   None       no guard; BTN_OPEN picks an open pocket or a skin with a plunger hole
BTN_OPEN   = False
BTN_HOLE_D = 5.0     # plunger hole in the ring / skin (the plunger measures about 3.7)
BTN_GUARD  = 1.0     # the plunger tip sits at least this far below the top of the ring / thickened ceiling.
                     # At 0.4 a puc lying button-down was switched by any pressure on it (the switch clicks at 0.25).
BTN_HOLE_DX = -0.35  # plunger hole offset along the board from the switch pocket's centre (negative = toward the USB end);
                     # this and BTN_HOLE_DY measured from a photo of five built pucs (2026-11-29)
BTN_LEG_RELIEF = 0.0 # step cut into the plate's inner face under the switch, for its soldered leg ends and
                     # the spare legs, which otherwise prop that corner of the plate up (0 = none)
BTN_HOLE_DY = -0.35  # same, across the board (negative = toward the button-side wall)
RING_R     = 5.5     # guard ring: how far its flange reaches from the switch centre over the flat case top
RING_MIN_H = 0.6     # guard ring: least flange thickness
RING_FIT   = 0.15    # guard ring: its collar is this much smaller (radius) than the switch pocket
BTN_CORNER = 4.6     # reach of the switch body's corners from its centre, plus clearance; the ceiling is
                     # relieved this far over the part of the body that sits above the board
BTN_CLR    = 0.4     # clearance around the body
BTN_WALL   = 1.0     # wall left around the body in the bump
PIN0, PIN_PITCH, ROW_Y = 1.26, 2.54, 7.62   # ProMicro pin rows: first hole from the USB end, pitch, offset from centre

# --- fits ---
CLR       = 0.25    # XY clearance per side around board / battery
CLR_W     = 0.125   # clearance per side across the board's width (its bed is 0.25 narrower than CLR alone gives)
GRIP      = 0.40    # bumps on one side wall of the board's bed stand this far out and take up the remaining
                    # slack, so the board cannot wobble sideways (0 = none)
GRIP_W    = 2.5     # length of each bump along the board
GRIP_X    = (0.30, 0.85)   # where the bumps sit along the board, as fractions of its length from the USB end
BAT_LEAD  = 1.5     # extra length at the battery's lead end, room for the leads to turn
BAT_SWELL = 0.5     # extra Z room so the LiPo is never squeezed
PLATE_FIT = 0.10    # base plate smaller than its opening, per side
RIB_H     = 0.50    # ceiling ribs that clamp the sensor stack
RIB_W     = 0.80
RIB_INSET = 2.0     # ribs sit this far inboard of the pin rows  << check no component sits under them
# the header pins stand proud of the sensor board (not cut flush, to spare the solder joints),
# so a channel in the ceiling over each pin row gives the stubs room
PIN_STUB  = 1.0     # how far the cut-off pins stand above the sensor board  << measure the tallest
PIN_CLR   = 0.3     # room left above the tallest stub
PIN_CH_W  = 2.2     # channel width (pin + solder fillet)
PIN_HOLES = 13      # holes per row incl. B+/B-; the channel runs the whole row
PIN_SKIN  = 0.4     # least ceiling left over a channel
HUMP_CLR  = 1.0     # pocket margin around the battery's raised zone
HUMP_SKIN = 0.8     # plate thickness left under the pocket

# --- walls + rounding ---
WALL      = 1.2
PART      = 1.0     # partition between board and battery
CEIL      = 1.0     # least ceiling thickness; BTN_GUARD may thicken it
BAT_CEIL  = 1.0     # ceiling thickness over the battery: where the ceiling is thicker than this (button guard),
                    # the battery compartment is recessed up into it, so the battery sits higher. With the
                    # 2.6 mm ceiling BTN_GUARD = 1.0 gives, the recess takes the battery's whole raised zone and
                    # the plate stays flat: no pocket, so no supports to pick out. Flat plates only fit shells
                    # built this way (not the first five, 8.6 mm tall, whose plates have a 0.4 mm pocket).
PLATE     = 1.5

# --- plate retention: hinge lip on the battery side, sprung snap hooks on the board side ---
LIP       = 0.55    # how far the hinge lip reaches under the wall's ledge
LEDGE_Z   = 0.9     # lip ledge thickness at its root (measured from the base face)
LEDGE_FIT = 0.10    # clearance between lip / hook and its groove
SNAP      = 0.40    # how far each snap hook reaches under its ledge
SNAP_Z    = 1.0     # snap ledge thickness at its root
SNAP_ANGLE = 30     # slope of the holding faces, degrees from the plate's plane. Lower holds harder:
                    # 45 lets go at about 2x the arm's spring force, 30 at about 4x, 20 nearly locks
SNAP_L    = 3.5     # length of each hook, at the free end of its arm
ARM_W     = 1.5     # spring arm width (the arm bends sideways, within the plate); wider = stiffer = holds harder
ARM_SLOT  = 0.8     # slot behind each arm; must exceed SNAP so the hook can clear the ledge
ARM_CUT   = 0.6     # cut that frees the end of each arm
ARM_ROOT  = 2.0     # bridge between the two arms that joins them to the plate
END_SNAPS = True    # two more hooks on the plate's USB-end edge, one either side of the USB port
END_ARM_W = 1.2     # width of their spring arms (one bar along that edge, joined to the plate behind the port)
END_ROOT  = 2.0     # width of that joint
END_TIP   = 0.95    # the arms stop this far short of the board compartment's side walls
ARM_MIN_L = 7.0     # shortest arm allowed (shorter arms strain the plastic too much)
R_PLAN    = 2.8     # outer corner radius seen from above
R_TOP     = 1.5     # rounding of the top edge (kept small so the wall over the USB opening stays solid)
R_BOT     = 0.6     # rounding of the base edge
R_CAV     = 0.8     # inner cavity corner radius

# --- openings ---
USB_CLR   = 0.35    # clearance around the USB receptacle
USB_BAR     = True  # bar of the shell's own wall across the USB slot at the base, as tall as the plate is thick. It
                    # ties the end wall together below the port; the board goes in USB end first, tilted, with
                    # the connector passing over the bar. (False: the slot runs down through the base.)
USB_TAB     = False # tab on the plate that fills the USB slot below the board. With END_SNAPS it is a separate
                    # strip standing just clear of the spring bar, joined to the plate only at the bar's middle,
                    # so the arms either side stay free to bend.
PRY_W, PRY_D = 3.0, 1.0   # lever notch in the plate's far end edge: width, and how far it reaches in from the
                    # edge. It passes right through the plate.
USB_TAB_FIT = 0.25  # that tab (and the power-lead tab) is this much narrower than its slot, per side
PAD_D     = 2.2     # charging pad hole: AWG 12 copper wire (2.05 mm), press fit once the printed hole closes up
PAD_PITCH = 13.0    # centre-to-centre spacing of the two pads (Y), straddling the USB port
PAD_Z     = 3.5     # pad height above the base plate's top face (clears the PCB)
LED_WIN_D = 3.5     # blind hole under the ceiling over each LED
LED_SKIN  = 0.2     # ceiling left over the LED so it glows through: one printed layer (the shell prints ceiling-down)
WIRE_X1   = 5.5     # battery-lead gap in the partition: from the USB end wall to here
WIRE_RISE = 2.5     # height of that gap above the PCB
LEAD_X    = (3.0, 5.0)   # board-only case: power-lead slot in the side wall, as distances from the USB end wall.
                    # It runs down through the base so the board drops in with the leads already soldered on.
LEAD_RISE = 1.8     # board-only case: height of that slot above the PCB's top face

# --- name sunk into the plate's outer face: the system is "mopuc", each tracker is a numbered puc ---
LABEL      = "puc"     # word over the board section; "" = no numbered plates
LABEL_NUM  = "%02d"    # number over the battery section; one plate is exported per number, as plate_puc01.stl ...
PUCS       = (1, 10)   # first and last number; or on the command line:  -- --pucs 1-12
if "--pucs" in sys.argv:
    PUCS = tuple(int(n) for n in sys.argv[sys.argv.index("--pucs") + 1].split("-"))
LABEL_SIZE = 9.0       # font size (em height) of the number. The word is scaled up so that its lower-case
                       # letters (the u and c) stand as tall as the digits.
LABEL_LEFT = 8.0       # both the word and the number start this far from the USB end of the plate
LABEL_DEPTH = 0.4      # how deep the letters are sunk
LABEL_Y    = 1.0       # centre of the word across the board section (clear of the spring arms on the button side)
LABEL_FONT = "/System/Library/Fonts/Supplemental/Arial Rounded Bold.ttf"   # Blender's own font if missing

# --- dock ---
DOCK_SLOTS = 5
DOCK_DEPTH = 5.5    # how far the case's USB end sits in the slot
DOCK_FLOOR = 3.0
DOCK_WALL  = 2.2
DOCK_CLR   = 0.25
POGO_D     = 2.0    # pogo pin hole
# =====================================================================

# ---------- derived ----------
Lc = BOARD_L + 2*CLR                      # board compartment
Wc = BOARD_W + 2*CLR_W
Lb = BAT_L + 2*CLR + BAT_LEAD             # battery compartment
Wb = BAT_W + 2*CLR
# The cavity is only as deep as the electronics and the battery's edges need. The battery's
# raised zone sinks into a pocket in the base plate, which bulges outward underneath it.
D_ELEC = max(STACK_H + STACK_PLAY + max(RIB_H, CHIP_H + CHIP_CLR), PCB_T + USB_H + USB_CLR)
D_CAV  = max(D_ELEC, min(BAT_EDGE_T, BAT_T) + BAT_SWELL) if BATTERY else D_ELEC   # cavity depth above the plate
Hc = PLATE + D_CAV                        # cavity depth incl. plate
if BTN and BTN_GUARD_MODE == "ceiling":   # thicken the ceiling until the plunger tip is recessed
    CEIL = max(CEIL, PLATE + PCB_T + BTN_TIP + BTN_GUARD - Hc)
BTN_RING = BTN and BTN_GUARD_MODE == "ring"
BTN_THRU = BTN and (BTN_OPEN or BTN_RING)  # the switch pocket runs out through the top
BAT_RECESS = max(0.0, CEIL - BAT_CEIL) if BATTERY else 0.0         # battery compartment's recess into the ceiling
POCKET = max(0.0, BAT_T + BAT_SWELL - D_CAV - BAT_RECESS) if BATTERY else 0.0   # pocket depth below the plate's inner face
if POCKET < 0.02: POCKET = 0.0           # rounding error is not a pocket (a zero-depth cut leaves open edges in the plate)
BULGE  = max(0.0, POCKET + HUMP_SKIN - PLATE)       # how far the plate bulges below the base
H  = Hc + CEIL                            # shell height
BS  = -1 if ROTATED else 1                # which side of the board the battery is on
XS  = Lc - Lb if ROTATED else 0.0         # where the battery compartment starts along the board
YB0 = BS*(Wc/2 + PART)                    # battery compartment, Y extent: partition side ...
YB1 = YB0 + BS*Wb                         # ... and outer side
EY0, EY1 = -Wc/2 - WALL, Wc/2 + WALL      # outer walls of the board section
BY1 = YB1 + BS*WALL                       # outer wall of the battery section
if ROTATED:
    ARM_W, GRIP_X, LABEL_Y = ROT_ARM_W, ROT_GRIP_X, ROT_LABEL_Y
X0, XE1, XB1 = -WALL, Lc + WALL, Lb + WALL
# pin-stub channels: only as deep as the stubs need beyond the gap already above the sensor board
PIN_CH = max(0.0, PIN_STUB + PIN_CLR - (D_CAV - STACK_H - STACK_PLAY))
# push button: centre of the switch, radius of its pocket, how far the bump stands out of the wall
BTN_X = CLR + PIN0 + PIN_PITCH*sum(BTN_PINS)/2 + BTN_DX
BTN_R = BTN_BODY_R + BTN_CLR
BTN_BUMP = max(0.0, ROW_Y + BTN_R + BTN_WALL - (Wc/2 + WALL)) if BTN and not ROTATED else 0.0
# rotated: the lead channel runs along the outside of the switch pocket; the corner beside the battery is
# filled out to BAY_Y to hold the pocket and the channel
CH_Y1 = -(ROW_Y + BTN_R + CH_WALL)        # channel, Y extent (CH_Y0 is the outer side)
CH_Y0 = CH_Y1 - CH_W
BAY_Y = CH_Y0 - WALL                      # outer face of the filled corner
BTN_RECESS = H - (PLATE + PCB_T + BTN_TIP)          # plunger tip below the top surface (negative = proud)
BTN_POCKET_Z = max(Hc, PLATE + PCB_T + BTN_BODY_H + BTN_TOP_CLR)   # top of the switch pocket (may cut into the ceiling)
BTN_POCKET_Z = min(BTN_POCKET_Z, H - BTN_SKIN) if BTN_THRU else BTN_POCKET_Z   # (only the corner relief, if open)
# guard ring: flange thick enough to bury the plunger tip, and a collar that plugs into the pocket
RING_H = max(RING_MIN_H, BTN_GUARD - BTN_RECESS)
RING_SPIGOT = min(0.5, H - (PLATE + PCB_T + BTN_BODY_H + 0.4))     # stops short of the switch body
if RING_SPIGOT < 0.2: RING_SPIGOT = 0.0
# the dock must stop short of the bump
DOCK_D = min(DOCK_DEPTH, BTN_X - BTN_R - BTN_WALL - X0 - 0.5) if BTN_BUMP > 0 else DOCK_DEPTH
# pocket footprint (the battery sits against the far wall; the spare length is at the lead end)
_bx0, _by0 = XS + CLR + BAT_LEAD, min(YB0, YB1) + CLR
PKT = (_bx0 + BAT_HUMP[0] - HUMP_CLR,
       min(_bx0 + BAT_L - BAT_HUMP[1] + HUMP_CLR, XS + Lb - PLATE_FIT - HUMP_SKIN),
       _by0 + BAT_HUMP[2] - HUMP_CLR,
       min(_by0 + BAT_W - BAT_HUMP[3] + HUMP_CLR, max(YB0, YB1) - PLATE_FIT - HUMP_SKIN))
if ROTATED:
    assert BTN, "the rotated layout expects the push button"
    assert CH_X[1] + 0.7 <= BTN_X - BTN_R, "lead channel's turn too close to the switch pocket"
    assert BTN_X + BTN_BODY_R <= XS + CLR + BAT_LEAD, "switch body reaches the battery"
    assert XS - WALL - CH_X[0] >= 5.0, "no room for the lead channel beside the battery"

assert PAD_PITCH/2 - PAD_D/2 >= USB_W/2 + USB_CLR + 0.5, "charging pads too close to the USB opening"
assert PLATE + PAD_Z - PAD_D/2 >= PLATE + PCB_T + 0.3, "charging pads collide with the PCB"
assert max(LIP, SNAP) + LEDGE_FIT <= WALL - 0.5, "lip / hook groove leaves the wall too thin"
assert CHIP_RECESS == 0 or CEIL - CHIP_RECESS >= CHIP_SKIN, \
    "chip recess too deep for the ceiling: raise CEIL by %.2f" % (CHIP_RECESS + CHIP_SKIN - CEIL)
assert PLATE - BTN_LEG_RELIEF >= 0.6, "leg relief leaves the plate too thin"
assert ARM_SLOT >= SNAP + 0.2, "slot behind the spring arms too narrow for the hooks to clear"
assert SNAP_Z - (SNAP + LEDGE_FIT)*(1 + math.tan(math.radians(SNAP_ANGLE))) >= 0.15, "snap ledge too thin at its edge: raise SNAP_Z"
assert SNAP_Z <= PLATE - 0.25, "snap ledge too thick for the plate"
assert not BTN or BTN_THRU or H - BTN_POCKET_Z >= BTN_SKIN, \
    "switch body too tall for the ceiling: raise CEIL by %.2f" % (BTN_POCKET_Z + BTN_SKIN - H)
assert not BTN or H - BTN_POCKET_Z >= BTN_SKIN, "switch body corners too tall for the ceiling: raise CEIL"
assert Lb <= Lc, "battery compartment longer than the board compartment"
assert PLATE + PCB_T + WIRE_RISE <= Hc - 1.0, "lead gap too tall"
assert PAD_Z + PAD_D/2 <= D_CAV, "charging pads cut into the ceiling"
assert CEIL - PIN_CH >= PIN_SKIN, "pin stubs too tall for the ceiling: raise CEIL by %.2f" % (PIN_CH + PIN_SKIN - CEIL)
assert ROW_Y - RIB_INSET + RIB_W/2 <= ROW_Y - PIN_CH_W/2, "clamp ribs overlap the pin channels"
assert BULGE == 0 or PKT[0] - HUMP_SKIN >= X0 + DOCK_D + 0.5, "plate bulge collides with the dock"


# ---------- helpers ----------
def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.unit_settings.system = 'METRIC'
    s.unit_settings.scale_length = 0.001
    s.unit_settings.length_unit = 'MILLIMETERS'

def _link(name, bm):
    me = bpy.data.meshes.new(name)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me); bm.free()
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    return ob

def box(name, x0, x1, y0, y1, z0, z1, r_plan=0.0, r_top=0.0, r_bot=0.0):
    """Axis-aligned box; optionally with rounded vertical edges (r_plan),
    a rounded top edge loop (r_top) and a rounded bottom edge loop (r_bot)."""
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co.x = x0 if v.co.x < 0 else x1
        v.co.y = y0 if v.co.y < 0 else y1
        v.co.z = z0 if v.co.z < 0 else z1
    if r_plan > 0:
        ed = [e for e in bm.edges if abs(e.verts[0].co.z - e.verts[1].co.z) > 1e-6]
        bmesh.ops.bevel(bm, geom=ed, offset=r_plan, offset_type='OFFSET',
                        segments=10, profile=0.5, affect='EDGES')
    for zz, r, seg in ((z1, r_top, 8), (z0, r_bot, 3)):
        if r > 0:
            ed = [e for e in bm.edges if all(abs(v.co.z - zz) < 1e-6 for v in e.verts)]
            bmesh.ops.bevel(bm, geom=ed, offset=r, offset_type='OFFSET',
                            segments=seg, profile=0.5, affect='EDGES')
    return _link(name, bm)

def prism_x(name, x0, x1, pts):
    """Extrude a convex polygon given as (y, z) points along X."""
    bm = bmesh.new()
    a = [bm.verts.new((x0, y, z)) for y, z in pts]
    b = [bm.verts.new((x1, y, z)) for y, z in pts]
    bm.faces.new(a); bm.faces.new(list(reversed(b)))
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((a[j], a[i], b[i], b[j]))
    return _link(name, bm)

def prism_y(name, y0, y1, pts):
    """Extrude a convex polygon given as (x, z) points along Y."""
    bm = bmesh.new()
    a = [bm.verts.new((x, y0, z)) for x, z in pts]
    b = [bm.verts.new((x, y1, z)) for x, z in pts]
    bm.faces.new(a); bm.faces.new(list(reversed(b)))
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((a[j], a[i], b[i], b[j]))
    return _link(name, bm)

def cyl(name, x, y, z, r, length, axis='Z', seg=48):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=length)
    ob = _link(name, bm)
    if axis == 'X': ob.rotation_euler = (0, math.pi/2, 0)
    if axis == 'Y': ob.rotation_euler = (math.pi/2, 0, 0)
    ob.location = (x, y, z)
    apply_tf(ob)
    return ob

def sphere(name, x, y, z, r):
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=12, radius=r)
    ob = _link(name, bm)
    ob.location = (x, y, z); apply_tf(ob)
    return ob

def apply_tf(ob):
    ob.data.transform(ob.matrix_basis)
    ob.matrix_basis.identity()

def bevel(ob, w, seg=3):
    if w <= 0: return ob
    m = ob.modifiers.new("bev", 'BEVEL')
    m.width = w; m.segments = seg; m.limit_method = 'NONE'
    apply_mod(ob, m)
    return ob

def apply_mod(ob, m):
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.modifier_apply(modifier=m.name)

def boolean(target, tools, op):
    for t in (tools if isinstance(tools, (list, tuple)) else [tools]):
        m = target.modifiers.new("b", 'BOOLEAN')
        m.operation = op; m.solver = 'EXACT'; m.object = t
        apply_mod(target, m)
        bpy.data.objects.remove(t, do_unlink=True)
    return target

def finish(ob, name):
    ob.name = name
    bm = bmesh.new(); bm.from_mesh(ob.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(ob.data); bm.free()
    return ob


def outline_body(name, pts, z0, z1, r_plan, r_top, r_bot):
    """Extrude a plan outline (list of (x, y), counter-clockwise) and round it
    the same way as box(): vertical edges, then the top and bottom edge loops."""
    bm = bmesh.new()
    a = [bm.verts.new((x, y, z0)) for x, y in pts]
    b = [bm.verts.new((x, y, z1)) for x, y in pts]
    bm.faces.new(list(reversed(a))); bm.faces.new(b)
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((a[i], a[j], b[j], b[i]))
    ed = [e for e in bm.edges if abs(e.verts[0].co.z - e.verts[1].co.z) > 1e-6]
    bmesh.ops.bevel(bm, geom=ed, offset=r_plan, offset_type='OFFSET',
                    segments=10, profile=0.5, affect='EDGES')
    for zz, r, seg in ((z1, r_top, 8), (z0, r_bot, 3)):
        if r > 0:
            ed = [e for e in bm.edges if all(abs(v.co.z - zz) < 1e-6 for v in e.verts)]
            bmesh.ops.bevel(bm, geom=ed, offset=r, offset_type='OFFSET',
                            segments=seg, profile=0.5, affect='EDGES')
    return _link(name, bm)


LEDGE_T = math.tan(math.radians(30))   # ledge faces slope 30 degrees so they print without support

def _uz(wall_y, sign, pts):
    """(u, z) profile -> (y, z); u is the distance into the wall at y=wall_y."""
    return [(wall_y + sign*u, z) for u, z in pts]

def groove(name, x0, x1, wall_y, sign, reach):
    """Undercut in the wall for a lip / catch that reaches `reach` under the ledge."""
    d = reach + LEDGE_FIT
    return prism_x(name, x0, x1, _uz(wall_y, sign, [
        (-0.5, LEDGE_Z - (d + 0.5)*LEDGE_T), (d, LEDGE_Z), (d, PLATE + 0.1), (-0.5, PLATE + 0.1)]))

def tongue(name, x0, x1, wall_y, sign, reach):
    """Lip / catch on the plate's edge matching groove(); its leading corner is chamfered."""
    d = reach + LEDGE_FIT
    zf = lambda u: LEDGE_Z + 0.1 - (d - u)*LEDGE_T
    return prism_x(name, x0, x1, _uz(wall_y, sign, [
        (-0.5, PLATE), (reach - 0.25, PLATE), (reach, PLATE - 0.25), (reach, zf(reach)), (-0.5, zf(-0.5))]))

SNAP_T = math.tan(math.radians(SNAP_ANGLE))

def snap_groove(name, a0, a1, wall, sign, prism=None):
    """Undercut for a snap hook, from a0 to a1 along a wall at `wall` (a wall running along X by
    default; pass prism_y for one running along Y). The ledge's edge at the base is chamfered
    across the hook's whole reach, so a closing hook slides instead of butting."""
    prism = prism or prism_x
    d = SNAP + LEDGE_FIT
    return [prism(name, a0, a1, _uz(wall, sign, [
                (-0.5, SNAP_Z - (d + 0.5)*SNAP_T), (d, SNAP_Z), (d, PLATE + 0.1), (-0.5, PLATE + 0.1)])),
            prism(name + "c", a0, a1, _uz(wall, sign, [
                (-0.5, -0.5), (d + 0.5, -0.5), (-0.5, d + 0.5)]))]

def snap_hook(name, a0, a1, wall, sign, prism=None):
    """Hook on a spring arm's edge, matching snap_groove()."""
    prism = prism or prism_x
    d = SNAP + LEDGE_FIT
    zf = lambda u: SNAP_Z + 0.1 - (d - u)*SNAP_T
    return prism(name, a0, a1, _uz(wall, sign, [
        (-0.5, PLATE), (SNAP - 0.25, PLATE), (SNAP, PLATE - 0.25), (SNAP, zf(SNAP)), (-0.5, zf(-0.5))]))

# hinge lip: (x0, x1, wall y, direction into the wall, reach) - along the battery's outer wall,
# so the side the battery could push on is held along its whole length by a rigid lip
# (board-only case: along the board's other long wall, starting clear of the power-lead slot)
LIP_X = (XS + 2.5, XS + Lb - 2.5) if BATTERY else (LEAD_X[1] + 2.5, Lc - 2.5)
HOLDS = [("lip", LIP_X[0], LIP_X[1], YB1 if BATTERY else Wc/2, BS, LIP)]

# snap hooks on the board's outer wall. Two spring arms run along the plate's edge, joined to
# the plate by a bridge between them; each carries a hook at its free end. The slots behind the
# arms sit under the PCB, well away from the battery.
SNAP_SG = -BS                                        # the snap wall is the board's outer wall, away from the battery
SNAP_Y  = SNAP_SG*Wc/2
ARM_XA  = (BTN_X + BTN_R + 1.5) if BTN else 2.5      # free end of arm 0 (clear of the switch tab)
if ROTATED:                                          # no switch on this wall: the arm starts where the USB-end bar's cut ends
    ARM_XA = PLATE_FIT + END_ARM_W + ARM_SLOT if END_SNAPS else 2.5
ARM_XB  = Lc - 1.8                                   # free end of arm 1 (clear of the plate's corner)
ARM_XM  = (ARM_XA + ARM_XB)/2                        # centre of the bridge
ARM_LEN = (ARM_XB - ARM_XA)/2 - ARM_ROOT/2 - ARM_CUT
SNAPS = [("snap0", ARM_XA + ARM_CUT, ARM_XA + ARM_CUT + SNAP_L),
         ("snap1", ARM_XB - ARM_CUT - SNAP_L, ARM_XB - ARM_CUT)]
assert ARM_LEN >= ARM_MIN_L, "spring arms too short (%.1f mm)" % ARM_LEN
ARM_STRAIN = 1.5*(SNAP + 0.1)*ARM_W/ARM_LEN**2       # peak bending strain while a hook passes its ledge
# rough pull needed on the plate to spring both hooks (2 GPa plastic, friction 0.3)
_a = math.radians(SNAP_ANGLE)
_gain = (math.cos(_a) + 0.3*math.sin(_a))/max(1e-3, math.sin(_a) - 0.3*math.cos(_a))
SNAP_HOLD = 2*_gain*3*2000*(PLATE*ARM_W**3/12)*SNAP/ARM_LEN**3

# snap hooks in the USB end wall, one either side of the USB port. One bar along the plate's USB-end
# edge, joined to the plate at its middle (behind the port); each half is a spring arm with a hook
# at its free end. The wall face is at x = 0 and the hooks reach toward -X.
END_Y1  = Wc/2 - END_TIP                             # free ends of the bar
END_Y0  = max(USB_W/2 + USB_CLR + 0.15, END_Y1 - SNAP_L)   # hooks run from here to the free ends
END_LEN = END_Y1 - END_ROOT/2
END_STRAIN = 1.5*(SNAP + 0.1)*END_ARM_W/END_LEN**2
END_HOLD = 2*_gain*3*2000*(PLATE*END_ARM_W**3/12)*SNAP/END_LEN**3
assert not END_SNAPS or END_LEN >= ARM_MIN_L, "USB-end spring arms too short (%.1f mm)" % END_LEN
assert not (USB_BAR and USB_TAB), "USB_TAB cannot be used with USB_BAR"
assert BATTERY or not END_SNAPS or LEAD_X[0] >= PLATE_FIT + END_ARM_W + ARM_SLOT + 0.5, \
    "power-lead slot too close to the USB-end spring arms"


def _text_bm(txt):
    """The text as an extruded mesh at font size 1, lying in XY."""
    cu = bpy.data.curves.new("txt", 'FONT')
    cu.body = txt
    if os.path.exists(LABEL_FONT):
        cu.font = bpy.data.fonts.load(LABEL_FONT)
    cu.extrude = 0.5
    ob = bpy.data.objects.new("txt", cu)
    bpy.context.collection.objects.link(ob)
    bpy.context.view_layer.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(ob)
    bm = bmesh.new(); bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
    return bm

def text_height(txt):
    """Height of the text at font size 1."""
    bm = _text_bm(txt); ys = [v.co.y for v in bm.verts]; bm.free()
    return max(ys) - min(ys)

def label(name, txt, left, cy, size, depth):
    """The word as a solid to cut from the base face (z=0), reading correctly seen from underneath:
    left to right from the USB end (starting at x = left), tops of the letters toward the button side."""
    bm = _text_bm(txt)
    xs = [v.co.x for v in bm.verts]; ys = [v.co.y for v in bm.verts]
    k = size
    mx, my = min(xs), (max(ys) + min(ys))/2
    for v in bm.verts:
        # turned over about X (y and z flip), so it faces down
        v.co.x = left + (v.co.x - mx)*k
        v.co.y = cy - (v.co.y - my)*k
        v.co.z = depth if v.co.z < 0 else -1.0
    print("label '%s': %.1f x %.1f mm, sunk %.2f mm" % (txt, (max(xs) - min(xs))*k, (max(ys) - min(ys))*k, depth))
    # make the faces point outward: the automatic recalculation alone gets this wrong for some
    # positions, and a cutter that is inside out cuts nothing
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    # ... and then each letter on its own: one letter can still come out inside out while the whole is positive
    todo = set(bm.faces)
    while todo:
        isle, stack = set(), [todo.pop()]
        while stack:
            fc = stack.pop(); isle.add(fc)
            for e in fc.edges:
                for g in e.link_faces:
                    if g in todo:
                        todo.discard(g); stack.append(g)
        vol = 0.0
        for fc in isle:
            c = [v.co for v in fc.verts]
            for i in range(1, len(c) - 1):
                vol += c[0].dot(c[i].cross(c[i + 1]))
        if vol < 0:
            bmesh.ops.reverse_faces(bm, faces=list(isle))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me); bm.free()
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    return ob


# ---------- shell ----------
def shell():
    if ROTATED:
        pts = [(XS - WALL, BY1), (XE1, BY1), (XE1, EY1), (X0, EY1), (X0, BAY_Y), (XS - WALL, BAY_Y)]
    elif BATTERY:
        pts = [(X0, EY0), (XE1, EY0), (XE1, EY1), (XB1, EY1), (XB1, BY1), (X0, BY1)]
    else:
        pts = [(X0, EY0), (XE1, EY0), (XE1, EY1), (X0, EY1)]
    sh = outline_body("sh", pts, 0, H, R_PLAN, R_TOP, R_BOT)
    if BTN and not ROTATED:
        # bump in the wall around the switch body, rounded like the rest of the shell
        g = BTN_R + BTN_WALL
        boolean(sh, box("bump", BTN_X - g, BTN_X + g, -ROW_Y - g, -ROW_Y + 3.0, 0, H, 3.0, R_TOP, R_BOT), 'UNION')
    cuts = [box("ecav", 0, Lc, -Wc/2, Wc/2, -1, Hc, R_CAV)]
    if ROTATED:
        zw = PLATE + PCB_T + WIRE_RISE
        cuts += [box("bcav", XS, Lc, YB0, YB1, -1, Hc + BAT_RECESS, R_CAV),
                 box("strip", XS + R_CAV, Lc - R_CAV, -Wc/2 + 2, YB0 - 2, -1, PLATE),
                 # battery-lead channel, open to the base (the plate closes it): from the battery's near end
                 # along the outside of the switch pocket, then into the board bed beside the USB port
                 box("wch0", CH_X[0], XS + 0.5, CH_Y0, CH_Y1, -1, zw),
                 box("wch1", CH_X[0], CH_X[1], CH_Y0, -Wc/2 + 0.5, -1, zw)]
    elif BATTERY:
        cuts += [box("bcav", 0, Lb, YB0, YB1, -1, Hc + BAT_RECESS, R_CAV),
                 # the plate runs under the partition, so one plate closes both compartments
                 box("strip", R_CAV, Lb - R_CAV, Wc/2 - 2, YB0 + 2, -1, PLATE),
                 # battery-lead gap in the partition, right beside the USB port
                 box("wire", 1.0, WIRE_X1, Wc/2 - 0.5, YB0 + 0.5, PLATE - 0.5, PLATE + PCB_T + WIRE_RISE)]
    else:
        # power-lead slot through the side wall beside the USB port, open to the base
        cuts.append(box("lead", LEAD_X[0], LEAD_X[1], Wc/2 - 0.5, EY1 + 1, -1, PLATE + PCB_T + LEAD_RISE))
    for n, x0, x1, wy, sg, reach in HOLDS:
        cuts.append(groove("g_" + n, x0 - 0.3, x1 + 0.3, wy, sg, reach))
    for n, x0, x1 in SNAPS:
        cuts += snap_groove("g_" + n, x0 - 0.3, x1 + 0.3, SNAP_Y, SNAP_SG)
    if END_SNAPS:
        # (each groove runs out into the USB slot at one end)
        for i, sg in enumerate((-1, 1)):
            y0, y1 = sorted((sg*(END_Y0 - (0.3 if USB_BAR else 0.6)), sg*(END_Y1 + 0.3)))
            cuts += snap_groove("g_end%d" % i, y0, y1, 0.0, -1, prism_y)
    # USB-C opening: the board sits flush against this wall. With USB_BAR the opening stops at the
    # plate's inner face, well below the receptacle, leaving a bar of wall across the base. Without
    # it the opening is a slot that runs down through the base, so the board drops straight in.
    zu = PLATE + PCB_T
    if USB_BAR:
        cuts.append(box("usb", X0 - 2, 1.0, -USB_W/2 - USB_CLR, USB_W/2 + USB_CLR,
                        PLATE, zu + USB_H + USB_CLR, 1.0))
    else:
        cuts.append(bevel(box("usb", X0 - 2, 1.0, -USB_W/2 - USB_CLR, USB_W/2 + USB_CLR,
                              -3.0, zu + USB_H + USB_CLR), 1.0))
    # charging pads either side of the USB port, above the PCB
    for i, s in enumerate((-1, 1)):
        if not BATTERY: break              # nothing to charge in the board-only case
        cuts.append(cyl("pad%d" % i, X0, s*PAD_PITCH/2, PLATE + PAD_Z, PAD_D/2, 2*WALL + 1, 'X'))
    if BTN:
        # switch pocket, open to the base so the board drops in with the switch already soldered on,
        # and the hole the plunger is pressed through
        # (the pocket runs up into the ceiling as far as the switch body needs)
        if BTN_THRU:
            cuts.append(cyl("btn", BTN_X, -ROW_Y, H/2, BTN_R, H + 2))
        else:
            cuts.append(cyl("btn", BTN_X, -ROW_Y, (BTN_POCKET_Z - 1)/2, BTN_R, BTN_POCKET_Z + 1))
            cuts.append(cyl("btnhole", BTN_X + BTN_HOLE_DX, -ROW_Y + BTN_HOLE_DY, (Hc + H)/2, BTN_HOLE_D/2, CEIL + 1))
        # the body's corners reach past the round pocket where it sits over the board: relieve the ceiling there
        if BTN_POCKET_Z > Hc:
            cuts.append(box("btnrelief", max(0.0, BTN_X - BTN_CORNER), BTN_X + BTN_CORNER,
                            -Wc/2, -ROW_Y + BTN_CORNER, Hc - 0.2, BTN_POCKET_Z))
    # thin-ceiling windows over the two on-board LEDs (the switch sits over the left-hand one)
    for i, s in enumerate((-1, 1)):
        if BTN and s < 0: continue
        h = CEIL - LED_SKIN + 0.2
        cuts.append(cyl("led%d" % i, CLR + LED_X, s*LED_Y, Hc - 0.2 + h/2, LED_WIN_D/2, h))
    # channels in the ceiling over both pin rows, for the cut-off header pins
    if PIN_CH > 0:
        cx0, cx1 = CLR + PIN0 - PIN_CH_W/2, CLR + PIN0 + (PIN_HOLES - 1)*PIN_PITCH + PIN_CH_W/2
        for i, s in enumerate((-1, 1)):
            cuts.append(box("pinch%d" % i, max(0.0, cx0), min(Lc, cx1),
                            s*ROW_Y - PIN_CH_W/2, s*ROW_Y + PIN_CH_W/2, Hc - 0.2, Hc + PIN_CH))
    # recess over the chips in the middle of the sensor board, between the clamp ribs
    if CHIP_RECESS > 0:
        cy = ROW_Y - RIB_INSET - RIB_W/2 - 0.3
        cuts.append(box("chips", CLR + CHIP_X0, Lc - 1.0, -cy, cy, Hc - 0.2, Hc + CHIP_RECESS, 1.0))
    boolean(sh, cuts, 'DIFFERENCE')
    # ceiling ribs that clamp the sensor board, just inboard of the pin rows
    rib_z = PLATE + STACK_H + STACK_PLAY
    rx0 = max(CLR + 11.0, BTN_X + max(BTN_R, BTN_CORNER) + 0.2) if BTN else CLR + 11.0
    ribs = [box("rib%d" % i, rx0, CLR + BOARD_L - 1.5,
                s*(ROW_Y - RIB_INSET) - RIB_W/2, s*(ROW_Y - RIB_INSET) + RIB_W/2,
                rib_z, Hc + 0.01) for i, s in enumerate((-1, 1))]
    if GRIP > 0:
        # upright bumps on the side wall opposite the switch, at the height of the board's PCB
        # (a flat pad GRIP_W long with rounded ends, rooted in the wall)
        gz0, gh = PLATE + 0.1, PCB_T + 0.8
        for i, fx in enumerate(GRIP_X):
            ribs.append(box("grip%d" % i, fx*Lc - GRIP_W/2, fx*Lc + GRIP_W/2, BS*(Wc/2 - GRIP), BS*(Wc/2 + 0.6),
                            gz0, gz0 + gh, min(0.3, GRIP*1.5)))
    boolean(sh, ribs, 'UNION')
    return finish(sh, "shell")


# ---------- base plate ----------
def plate(num=None):
    f = PLATE_FIT
    p = box("plate", f, Lc - f, -Wc/2 + f, Wc/2 - f, 0, PLATE, R_CAV - f)
    if ROTATED:
        add = [box("pb", XS + f, Lc - f, YB0 - f, YB1 + f, 0, PLATE, R_CAV - f),
               box("ps", XS + R_CAV + f, Lc - R_CAV - f, -Wc/2 + 2, YB0 - 2, 0, PLATE),
               # covers for the lead channel
               box("pc0", CH_X[0] + f, XS + 0.5 + f, CH_Y0 + f, CH_Y1 - f, 0, PLATE),
               box("pc1", CH_X[0] + f, CH_X[1] - f, CH_Y0 + f, -Wc/2 + 0.5 + f, 0, PLATE)]
    elif BATTERY:
        add = [box("pb", f, Lb - f, YB0 + f, YB1 - f, 0, PLATE, R_CAV - f),
               box("ps", R_CAV + f, Lb - R_CAV - f, Wc/2 - 2, YB0 + 2, 0, PLATE)]
    else:
        # tab that closes the power-lead slot below the leads (set back from the shell's rounded base edge)
        add = [box("leadtab", LEAD_X[0] + USB_TAB_FIT, LEAD_X[1] - USB_TAB_FIT, Wc/2 - 1.0, EY1 - R_BOT, 0, PLATE)]
    for n, x0, x1, wy, sg, reach in HOLDS:
        add.append(tongue("t_" + n, x0, x1, wy, sg, reach))
    for n, x0, x1 in SNAPS:
        add.append(snap_hook("h_" + n, x0, x1, SNAP_Y, SNAP_SG))
    if END_SNAPS:
        for i, sg in enumerate((-1, 1)):
            y0, y1 = sorted((sg*END_Y0, sg*END_Y1))
            add.append(snap_hook("h_end%d" % i, y0, y1, 0.0, -1, prism_y))
    if USB_TAB:
        # tab that fills the USB slot below the board (set back from the shell's rounded base edge)
        ut = USB_W/2 + USB_CLR - USB_TAB_FIT
        if END_SNAPS:
            add.append(box("usbtab", X0 + 0.3, f - 0.35, -ut, ut, 0, PLATE))
            add.append(box("usbneck", f - 0.45, f + 0.2, -END_ROOT/2, END_ROOT/2, 0, PLATE))
        else:
            add.append(box("usbtab", X0 + R_BOT, f + 1.0, -ut, ut, 0, PLATE))
    if BTN:
        # tab that closes the bottom of the switch pocket
        add.append(cyl("tab", BTN_X, -ROW_Y, PLATE/2, BTN_R - f, PLATE))
    boolean(p, add, 'UNION')
    if POCKET > 0:
        x0, x1, y0, y1 = PKT
        if BULGE > 0:
            s = HUMP_SKIN
            boolean(p, box("bulge", x0 - s, x1 + s, y0 - s, y1 + s, -BULGE, PLATE/2,
                           1.5 + s, 0, min(0.7, 0.7*BULGE)), 'UNION')
        boolean(p, box("pocket", x0, x1, y0, y1, PLATE - POCKET, PLATE + 1,
                       1.5, 0, min(0.8, 0.5*POCKET)), 'DIFFERENCE')
    # spring arms: a slot behind each arm and a cut that frees its end
    g = -SNAP_SG                          # direction from the snap wall into the plate
    ey = SNAP_Y + g*f                     # the plate's edge along the snap wall
    sy0, sy1 = ey + g*ARM_W, ey + g*(ARM_W + ARM_SLOT)
    cuts = [box("slot0", ARM_XA, ARM_XM - ARM_ROOT/2, sy0, sy1, -1, PLATE + 1),
            box("slot1", ARM_XM + ARM_ROOT/2, ARM_XB, sy0, sy1, -1, PLATE + 1),
            box("cut0", ARM_XA, ARM_XA + ARM_CUT, ey - g*2, sy1, -1, PLATE + 1),
            box("cut1", ARM_XB - ARM_CUT, ARM_XB, ey - g*2, sy1, -1, PLATE + 1),
            # lever notch in the middle of the far end edge (the end away from the USB port),
            # right through the plate: put a spudger in and twist
            box("pry", Lc - f - PRY_D, Lc + 1.0, -PRY_W/2, PRY_W/2, -1, PLATE + 1, 0.4)]
    if END_SNAPS:
        # the bar along the USB-end edge: a slot behind each half, and a cut that frees each end
        # (the cut takes the plate's corner with it; the board's corner covers the opening)
        ex1 = f + END_ARM_W
        for i, sg in enumerate((-1, 1)):
            y0, y1 = sorted((sg*END_ROOT/2, sg*(Wc/2 + 0.3)))
            cuts.append(box("eslot%d" % i, ex1, ex1 + ARM_SLOT, y0, y1, -1, PLATE + 1))
            y0, y1 = sorted((sg*END_Y1, sg*(Wc/2 + 0.3)))
            cuts.append(box("ecut%d" % i, -2, ex1 + ARM_SLOT, y0, y1, -1, PLATE + 1))
    if BTN and BTN_LEG_RELIEF > 0:
        # step under the switch: from just before its first leg to just past its second, and out over the tab
        half = PIN_PITCH*(BTN_PINS[1] - BTN_PINS[0])/2
        lx0 = BTN_X - half - 0.6
        lx1 = min(BTN_X + half + 1.0, ARM_XA - 0.4)
        cuts.append(box("legs", lx0, lx1, -ROW_Y - BTN_R - 1, -ROW_Y + 1.4, PLATE - BTN_LEG_RELIEF, PLATE + 1))
    boolean(p, cuts, 'DIFFERENCE')
    if num is not None:
        txt = LABEL_NUM % num
        word_size = LABEL_SIZE*text_height("0")/text_height("x")
        lab = [label("label", LABEL, LABEL_LEFT, LABEL_Y, word_size, LABEL_DEPTH)]
        if BATTERY:
            lab.append(label("number", txt, XS + 3.0 if ROTATED else LABEL_LEFT, (YB0 + YB1)/2, LABEL_SIZE, LABEL_DEPTH))
        v0 = mesh_report(p)[2]
        want = sum(mesh_report(t)[2] for t in lab)*LABEL_DEPTH/(LABEL_DEPTH + 1.0)
        boolean(p, lab, 'DIFFERENCE')
        assert abs(v0 - mesh_report(p)[2] - want) < 0.05*want, "label %s was not cut cleanly" % txt
        return finish(p, "plate_" + LABEL + txt)
    return finish(p, "plate")


# ---------- button guard ring ----------
def ring():
    """Glued to the case top around the switch pocket (built in the case frame). The flange is cut
    short on the USB side so it clears the dock, and on the outer side where the case top rounds off."""
    z0, z1 = H, H + RING_H
    r = box("ring", BTN_X - BTN_R - BTN_WALL, BTN_X + RING_R, -ROW_Y - BTN_R - 0.4, -ROW_Y + RING_R,
            z0, z1, 2.5, min(0.5, 0.6*RING_H), 0)
    if RING_SPIGOT > 0:
        boolean(r, cyl("collar", BTN_X, -ROW_Y, z0 - RING_SPIGOT/2 + 0.05, BTN_R - RING_FIT, RING_SPIGOT + 0.1), 'UNION')
    boolean(r, cyl("rhole", BTN_X, -ROW_Y, z0, BTN_HOLE_D/2, 2*(RING_H + RING_SPIGOT) + 2), 'DIFFERENCE')
    return finish(r, "button_ring")


# ---------- dock ----------
def dock():
    """Built in the case frame (USB end down = -X), then rotated so the
    slots open upward. Slots are stacked along the case's Z (thickness)."""
    pitch = H + 2*DOCK_CLR + DOCK_WALL
    fx0 = X0 - DOCK_FLOOR                  # floor bottom
    fx1 = X0                               # floor top = case end face
    zlo = -DOCK_WALL - DOCK_CLR
    zhi = (DOCK_SLOTS-1)*pitch + H + DOCK_CLR + DOCK_WALL
    # width of the case's USB end (rotated: the board section and the filled corner only)
    dy0, dy1 = (BAY_Y, EY1) if ROTATED else (EY0, BY1)
    body = box("dk", fx0, fx1 + DOCK_D, dy0 - DOCK_CLR - DOCK_WALL, dy1 + DOCK_CLR + DOCK_WALL,
               zlo, zhi, 0, 0, 0)
    cuts = []
    for k in range(DOCK_SLOTS):
        z0 = k*pitch
        cuts.append(box("slot%d" % k, fx1, fx1 + DOCK_D + 1,
                        dy0 - DOCK_CLR, dy1 + DOCK_CLR, z0 - DOCK_CLR, z0 + H + DOCK_CLR))
        for i, s in enumerate((-1, 1)):
            cuts.append(cyl("pogo%d_%d" % (k, i), fx0 + DOCK_FLOOR/2, s*PAD_PITCH/2,
                            z0 + PLATE + PAD_Z, POGO_D/2, DOCK_FLOOR + 2, 'X'))
    # wiring grooves on the underside, one per polarity, running through all slots
    for i, s in enumerate((-1, 1)):
        cuts.append(box("groove%d" % i, fx0 - 1, fx0 + 1.2, s*PAD_PITCH/2 - 0.8, s*PAD_PITCH/2 + 0.8,
                        zlo - 1, zhi + 1))
    boolean(body, cuts, 'DIFFERENCE')
    # retention ribs on the slot faces (small interference)
    ribs = []
    for k in range(DOCK_SLOTS):
        z0 = k*pitch
        for j, yc in enumerate((-Wc/4, Wc/4, (BAY_Y + EY0)/2 if ROTATED else (YB0 + YB1)/2)):
            ribs.append(box("r%d_%d" % (k, j), fx1, fx1 + DOCK_D, yc - 0.4, yc + 0.4,
                            z0 + H + DOCK_CLR - 0.45, z0 + H + DOCK_CLR + 0.01))
    boolean(body, ribs, 'UNION')
    # stand the dock on its floor: rotate so -X becomes -Z
    body.rotation_euler = (0, -math.pi/2, 0)
    body.location = (0, 0, 0)
    apply_tf(body)
    finish(body, "dock")
    mz = min((v.co.z for v in body.data.vertices))
    for v in body.data.vertices: v.co.z -= mz
    return body


# ---------- build + export ----------
def mesh_report(ob):
    bm = bmesh.new(); bm.from_mesh(ob.data)
    nm = sum(1 for e in bm.edges if not e.is_manifold)
    xs = [v.co for v in bm.verts]
    dims = [max(c[i] for c in xs) - min(c[i] for c in xs) for i in range(3)]
    vol = bm.calc_volume()
    bm.free()
    return nm, dims, vol

def build(export=True):
    reset()
    parts = [shell(), plate()] + ([dock()] if BATTERY else [])
    if BTN_RING:
        parts.append(ring())
    if export:
        if BTN_RING:
            # the ring prints top face down, collar up
            rg = parts[3]
            rg.rotation_euler = (math.pi, 0, 0); apply_tf(rg)
            mz = min(v.co.z for v in rg.data.vertices)
            for v in rg.data.vertices: v.co.z -= mz
        # the plate prints inner face down, so the lip and catches need no support
        # (plate.stl is the blank one; then one numbered plate per puc)
        pls = [parts[1]] + ([plate(n) for n in range(PUCS[0], PUCS[-1] + 1)] if LABEL else [])
        for pl in pls:
            pl.rotation_euler = (math.pi, 0, 0); apply_tf(pl)
            for v in pl.data.vertices: v.co.z += PLATE
        os.makedirs(OUT_DIR, exist_ok=True)
        for ob in parts + pls[1:]:
            bpy.ops.object.select_all(action='DESELECT')
            ob.select_set(True)
            bpy.context.view_layer.objects.active = ob
            bpy.ops.wm.stl_export(filepath=os.path.join(OUT_DIR, ob.name + SUFFIX + ".stl"),
                                  export_selected_objects=True, global_scale=1.0)
    print("pin channels %.2f mm deep, %.2f mm of ceiling left over them; stubs up to %.2f mm fit"
          % (PIN_CH, CEIL - PIN_CH, D_CAV - STACK_H + CEIL - PIN_SKIN - PIN_CLR))
    if BTN:
        print("button tip %.2f mm %s the top surface; wall bump %.2f mm; dock depth %.2f mm"
              % (abs(BTN_RECESS), "below" if BTN_RECESS >= 0 else "ABOVE", BTN_BUMP, DOCK_D))
    print("cavity %.2f mm deep: %.2f mm between the sensor board and the ceiling, %.2f mm in the chip recess; "
          "ceiling %.2f mm; shell %.2f mm tall" % (D_CAV, D_CAV - STACK_H, D_CAV - STACK_H + CHIP_RECESS, CEIL, H))
    print("spring arms %.1f mm long, peak strain %.1f %% (keep under ~2 %% for PLA, ~4 %% for PETG); "
          "hooks let go at roughly %.0f N" % (ARM_LEN, 100*ARM_STRAIN, SNAP_HOLD))
    if END_SNAPS:
        print("USB-end spring arms %.1f mm long, peak strain %.1f %%; hooks let go at roughly %.0f N"
              % (END_LEN, 100*END_STRAIN, END_HOLD))
    if BTN:
        if BTN_RING:
            print("guard ring %.2f mm thick, collar %.2f mm: plunger tip %.2f mm below the ring's top"
                  % (RING_H, RING_SPIGOT, RING_H + BTN_RECESS))
        print("switch pocket: %s; ceiling left over the body's corners: %.2f mm"
              % ("open through the top" if BTN_THRU else "skinned, plunger hole %.1f mm" % BTN_HOLE_D, H - BTN_POCKET_Z))
    for ob in parts:
        nm, d, vol = mesh_report(ob)
        print("%-11s %5.1f x %5.1f x %5.1f mm   %6.0f mm3   non-manifold edges: %d" % (ob.name, *d, vol, nm))
    return parts

if __name__ == "__main__":
    build()
