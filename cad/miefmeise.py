"""Miefmeise – parametric enclosure, lid, bird and SKÅDIS adapter.

Hardware: MG90S servo, Sensirion SCD30 CO2 sensor and either a Raspberry Pi Pico W
(mounted in the lid) or an ESP32 DevKit V1 (30 pin, mounted on the front plate).

All dimensions in mm. Assembly coordinates: front face at z = 0, viewed from the front,
x to the right, y up, servo shaft at the origin.

Usage:
    python3 miefmeise.py                      # all boards, all parts -> ../stl
    python3 miefmeise.py --board pico-w       # only the Pico W variant (+ common parts)
    python3 miefmeise.py --res 0.2 --res-bird 0.1 --preview
"""
import argparse, os, time
import numpy as np
from sdf import *

RES, RESB = 0.3, 0.15          # grid resolution enclosure / bird (overridden by CLI)

# ---------------- Enclosure ----------------
W      = 84.0    # outer width
R_OUT  = 6.5     # outer corner radius
WALL   = 1.7     # wall thickness
FRONT  = 3.0     # front plate
DEPTH  = 36.0    # depth of the shell (without lid)
LID    = 3.0     # lid thickness
EDGE   = 2.0     # outer edge rounding
FIT    = 0.15    # clearance snap tab <-> wall
SNAP_H = 8.0     # height of the snap tabs on the lid
SNAP_T = 1.2     # thickness of the snap tabs
SNAP_Z = 5.5     # height of the snap bump above the inner lid face
SNAP_P = 0.5     # bump protrudes this much (overlap = SNAP_P - FIT)
GROOVE = 0.7     # depth of the snap groove in the shell wall
EAVE   = 10.0    # height of the eaves above the servo shaft (outside)
ROOF   = 45.0    # roof pitch in degrees
KERB_X = -10.5   # pry notch at the bottom (to open the lid)

# IKEA SKÅDIS: slots 5 x 15 mm on a 40 mm grid, board 5 mm
SK_BOARD = 5.3   # board thickness + clearance
SK_W     = 4.4   # hook width (slot 5 mm)
SK_NECK  = 4.5   # hook neck height (rests on the lower slot edge)
SK_LIP   = 8.0   # lip reaches this far down behind the board
SK_LIP_T = 3.0   # lip thickness
SK_DX    = 20.0  # hooks at x = ±20 (40 mm pitch)
SK_YH    = 11.5  # lower edge of the hook neck (enclosure y)
SK_PLATE = 3.0   # adapter plate
DT_W, DT_D, DT_S, DT_C = 9.6, 3.3, 1.5, 0.2   # dovetail: width, depth, undercut, clearance
DT_TOP   = 20.0  # groove ends here (end stop)

# ---------------- MG90S (shaft at origin, body pointing down) ----------------
S_LEN, S_WID = 22.8, 12.2       # body
S_SHAFT_OFF  = 6.1              # shaft from body end
S_HOLE_SPAN  = 27.5             # distance of the mounting holes
S_TOP_TO_TAB = 4.1              # body top to top of the mounting tabs
S_CLR        = 0.3
S_RECESS     = 1.5              # body sinks this deep into the front plate
TOWER_R      = 6.4              # hole for the gear tower

# ---------------- Screws: M2 x 5 self-tapping, pan head ----------------
PILOT_R    = 0.8                # pilot hole (1.6 mm) for M2 self-tapping screws
PILOT_SKIN = 1.0                # material left in front of a pilot hole (front stays closed)

# ---------------- Raspberry Pi Pico W (in the lid, centred) ----------------
# Component side (with the USB socket) faces the lid, pin headers point forward
# (left and right of the servo). Micro-USB points down.
P_W, P_L    = 21.0, 51.0        # board
P_T         = 1.0               # board thickness
P_HOLE_DX   = 11.4              # hole spacing across
P_HOLE_IN   = 2.0               # hole centre from short edge (47 mm lengthwise)
P_XC        = 0.0               # board centre x
P_STANDOFF  = 7.0               # component side <-> inner lid face
P_PILOT_D   = 5.0               # pilot depth from the board
P_STAND_R   = 1.8               # slim: the USB socket sits between the lower holes
P_USB_OVER  = 1.3               # USB socket overhangs the board edge
P_USB_GAP   = P_USB_OVER + 0.2  # board edge <-> inner wall
P_USB_H     = 1.3               # socket centre above the board
P_USB_HOLE  = (8.2, 3.2)        # hole for the metal part of the plug (w x h)
P_USB_POCKET= (11.5, 7.5)       # pocket outside for the plug body

# ---------------- ESP32 DevKit V1, 30 pin (on the front plate, right of the servo) ----------------
# Component side faces the front, pins point back. USB-C/Micro-USB points down.
E_W, E_L    = 28.2, 51.8        # board
E_X0        = 7.0               # left board edge
E_HOLE_IN   = 2.2               # hole centre from board edges
E_STANDOFF  = 5.0               # board <-> front plate
E_STAND_R   = 2.1
E_USB_GAP   = 0.3               # board edge <-> inner wall
E_USB_H     = 1.65              # socket centre above the board
E_USB_HOLE  = (9.8, 4.0)
E_USB_POCKET= (13.0, 7.5)

USB_SKIN    = 1.2               # wall left at the USB hole

# ---------------- Sensirion SCD30, 35 x 23 x 7 mm ----------------
# Component side (with the SHT31) faces the front, pin header points back.
# Seen from the front: pin row on the right (towards the servo), pin 1 at the bottom.
# Hole positions in board coordinates (u from pin edge, v from pin end).
C_W, C_L    = 23.0, 35.0
C_T         = 1.6
C_XR        = -14.0             # x of the pin edge
C_YB        = -25.0             # y of the edge at the pin-1 end
C_HOLES     = [(4.4, 1.4), (21.3, 33.1)]   # mounting holes (diagonal)
C_PADS      = [(21.8, 1.2)]                # extra support without screw
C_STANDOFF  = 7.0               # board <-> front plate (the optical cell needs < 5.5)
C_TIP_R     = 1.3               # slim post tip (small parts next to the holes)
C_TIP_H     = 2.0
C_STAND_R   = 2.0
VENT_D      = 2.0               # vent hole diameter
VENT_P      = 3.6               # vent hole pitch

# ---------------- Servo horn (single arm, as supplied) ----------------
H_HUB_R    = 3.75   # hub below the arm (radius)
H_TOP_R    = 4.0    # hub head / arm root (radius)
H_ARM_T    = 1.8    # arm thickness
H_STEP     = 2.0    # hub head stands proud of the arm
H_ARM_W0   = 6.4    # arm width at the hub
H_ARM_W1   = 4.2    # arm width at the tip
H_ARM_L    = 18.0   # hub centre to centre of the tip rounding (~20 mm overall)
H_CLR      = 0.1    # clearance (press fit)
COLLAR_H   = 2.0    # collar around the hub
COLLAR_W   = 1.8
# --------------------------------------------------------------------

HALF = W/2
HI = HALF - WALL
Z_BACK = -DEPTH; Z_LID = -DEPTH - LID
S_CY = -(S_LEN/2 - S_SHAFT_OFF)
P_Y0 = -HI + P_USB_GAP                  # lower board edge Pico W
P_FRONT = Z_BACK + P_STANDOFF           # component side Pico W (faces the lid)
E_Y0 = -HI + E_USB_GAP
E_FRONT = -FRONT - E_STANDOFF           # component side ESP32 (faces the front)
C_FRONT = -FRONT - C_STANDOFF           # component side SCD30
C_X0, C_X1, C_Y0, C_Y1 = C_XR - C_W, C_XR, C_YB, C_YB + C_L
BOARDS = ('pico-w', 'esp32')

def c2xy(u, v):
    """SCD30 board coordinates -> enclosure (rotated by 180°)"""
    return C_XR - u, C_YB + v

def offset_convex(P, d):
    """offset a convex polygon (counter-clockwise) outwards by d"""
    P = np.asarray(P, float); n = len(P); lines = []
    for i in range(n):
        a, b = P[i], P[(i+1) % n]; t = (b-a)/np.linalg.norm(b-a); nrm = np.array([t[1], -t[0]])
        lines.append((a+nrm*d, t))
    out = []
    for i in range(n):
        (p1, t1), (p2, t2) = lines[i-1], lines[i]
        A = np.array([t1, -t2]).T; s_ = np.linalg.solve(A, p2-p1); out.append(p1+t1*s_[0])
    return out

def polygon_pts(px, py, pts):
    class _G: pass
    gg = _G(); gg.X = px; gg.Y = py
    return polygon(gg, pts)

APEX = EAVE + HALF*np.tan(np.radians(ROOF))
HOUSE = [(-HALF,-HALF), (HALF,-HALF), (HALF,EAVE), (0,APEX), (-HALF,EAVE)]
HOUSE_CORE = offset_convex(HOUSE, -R_OUT)
YMAX = APEX + 1

def outline(g, inset):
    """bird house outline, inset by `inset`, rounded corners"""
    return polygon(g, HOUSE_CORE) - (R_OUT - inset)

def snap_sel(g, grow=0.0):
    """regions with snap tabs: left, right, 2x bottom, both roof slopes"""
    X, Y = g.X, g.Y
    return U(I(X+30, np.abs(Y+5)-10-grow),
             I(30-X, np.abs(Y+5)-10-grow),
             I(Y+30, np.abs(X+25)-9-grow),
             I(Y+30, np.abs(X-20)-8-grow),
             I(20-Y, np.abs(np.abs(X)-18)-10-grow))

def body_full(g):
    return ext(g, outline(g,EDGE), Z_LID+EDGE, -EDGE) - EDGE

def board_pts(board):
    if board == 'pico-w':
        return [(P_XC+dx, P_Y0+dy) for dx in (-P_HOLE_DX/2, P_HOLE_DX/2) for dy in (P_HOLE_IN, P_L-P_HOLE_IN)]
    return [(x, y) for x in (E_X0+E_HOLE_IN, E_X0+E_W-E_HOLE_IN) for y in (E_Y0+E_HOLE_IN, E_Y0+E_L-E_HOLE_IN)]

def shell(board):
    g = Grid((-HALF-1,HALF+1), (-HALF-1,YMAX), (Z_BACK-0.6,0.6), RES)
    s = I(body_full(g), -(g.Z-Z_BACK)+0*g.X[:,:,None])
    s = D(s, ext(g, outline(g,WALL), Z_BACK-1, -FRONT))
    # snap groove for the lid's snap tabs
    gr2 = I(-outline(g,WALL), outline(g,WALL-GROOVE), snap_sel(g,1.0))
    zc = Z_BACK + SNAP_Z
    s = D(s, ext(g, gr2, zc-1.0, zc+1.0))
    # servo (body pointing down), posts at the mounting tabs
    sbox = rbox(g, 0, S_CY, S_WID/2+S_CLR, S_LEN/2+S_CLR, 0.5)
    tab_z = -(FRONT - S_RECESS) - S_TOP_TO_TAB
    hy = [S_CY-S_HOLE_SPAN/2, S_CY+S_HOLE_SPAN/2]
    posts = D(U(*[circle(g,0,y,3.4) for y in hy]), sbox)
    s = U(s, ext(g, posts, tab_z, -FRONT+0.01))
    s = D(s, ext(g, U(*[circle(g,0,y,0.85) for y in hy]), tab_z-1, -0.8))
    s = D(s, ext(g, sbox, -FRONT-1, -FRONT+S_RECESS))
    s = D(s, ext(g, U(circle(g,0,0,TOWER_R), circle(g,0,-6.3,3.2)), -FRONT-1, 1))
    # SCD30: 2 screw posts + 1 support, each with a slim tip
    cp = [c2xy(*h) for h in C_HOLES]; allp = cp + [c2xy(*h) for h in C_PADS]
    s = U(s, ext(g, U(*[circle(g,x,y,C_STAND_R) for x,y in allp]), C_FRONT+C_TIP_H, -FRONT+0.01))
    s = U(s, ext(g, U(*[circle(g,x,y,C_TIP_R) for x,y in allp]), C_FRONT, -FRONT+0.01))
    s = D(s, ext(g, U(*[circle(g,x,y,PILOT_R) for x,y in cp]), C_FRONT-1, -PILOT_SKIN))
    # ESP32: standoffs on the front plate
    if board == 'esp32':
        pts = board_pts(board)
        s = U(s, ext(g, U(*[circle(g,x,y,E_STAND_R) for x,y in pts]), E_FRONT, -FRONT+0.01))
        s = D(s, ext(g, U(*[circle(g,x,y,PILOT_R) for x,y in pts]), E_FRONT-1, -PILOT_SKIN))
    # air inlet 1: hex hole grid in the front plate in front of the sensor
    def hexholes(x0, x1, y0, y1, keep):
        out = []; row = 0; y = y0
        while y <= y1+1e-6:
            x = x0 + (VENT_P/2 if row % 2 else 0)
            while x <= x1+1e-6:
                if all(np.hypot(x-px, y-py) > keep for px, py in allp): out.append((x, y))
                x += VENT_P
            y += VENT_P*np.sqrt(3)/2; row += 1
        return out
    m = 2.5
    fh = hexholes(C_X0+m, C_X1-m, C_Y0+m, C_Y1-m, C_STAND_R+VENT_D/2+0.8)
    s = D(s, ext(g, U(*[circle(g,x,y,VENT_D/2) for x,y in fh]), -FRONT-1, 1))
    # air inlet 2: rows of holes in the left side wall (space in front of the sensor)
    Xb = g.X[:,:,None]+0*g.Z; Yb = g.Y[:,:,None]+0*g.Z; Zb = g.Z+0*g.X[:,:,None]
    side = []
    for i, zc in enumerate([-FRONT-1.9, -FRONT-5.0]):
        y = C_Y0 + 3 + (VENT_P/2 if i % 2 else 0)
        while y <= C_Y1 - 3:
            side.append(I(np.hypot(Yb-y, Zb-zc)-VENT_D/2, np.abs(Xb+HALF)-WALL-1))
            y += VENT_P
    s = D(s, U(*side))
    # USB pointing down: pocket outside + small hole through the remaining wall
    if board == 'pico-w':
        ux, uz, uhole, upock = P_XC, P_FRONT - P_USB_H, P_USB_HOLE, P_USB_POCKET
    else:
        ux, uz, uhole, upock = E_X0 + E_W/2, E_FRONT + E_USB_H, E_USB_HOLE, E_USB_POCKET
    def stadium_xz(w, h):
        r = h/2; qx = np.abs(Xb-ux)-(w/2-r); qz = np.abs(Zb-uz)
        return np.hypot(np.maximum(qx,0), qz) - r
    ybot = -HALF
    pocket = I(stadium_xz(*upock), np.abs(Yb-(ybot+(WALL-USB_SKIN)/2-0.5))-((WALL-USB_SKIN)/2+0.5))
    hole   = I(stadium_xz(*uhole), np.abs(Yb-(ybot+WALL/2))-(WALL/2+1))
    s = D(s, pocket, hole)
    # pry notch at the bottom (between USB pocket and snap tab)
    s = D(s, ext(g, rbox(g,KERB_X,-HALF,4,WALL+1), Z_BACK-1, Z_BACK+1.5))
    return g, s

def lid(board, keyhole=True, skadis=False):
    ztop = max(Z_BACK+SNAP_H, P_FRONT if board == 'pico-w' else -1e9)
    g = Grid((-HALF-1,HALF+1), (-HALF-1,YMAX), (Z_LID-0.6, ztop+0.6), RES)
    s = I(body_full(g), (g.Z-Z_BACK)+0*g.X[:,:,None])
    # snap tabs with bump (ramped on both sides -> can be opened again)
    ring = D(outline(g,WALL+FIT), outline(g,WALL+FIT+SNAP_T))
    sel = snap_sel(g)
    s = U(s, ext(g, I(ring, sel), Z_BACK-0.01, Z_BACK+SNAP_H))
    o = outline(g,WALL+FIT)[:,:,None]                 # >0: outside the tab face
    zc = Z_BACK + SNAP_Z
    s = U(s, I(o-SNAP_P, -o-0.3, np.abs(g.Z-zc)-0.9+o*1.2, sel[:,:,None]+0*g.Z))
    pilot = None
    if board == 'pico-w':
        # Pico W: 4 standoffs with pilot holes
        pts = board_pts(board)
        s = U(s, ext(g, U(*[circle(g,x,y,P_STAND_R) for x,y in pts]), Z_BACK-0.01, P_FRONT))
        pilot = ext(g, U(*[circle(g,x,y,PILOT_R) for x,y in pts]), P_FRONT-P_PILOT_D, P_FRONT+1)
    if skadis:
        # dovetail groove for the SKÅDIS adapter (open at the bottom, end stop at the top)
        X3 = g.X[:,:,None]+0*g.Z; Z3 = g.Z+0*g.X[:,:,None]; Y3 = g.Y[:,:,None]+0*g.Z
        s = U(s, ext(g, rbox(g,0,(-HI+FIT+DT_TOP+2)/2,7.25,(HI-FIT+DT_TOP+2)/2-0.05,1.0), Z_BACK-0.01, Z_BACK+2.5))
        groove = I(polygon_pts(X3, Z3, [(-DT_W/2-DT_C, Z_LID-1), (DT_W/2+DT_C, Z_LID-1), (DT_W/2+DT_C, Z_LID),
                                        (DT_W/2+DT_C+DT_S, Z_LID+DT_D+DT_C), (-DT_W/2-DT_C, Z_LID+DT_D+DT_C)]),
                   Y3-DT_TOP)
        s = D(s, groove)
    if pilot is not None:
        s = D(s, pilot)
    if keyhole:
        # keyhole for wall mounting
        kx, ky = 0, 20
        s = U(s, ext(g, rbox(g,kx,ky+4,8,11,2), Z_BACK-0.01, Z_BACK+4))
        s = D(s, ext(g, circle(g,kx,ky,4.5), Z_LID-1, Z_BACK+5))
        slot = U(rbox(g,kx,ky+4,2.25,4), circle(g,kx,ky+8,2.25))
        s = D(s, ext(g, slot, Z_LID-1, Z_BACK+0.5))
        s = D(s, ext(g, U(rbox(g,kx,ky+4,4.5,4), circle(g,kx,ky+8,4.5)), Z_BACK-0.01, Z_BACK+2.5))
    return g, s

def skadis_adapter():
    g = Grid((-26,26), (-HALF-1,DT_TOP+2), (Z_LID-SK_PLATE-SK_BOARD-SK_LIP_T-1, Z_LID+DT_D+1), RES/1.5)
    X3 = g.X[:,:,None]+0*g.Z; Y3 = g.Y[:,:,None]+0*g.Z; Z3 = g.Z+0*g.X[:,:,None]
    zp = Z_LID - SK_PLATE                      # back of the adapter plate = front of the SKÅDIS board
    ybot, ytop = -HALF, DT_TOP - 0.4
    plate = ext(g, rbox(g,0,(ybot+ytop)/2,23,(ytop-ybot)/2,3), zp, Z_LID+0.01)
    rail = I(polygon_pts(X3, Z3, [(-DT_W/2, Z_LID-0.5), (DT_W/2, Z_LID-0.5), (DT_W/2+DT_S, Z_LID+DT_D), (-DT_W/2, Z_LID+DT_D)]),
             np.abs(Y3-(ybot+ytop)/2)-(ytop-ybot)/2)
    s = U(plate, rail)
    hooks = []
    for x in (-SK_DX, SK_DX):
        neck = ext(g, rbox(g,x,SK_YH+SK_NECK/2,SK_W/2,SK_NECK/2,0.4), zp-SK_BOARD, zp+0.01)
        lip  = ext(g, rbox(g,x,SK_YH+(SK_NECK-SK_LIP)/2,SK_W/2,(SK_NECK+SK_LIP)/2,0.6), zp-SK_BOARD-SK_LIP_T, zp-SK_BOARD+0.01)
        peg  = ext(g, rbox(g,x,SK_YH-40+2.5,SK_W/2,2.0,0.4), zp-4.0, zp+0.01)
        hooks += [neck, lip, peg]
    return g, U(s, *hooks)

def bird():
    T = 6.0; RE = 1.0
    g = Grid((-36,30), (-12,66), (-COLLAR_H-0.6,T+0.6), RESB)
    hub  = circle(g,0,0,10)
    leg  = polygon(g, [(-6,0),(6,0),(3.8,24),(-3.8,24)])
    bod  = ellipse(g,-1,36,16,14)
    head = circle(g,8.5,50,10)
    beak = polygon(g, [(16.5,54.5),(26,50.5),(16.5,46.5)])
    tail = polygon(g, [(-8,44),(-21,61),(-29.5,57),(-17,32)])
    shp = smin(bod,head,4); shp = smin(shp,tail,4); shp = smin(shp,beak,1.5)
    shp = smin(shp,leg,3);  shp = smin(shp,hub,2)
    v = ext(g, shp + RE, -5, T-RE) - RE
    v = I(v, -g.Z+0*g.X[:,:,None])
    v = U(v, ext(g, circle(g,0,0,H_HUB_R+H_CLR+COLLAR_W), -COLLAR_H, 0.5))     # collar around the hub
    v = D(v, ext(g, circle(g,11.5,52.5,1.7), -1, T+1))                        # eye
    v = D(v, ext(g, np.abs(ellipse(g,-4,33,10,6.8,25))-0.55, T-1.0, T+1))     # wing
    # pocket for the servo horn: arm (arm thickness deep) + hub head (deeper)
    c = H_CLR
    arm = U(polygon(g, [(-H_ARM_W0/2-c,0),(H_ARM_W0/2+c,0),(H_ARM_W1/2+c,H_ARM_L),(-H_ARM_W1/2-c,H_ARM_L)]),
            circle(g,0,H_ARM_L,H_ARM_W1/2+c), circle(g,0,0,H_TOP_R+c))
    v = D(v, ext(g, arm, -COLLAR_H-1, H_ARM_T))
    v = D(v, ext(g, U(circle(g,0,0,H_TOP_R+c), rbox(g,0,3.5,H_ARM_W0/2+c,3.5)), -1, H_ARM_T+H_STEP))
    v = D(v, ext(g, circle(g,0,0,H_HUB_R+c), -COLLAR_H-1, 0.1))
    v = D(v, ext(g, circle(g,0,0,2.6), -COLLAR_H-1, T+1))                     # screw access
    return g, v

# print orientation of each part
TF_LID   = lambda p: p + np.array([0,0,DEPTH+LID], np.float32)                 # outer face on the bed
TF_SHELL = lambda p: p*np.array([1,-1,-1], np.float32)                         # front face on the bed
TF_BIRD  = lambda p: p*np.array([-1,1,-1], np.float32) + np.array([0,0,6.0], np.float32)
TF_SKAD  = lambda p: np.stack([p[:,1], p[:,2], p[:,0]+23], 1).astype(np.float32)  # on its side

def parts(boards):
    out = [('common/miefmeise-bird', bird, TF_BIRD),
           ('common/miefmeise-skadis-adapter', skadis_adapter, TF_SKAD)]
    for b in boards:
        out += [(f'{b}/miefmeise-{b}-shell', lambda b=b: shell(b), TF_SHELL),
                (f'{b}/miefmeise-{b}-lid', lambda b=b: lid(b), TF_LID),
                (f'{b}/miefmeise-{b}-lid-skadis', lambda b=b: lid(b, keyhole=False, skadis=True), TF_LID)]
    return out

def preview(vols, path):
    """front view and inside view (height maps) of shell + lid for each board"""
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    boards = [k.split('/')[0] for k in vols if k.endswith('-shell')]
    fig, ax = plt.subplots(len(boards), 3, figsize=(15, 5.2*len(boards)), squeeze=False)
    for i, b in enumerate(boards):
        for j, (key, title, fromtop) in enumerate([(f'{b}/miefmeise-{b}-shell', 'shell – front', True),
                                                   (f'{b}/miefmeise-{b}-shell', 'shell – inside', False),
                                                   (f'{b}/miefmeise-{b}-lid', 'lid – inside', True)]):
            g, v = vols[key]; occ = v < 0
            idx = np.argmax(occ[:,:,::-1] if fromtop else occ, axis=2)
            h = (g.z[::-1][idx] if fromtop else g.z[idx]).astype(float); h[~occ.any(2)] = np.nan
            gx, gy = np.gradient(np.nan_to_num(h, nan=np.nanmin(h)), g.res)
            sh = np.clip(0.6+0.4*(-gx*0.6+gy*0.6)/np.sqrt(1+gx**2+gy**2), 0, 1); sh[np.isnan(h)] = 1
            a = ax[i][j]; a.imshow(sh.T, origin='lower', cmap='gray', vmin=0, vmax=1,
                                   extent=[g.x[0], g.x[-1], g.y[0], g.y[-1]])
            a.set_title(f'{b}: {title}'); a.set_xticks([]); a.set_yticks([])
    plt.tight_layout(); plt.savefig(path, dpi=70); plt.close(fig)

if __name__ == '__main__':
    ap = argparse.ArgumentParser(description='Generate the Miefmeise STL files')
    ap.add_argument('--board', choices=BOARDS + ('all',), default='all')
    ap.add_argument('--res', type=float, default=RES, help='grid resolution of enclosure parts (mm)')
    ap.add_argument('--res-bird', type=float, default=RESB, help='grid resolution of the bird (mm)')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'stl'))
    ap.add_argument('--preview', action='store_true', help='also write docs/preview.png')
    a = ap.parse_args()
    RES, RESB = a.res, a.res_bird
    boards = BOARDS if a.board == 'all' else (a.board,)
    vols = {}
    for name, fn, tf in parts(boards):
        t = time.time(); g, vol = fn()
        if a.preview: vols[name] = (g, vol)
        v, f = mesh(g, vol); v = tf(v)
        path = os.path.join(a.out, name + '.stl'); os.makedirs(os.path.dirname(path), exist_ok=True)
        write_stl(path, v, f)
        print(f'{name:40s} {len(f):7d} tris {volume(v,f)/1000:5.1f} cm3 {time.time()-t:4.0f}s '
              f'size {np.round(v.max(0)-v.min(0),1)}')
    if a.preview:
        p = os.path.join(a.out, '..', 'docs', 'preview.png'); os.makedirs(os.path.dirname(p), exist_ok=True)
        preview(vols, p); print('preview ->', os.path.normpath(p))
