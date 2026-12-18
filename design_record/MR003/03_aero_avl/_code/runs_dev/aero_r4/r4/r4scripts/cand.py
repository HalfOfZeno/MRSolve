"""FW r4 candidates: geometry from a polar4 entry -> fw4.Wing -> rows + ground law -> FWd dict; static on car (d1) (map read at hF 45 / hR 45)."""
import sys, json, numpy as np
sys.path.insert(0, '/home/claude/aero_r4'); sys.path.insert(0, '/home/claude/aero2/tc')
import fw4, familyB as FB, package as PK, mapgen as MG
MAIN = fw4.scale(json.load(open('/home/claude/aero2/tc/fw_main_pol.json'))[0], 1.25)    # r3 centre (main-only, ncrit 5 as r3)
XLE_C3, LOW_C3 = -0.8191573, 0.090                                                      # r3 main LE / low point (CAD), kept for the centre
def raise_(X): return 0.010 - 0.010 * X / 1.55                                           # car (d1) front +10 static raise (m)
def make(e, low=0.065, te_x=-0.346, y_out=0.725, foot_w=0.0155, ep_top=0.319, ep_skirt=None, centre='r3', y_c=0.22525, fence=True, ep_dx=0.015, te_anchor_cx=None):
    po = fw4.Pol(e); cxa = te_anchor_cx if te_anchor_cx else e['xmax']
    mle = te_x - cxa                                    # main LE car X (main LE = rig origin = section xmin)
    xle = mle + e['xmin']
    if centre == 'r3': pc = fw4.Pol(MAIN); cseg = dict(name='c', pol=pc, xle=XLE_C3, low=LOW_C3, y0=0.0, y1=y_c, ns=10)
    elif centre == 'low': pc = fw4.Pol(MAIN); cseg = dict(name='c', pol=pc, xle=XLE_C3, low=LOW_C3 - (0.090 - low - 0.0005) , y0=0.0, y1=y_c, ns=10)
    yo = y_c + (0.003 if fence else 0.0)
    oseg = dict(name='o', pol=po, xle=xle, low=low, y0=yo, y1=y_out, ns=20)
    x0 = xle - ep_dx; x1 = te_x + 0.0015
    zlo = low - 0.0005 if ep_skirt is None else ep_skirt
    G = dict(ref=1, segs=[cseg, oseg], fences=([dict(y=y_c + 0.0015, x0=xle - 0.005, x1=x1, zlo=low, zhi=low + e['dz'] + 0.02)] if fence else []),
             ep=dict(y=y_out, x0=x0, x1=x1, zlo=zlo, zhi=ep_top), foot=(dict(x0=x0 + 0.010, x1=x1, w=foot_w, z=zlo) if foot_w else None),
             xlow=mle + e['x_low_from_le'])
    return G
def evaluate(G, thetas=fw4.TH_F, note=''):
    W = fw4.Wing(G).setup(); rows = W.rows(thetas); Ev = W.glaw(); return fw4.fwd_dict(W, rows, Ev, note), W
def car_static(d, hFW0=65.0, hF=45.0, hR=45.0, rw=None, config='full'):
    f = FB.FWd(d); s = FB.state(f, rw, hFW0, hF, hR, config); return s
RWM = json.load(open('/home/claude/aero2/r3map/r3_rows_RW_M.json')); RWH = json.load(open('/home/claude/aero2/r3map/r3_rows_RW_H.json'))
RW = {'M': FB.RWd(RWM['rows'], RWM['dz'], 1.4909), 'H': FB.RWd(RWH['rows'], RWH['dz'], 1.4909)}
FW3 = FB.FWd(json.load(open('/home/claude/aero2/r3map/r3_rows_FW_M.json')))

MP = {round(o['chord'], 4): o for o in json.load(open('/home/claude/aero_r4/mainpol.json'))}
def main_only(chord):
    """main-only (4 deg) polar scaled from the nearest computed chord (Clc ~ c, My ~ c2)."""
    c0 = min(MP, key=lambda c: abs(c - chord)); k = chord / c0; return fw4.scale(MP[c0], k)
def make_u(e, low=0.065, te_x=-0.346, y_out=0.725, foot_w=0.0155, ep_top=0.319, ep_skirt=None, ycut=0.2235, ep_dx=0.015, te_anchor_cx=None, foot_dx=0.010):
    """r3-style uniform wing: one lattice chord cx over the span, zone polars (main-only for |Y| < ycut, as r3), sealed tip endplates + footplate."""
    po = fw4.Pol(e); cxa = te_anchor_cx if te_anchor_cx else e['xmax']; mle = te_x - cxa; xle = mle + e['xmin']
    pc = fw4.Pol(main_only(e['chords'][0])); pc.cx, pc.dz = po.cx, po.dz
    x0 = xle - ep_dx; x1 = te_x + 0.0015; zlo = low - 0.0005 if ep_skirt is None else ep_skirt
    return dict(ref=1, segs=[dict(name='c', pol=pc, xle=xle, low=low, y0=0.0, y1=ycut, ns=10), dict(name='o', pol=po, xle=xle, low=low, y0=ycut, y1=y_out, ns=20)],
                fences=[], ep=dict(y=y_out, x0=x0, x1=x1, zlo=zlo, zhi=ep_top), foot=(dict(x0=x0 + foot_dx, x1=x1, w=foot_w, z=zlo) if foot_w else None), xlow=mle + e['x_low_from_le'])
