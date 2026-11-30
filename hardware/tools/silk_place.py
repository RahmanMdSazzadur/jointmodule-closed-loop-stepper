"""Reference-designator placer for JointModule (runs in KiCad 7 python and in the KiCad 10 PCB editor
Scripting Console:  exec(open(r'...\\silk_place.py').read()) ).

Every reference is set to 0.8 mm / 0.15 mm (fab-friendly minimum) and moved to the nearest spot around its
footprint where it does not touch: any pad or via (solder-mask openings), any other silkscreen item, holes,
or the board edge. A reference that has no legal spot within 5 mm moves to the Fab layer (assembly drawing).
"""
import pcbnew

MM = pcbnew.FromMM
H, T = 0.8, 0.15            # text height / stroke
GAP = 0.15                  # clearance to pads / other silk
EDGE = 0.5                  # clearance to the board edge


def _bbox(item, layer=None):
    try:
        bb = item.GetBoundingBox()
    except TypeError:
        bb = item.GetBoundingBox(False, False)
    return (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())


def _inflate(b, d):
    return (b[0] - d, b[1] - d, b[2] + d, b[3] + d)


def _hit(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def _set_angle(t, deg):
    try:
        t.SetTextAngleDegrees(deg)
    except Exception:
        t.SetTextAngle(pcbnew.EDA_ANGLE(deg, pcbnew.DEGREES_T))


def run(board=None, verbose=True):
    b = board or pcbnew.GetBoard()
    eb = [_bbox(d) for d in b.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]
    ebox = (min(e[0] for e in eb) + MM(EDGE), min(e[1] for e in eb) + MM(EDGE),
            max(e[2] for e in eb) - MM(EDGE), max(e[3] for e in eb) - MM(EDGE))
    obst = {pcbnew.F_SilkS: [], pcbnew.B_SilkS: []}
    refs = []
    for f in b.GetFootprints():
        for p in f.Pads():
            box = _inflate(_bbox(p), MM(GAP + 0.05))
            if p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                obst[pcbnew.F_SilkS].append(box); obst[pcbnew.B_SilkS].append(box)
            else:
                obst[pcbnew.F_SilkS if p.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_SilkS].append(box)
        for g in f.GraphicalItems():
            if g.GetLayer() in obst:
                obst[g.GetLayer()].append(_inflate(_bbox(g), MM(GAP)))
        v = f.Value()
        if v.IsVisible() and v.GetLayer() in obst:
            obst[v.GetLayer()].append(_inflate(_bbox(v), MM(GAP)))
        refs.append(f)
    for t in b.GetTracks():
        if t.GetClass() == "PCB_VIA":
            box = _inflate(_bbox(t), MM(GAP))
            obst[pcbnew.F_SilkS].append(box); obst[pcbnew.B_SilkS].append(box)
    for d in b.GetDrawings():
        if d.GetLayer() in obst:
            obst[d.GetLayer()].append(_inflate(_bbox(d), MM(GAP)))

    # place small parts first (they have the fewest options), big parts last
    def size(f):
        c = _bbox(f)
        return (c[2] - c[0]) * (c[3] - c[1])
    moved_fab = []
    for f in sorted(refs, key=size):
        r = f.Reference()
        side_silk = pcbnew.B_SilkS if f.IsFlipped() else pcbnew.F_SilkS
        r.SetLayer(side_silk); r.SetVisible(True)
        r.SetTextSize(pcbnew.VECTOR2I(MM(H), MM(H))); r.SetTextThickness(MM(T))
        r.SetMirrored(f.IsFlipped())
        try:
            r.SetKeepUpright(True)
        except Exception:
            pass
        fb = _bbox(f)
        try:
            cy = f.GetCourtyard(pcbnew.B_CrtYd if f.IsFlipped() else pcbnew.F_CrtYd).BBox()
            fb = (cy.GetLeft(), cy.GetTop(), cy.GetRight(), cy.GetBottom())
        except Exception:
            pass
        cx, cyy = (fb[0] + fb[2]) // 2, (fb[1] + fb[3]) // 2
        best = None
        for ang in (0, 90):
            _set_angle(r, ang)
            r.SetPosition(pcbnew.VECTOR2I(cx, cyy))
            tb = _bbox(r)
            hw, hh = (tb[2] - tb[0]) // 2, (tb[3] - tb[1]) // 2
            cands = [(cx + MM(0.25 * i), cyy + MM(0.25 * j)) for i in range(-4, 5) for j in range(-4, 5)]   # on the body
            for k in range(0, 21):                     # 0 .. 5 mm outward in 0.25 mm steps
                d = MM(0.25 * k)
                for s in range(-10, 11):                # slide along the side
                    sl = MM(0.25 * s)
                    cands += [(cx + sl, fb[1] - hh - d), (cx + sl, fb[3] + hh + d),
                              (fb[0] - hw - d, cyy + sl), (fb[2] + hw + d, cyy + sl)]
            for x, y in cands:
                box = (x - hw, y - hh, x + hw, y + hh)
                if box[0] < ebox[0] or box[1] < ebox[1] or box[2] > ebox[2] or box[3] > ebox[3]:
                    continue
                if any(_hit(box, o) for o in obst[side_silk]):
                    continue
                dist = abs(x - cx) + abs(y - cyy) + (MM(0.3) if ang else 0)
                if best is None or dist < best[0]:
                    best = (dist, x, y, ang)
        if best:
            _, x, y, ang = best
            _set_angle(r, ang)
            r.SetPosition(pcbnew.VECTOR2I(int(x), int(y)))
            obst[side_silk].append(_inflate(_bbox(r), MM(GAP)))
        else:
            r.SetLayer(pcbnew.B_Fab if f.IsFlipped() else pcbnew.F_Fab)
            _set_angle(r, 0); r.SetPosition(pcbnew.VECTOR2I(cx, cyy))
            moved_fab.append(f.GetReference())
    if verbose:
        print("references placed on silk:", len(refs) - len(moved_fab), "| moved to Fab:", moved_fab)
    try:
        pcbnew.Refresh()
    except Exception:
        pass
    return moved_fab


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 2:
        bd = pcbnew.LoadBoard(sys.argv[1]); run(bd); pcbnew.SaveBoard(sys.argv[2], bd)
    else:
        run()
