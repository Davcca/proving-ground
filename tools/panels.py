"""Separate serviceable parts on the checksum-pinned Highland donor.

The high byte of the PGA2 group suffix is the carrier number in panel.hpp.
Zero denotes stationary structure. This precedes retessellation so a cut
duplicates the turn-back vertices, including normals, at both free edges.
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components, maximum_flow, breadth_first_order

SHELL, LF, RF, LR, RR, HOOD, DECK, NOSE, TAIL, WING, RIGHT_WING, LIGHT, RIGHT_LIGHT, REAR_LIGHT, REAR_RIGHT = range(15)

def surfaces(p, f):
    # A vertex touching the adjacent panel is not a continuous sheet.
    # Join across manifold edges only, retaining authored normal splits.
    _, v = np.unique(np.rint(p * 100000).astype('i8'), axis=0, return_inverse=True)
    t = v.reshape(-1)[f]
    every = np.sort(t[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), 1)
    _, index, count = np.unique(every, axis=0, return_inverse=True, return_counts=True)
    order = np.argsort(index, kind='stable')
    offset = count.cumsum()[count == 2]
    a, b = order[offset-1]//3, order[offset-2]//3
    g = coo_matrix((np.ones(len(a), 'i4'), (a, b)), shape=(len(f), len(f))).tocsr()
    g = g + g.T
    _, ids = connected_components(g, directed=False)
    return g, [np.flatnonzero(ids == j) for j in np.argsort(-np.bincount(ids), kind='stable')]

def split_rear(p, f):
    # The donor has one accidental edge across the return by the right
    # tail lamp. Cut the narrowest bridge between the quarter and fascia.
    g, (body, lid, nick) = surfaces(p, f)
    assert (len(body), len(lid), len(nick)) == (9209, 3308, 1)
    center = p[f].mean(axis=1)
    sub = g[body][:, body]
    n = len(body)
    aft = np.flatnonzero(center[body, 0] < -.832)
    side = np.flatnonzero(center[body, 0] > .2)
    a, b = sub.nonzero()
    row = np.r_[a, np.full(len(aft), n), side]
    col = np.r_[b, aft, np.full(len(side), n+1)]
    graph = coo_matrix((np.where((row == n) | (col == n+1), 10000, 1).astype('i4'),
                        (row, col)), shape=(n+2, n+2)).tocsr()
    cut = maximum_flow(graph, n, n+1)
    connected = breadth_first_order(graph-cut.flow, n, return_predecessors=False)
    cover = body[connected[connected < n]]
    assert cut.flow_value == 1 and len(cover) == 2457
    return [(SHELL, np.setdiff1d(body, cover)), (TAIL, np.sort(cover)), (DECK, np.sort(np.r_[lid, nick]))]

def owner(i, j, pt):
    # Part numbers below are local to the specified donor material.
    # Work in the original axle frame, before correcting ride height.
    lo, hi = pt.min(0), pt.max(0)
    x, y, z = (lo + hi) / 2
    right = int(y < 0.)
    door = (LF if x > 1.16 else LR) + right
    if i == 9:
        if j == 3: return LF
        if j == 4: return RIGHT_WING
        if j == 5: return LR
        if j == 6: return HOOD
        if j in (7, 8, 13, 14, 19, 20): return LF + right
        if j in (15, 16, 21, 22, 30): return LR + right
        if j == 29: return NOSE
        if j in (9,10,11,12,33,34,35,36,41,42): return DECK
    if i == 3: return LR + right
    if i == 6 and j: return LF + right
    if i == 5: return LF if j == 0 else LR
    if i == 7:
        if j <= 1: return REAR_LIGHT + right
        if j <= 3: return LIGHT + right
        return RF if j == 4 else RR
    if i == 4:
        if j in (4,5,6,9,12,20): return LR + right
        if j in (7,8,10,11,13,14,31,32): return LF + right
        # Side reflector, charge door and its hinge stay in the rear
        # quarter. The removable C-shaped light is in the trunk lid.
        if j in (3,15,16,17,18,23): return SHELL
    if i == 10:
        if j in (2,7): return HOOD
        if j in (0,1,3,4,5,6,8,9,14,15): return LIGHT + right
        if j in (16,17,29): return TAIL
        if j in (18,19): return WING + right
        if j in (21,22): return LF + right
    if i == 11:
        if j == 0: return HOOD
        # Six separate diffuser strakes sit under the valance. The
        # floor pan directly above them remains attached to the shell.
        if j in (5,102,103,120,121,186,187): return TAIL
        # Splitter, grille slats and the small vertical grille supports.
        if j in (6,23,71,72,73,141,142,143,196) or 149<=j<=164: return NOSE
        if j in (28,29,191,192): return WING + right
        if j in (45,46,52,53,257,258,303,304): return LIGHT + right
        if j == 11: return REAR_LIGHT
        if j == 233: return DECK
        if hi[0] < -.8 and lo[2] > .64: return DECK
        if j in (4,12,35,43,64,74,89,118,119,201,202,203): return LR + right
        if j in (7,8,31,32,33,34,54,66,67,75,90,92,93): return LF + right
        if min(abs(lo[1]), abs(hi[1])) > .666 and lo[0] > .3 and hi[0] < 2.195 and hi[2] < .922:
            return door
    if i == 12:
        if j in (21,23,24): return DECK
        if min(abs(lo[1]), abs(hi[1])) > .658 and lo[0] > .25 and hi[0] < 2.208 and hi[2] < .909:
            return door
    if i == 14:
        if j <= 5 or j == 10: return REAR_LIGHT + right
        return SHELL if j < 8 else TAIL
    if i == 15:
        if j <= 1: return REAR_LIGHT + right
        return LIGHT + right if j < 4 else WING + right
    if i == 16 and j in (6,7,14,15): return LIGHT + right
    return SHELL

def islands(i, j, p, f):
    if (i,j) == (9,0):
        for part, ids in split_rear(p, f): yield part, f[ids]
    elif (i,j) == (9,1):
        _, (nose, wing) = surfaces(p, f)
        assert len(nose) == 3272 and len(wing) == 1139
        yield NOSE, f[nose]
        yield WING, f[wing]
    elif (i,j) == (9,2):
        _, (front, rear) = surfaces(p, f)
        assert len(front) == 1297 and len(rear) == 1095
        yield RF, f[front]
        yield RR, f[rear]
    elif (i,j) == (11,9):
        _, (inside, surround, lip, point) = surfaces(p, f)
        yield REAR_RIGHT, f[np.sort(np.r_[inside,lip,point])]
        yield SHELL, f[surround]
    else:
        yield owner(i, j, p[np.unique(f)]), f
