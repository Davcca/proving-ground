"""Sample the exposed edges and interior of each movable Highland assembly.

Coordinates are local millimetres. Pressure patches already sample the
principal outer sheets. These extra collision points include their lips,
returns, inner faces and fittings when rotating after a separation.
"""
from pathlib import Path
import struct
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

def points():
    groups = [[] for _ in range(15)]
    with open(ROOT/'assets/Highland.pgmesh', 'rb') as f:
        version, count = struct.unpack('<4sI', f.read(8))
        assert version == b'PGA2'
        for _ in range(count):
            name, _, _, nv, nf = struct.unpack('<16s16sIII', f.read(44))
            group = int(name.decode().strip('\0').partition('_')[2] or 0) >> 8
            rows = np.fromfile(f, '<f4', nv*8).reshape(nv, 8)
            f.seek(nf*12, 1)
            if group:
                groups[group].append(np.rint(rows[:, :3]*1000).astype('i4'))
    for i, batch in enumerate(groups[1:], 1):
        # Keep extreme points in many directions. Greedy farthest-point
        # sampling then fills the concave regions, including the inside.
        p = np.unique(np.vstack(batch), axis=0)
        if i in (6, 7):
            x, z = (3751, 444) if i == 7 else (-906, 747)
            p = np.vstack([p, [[x, y, z+h] for y in range(-259, 260, 74) for h in (-55,55)]])
        a = np.arange(48)
        phi = a*(np.pi*(3-np.sqrt(5)))
        z = (a+.5)*2/len(a)-1
        b = np.sqrt(1-z*z)
        rays = np.vstack([np.column_stack([np.cos(phi)*b, np.sin(phi)*b, z]), np.eye(3), -np.eye(3)])
        corners = np.unique((p@rays.T).argmax(0))
        canopy = np.full(len(p), 2**30, dtype='i4')
        chosen = []
        def add(j):
            chosen.append(j)
            q = p-p[j]
            np.minimum(canopy, np.einsum('ij,ij->i', q, q), out=canopy)
        for j in corners:
            add(j)
        spacing = 69 if i < 7 else 50 if i <= 8 else 57 if i <= 10 else 28
        while canopy.max() > spacing*spacing:
            add(canopy.argmax())
        yield i, p[chosen]

def write():
    with open(ROOT/'sim/panel_shapes.inc', 'w') as f:
        print('// From Highland.pgmesh. Attribution in assets/Highland.txt.', file=f)
        print('// tools/panelhull.py. Carrier and coordinates in millimetres.', file=f)
        for i, batch in points():
            for x, y, z in batch:
                f.write(f'{{{i},{x},{y},{z}}},\n')
            print(i, len(batch), batch.min(0), batch.max(0))

if __name__ == '__main__':
    write()
