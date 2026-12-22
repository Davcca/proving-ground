"""Bake the simulation patch centres from the finished (CC BY) Highland asset.
Only Python and NumPy are required. No run-time GLB or collision library.
"""
from pathlib import Path
import struct
import numpy as np
from collections import Counter

ROOT=Path(__file__).resolve().parents[1]
def triangles():
    parts=[]; tags=[]
    with open(ROOT/'assets/Highland.pgmesh','rb') as f:
        fmt,count=struct.unpack('<4sI',f.read(8))
        assert fmt==b'PGA2'
        for i in range(count):
            group,mat,tint,v,n=struct.unpack('<16s16sIII',f.read(44))
            group,mat=[s.decode().strip('\0') for s in (group,mat)]
            group=group.partition('_')[0]
            positions=np.fromfile(f,'<f4',v*8).reshape(v,8)
            faces=np.fromfile(f,'<u4',n*3).reshape(n,3)
            if group not in ('shell','windows'):continue
            if mat in ('Fabric','Interior','Leather','WheelMetal','Display','Grill'):continue
            a=positions[faces,:3].astype('f8')
            parts.append(a)
            tags.extend([mat]*n)
    return np.vstack(parts),np.asarray(tags)

def shoot(t,mat,order,sgn,gx,gy):
    """Orthographic z buffer at the regular ray centres, including the two
    outer viewport edges. Read the actual projected triangles at each ray.
    """
    t=t[:,:,order].copy();t[:,:,2]*=sgn
    lo=t.min(axis=1);hi=t.max(axis=1)
    p,q,r=t.transpose(1,0,2);b=q-p;c=r-p
    det=b[:,0]*c[:,1]-b[:,1]*c[:,0]
    for j,y in enumerate(gy):
        ids=np.where((lo[:,1]<=y)&(hi[:,1]>=y)&(abs(det)>1.e-11))[0]
        if not len(ids):continue
        x=gx[:,None]-p[ids,0]
        v=y-p[ids,1]
        l=(x*c[ids,1]-v*c[ids,0])/det[ids]
        d=(v*b[ids,0]-x*b[ids,1])/det[ids]
        z=np.where((l>=0)&(d>=0)&(l+d<=1),p[ids,2]+l*b[ids,2]+d*c[ids,2],-100.)
        for k,it in enumerate(z.argmax(axis=1)):
            if z[k,it]<=-10:continue
            point=np.zeros(3);point[list(order)]=[gx[k],y,z[k,it]*sgn]
            yield point,mat[ids[it]],j,k

def pane(x,y,z):
    return 'Glass' if abs(y)>.56 else 'RoofGlass'
def perimeter():
    t,mat=triangles()
    mm=1e-3
    # The render model is subtly asymmetric. Use the same convex outside
    # envelope on both sides so a reflected test reflects to numerical precision.
    side=[]
    for p,m,j,k in shoot(t,mat,(0,2,1),1,np.arange(-.788,3.54,.078),np.arange(.213,1.411,.079)):
        x,y,z=p
        if y<.505 or (z<.77 and y<.665):continue
        if x>3.317 and y<.83 or x<-.55 and y<.82 and z<.8:continue
        if z>.71 and (x>3.37 or x<-.795):continue
        if y>.938:kind='Mirror'
        elif z>.957 and m=='Glass':kind=pane(x,y,z)
        elif z>1.007 and m in ('BlackGlass','Trim') and y>.65:kind='Glass'
        elif z>1.009:kind='Cant'
        elif x>3.23:kind='Nose' if z<.56 else 'Lamp' if z<.749 else 'Wing'
        elif x>2.34:kind='Wing'
        elif x<-.386:kind='Apron' if z<.63 else 'TailLamp' if z>.725 and z<.928 else 'Quarter'
        elif (x<.377 and z<.508) or x<.165:kind='Quarter'
        elif z<.278:kind='SillCover'
        elif x<1.168:kind='BackDoor'
        else:kind='FrontDoor'
        if kind!='Mirror' and y<.77 and z<.74:continue
        if kind=='Glass' and (z<.91 or x<-.5 or x>2.38):continue
        if kind=='Cant' and y<.57:continue
        side.append((p,kind,j,k))
    for sign in (-1,1):
        for p,m,j,k in side:
            yield np.array([p[0],p[1]*sign,p[2]]),np.array([0,sign,0]),m,1 if sign==1 else 2,j,k
    for sign in (1,-1):
        for p,m,j,k in shoot(t,mat,(1,2,0),sign,np.arange(0,12)*.075,np.arange(.205,.79,.073) if sign>0 else np.arange(.248,1.014,.078)):
            x,y,z=p
            if sign>0:
                if x<3.31 or z>.648 and y<.45 or (x<3.487 and z>.69 and y<.57):continue
                kind='Nose'
                if m in ('Cover','Chrome','Lens','Led') or y>.52 and z>.572:kind='Lamp'
                if x<3.44 and z>.71 and y>.57:kind='Wing'
            else:
                if x>-.587:continue
                kind='Apron' if z<.646 else 'Lid'
                if z>.72 and z<.946 and y>.323:kind='TailLamp'
            for s in ([1,-1] if k else [1]):
                yield np.array([x,y*s,z]),np.array([sign,0,0]),kind,3 if sign>0 else 4,j,k*s+11
    for p,m,j,k in shoot(t,mat,(1,0,2),1,np.arange(0,10)*.087,np.arange(-.832,3.641,.095)):
        x,y,z=p
        if z<.618 or (y>.70 and z<.845 and x>3.37):continue
        if (x>3.48 or x<-.63) and y>.69:continue
        if x>=2.51 and (z<.908 or x>2.675):
            kind='Hood' if y<.75-.25*max(0.,x-2.67) else 'Wing'
            if m in ('Cover','Chrome','Lens','Led'):kind='Lamp'
        elif x<-.358 and z<1.135:kind='Lid'
        elif m in ('Glass','BlackGlass'):
            # A downward ray at the edge can strike side glass well below
            # the canopy. Those points already have a side-facing patch.
            if y>.657 and (x<2.32 or y>.742):continue
            kind='RoofGlass' if .805<x<1.64 else ('Windscreen' if x>1.64 else 'Backlight')
        elif z>.993:kind='Cant'
        elif x>2.:kind='Wing'
        else:kind='Quarter'
        for s in ([1,-1] if k else [1]):
            yield np.array([x,y*s,z]),np.array([0,0,1]),kind,5,j,k*s+9

def write():
    rows=list(perimeter())
    print(len(rows),Counter(k for _,_,k,_,_,_ in rows))
    with open(ROOT/'sim/envelope.inc','w') as f:
        print('// Derived from Highland.pgmesh. Attribution in assets/Highland.txt.',file=f)
        print('// tools/envelope.py, millimetres in rear axle frame. Patch, row, column.',file=f)
        for p,n,m,i,j,k in rows:
            print('{%d,%d,%d,Zone::%s,%d,%d,%d},'%(*np.rint(p*1000),m,i,j,k),file=f)
    for i in (1,3,4,5):
        view={(j,k):m[0] if m!='Glass' else '#' for p,n,m,group,j,k in rows if group==i}
        for j in reversed(range(max(k[0] for k in view)+1)):
            print(''.join(view.get((j,k),' ') for k in range(max(k[1] for k in view)+1)))
if __name__=='__main__':write()
