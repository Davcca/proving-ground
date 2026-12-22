"""Inner faces of the removable mouldings. Dimensions are estimates in mm.

These pieces enter the same lighting bake, skin binding and collision sample
generator as the visible donor panels. The sockets and electrical plugs
belong to the removable units. Body-side brackets are drawn by the client.
"""
from collections import defaultdict
import math
import numpy as np

CASE = 'Trim', 0x26292d
WEB = 'Trim', 0x393e42
SEAL = 'Trim', 0x121417
SOCKET = 'Trim', 0x535657
ALLOY = 'WheelMetal', 0x989d9e
HEAD = 'WheelMetal', 0xb5b7b2
LOCK = 'Trim', 0x944236

class Form:
    def __init__(self, panel, group, transform=lambda a: a):
        # Backing pieces must not fill grille openings when the outer
        # pressure surface is sampled. The free-part sampler includes them.
        self.tag = f'fitting_{(panel<<8)+group}'
        self.map = transform
        basis = np.vstack([transform(ax)-transform(np.zeros(3)) for ax in np.eye(3)])
        self.mirror = np.linalg.det(basis)<0
        self.faces = defaultdict(list)

    def skin(self, rows, material, close=True):
        """Loft closed station contours, with an independent normal per crease."""
        a = np.asarray(rows, dtype=float)
        b = np.roll(a, -1, axis=1)
        def triangles(u, v, w):
            self.faces[material].append(np.stack([u,v,w],axis=-2).reshape(-1,3,3))
        triangles(a[:-1],b[:-1],b[1:])
        triangles(a[:-1],b[1:],a[1:])
        if close:
            for j in (0,-1):
                center = np.broadcast_to(np.mean(a[j],axis=0), a[j].shape)
                if j == 0: triangles(center,b[j],a[j])
                else: triangles(center,a[j],b[j])

    def box(self, at, size, material, chamfer=0, angle=0):
        x,y,z=np.multiply(size,.5)
        t=min(chamfer,y*.8,z*.8)
        ends=[[-y,-z+t],[-y+t,-z],[y-t,-z],[y,-z+t],[y,z-t],[y-t,z],[-y+t,z],[-y,z-t]]
        if not t:ends=ends[::2]
        c,s=math.cos(angle),math.sin(angle)
        self.skin([[[at[0]+u*c-v*s, at[1]+u*s+v*c, at[2]+w] for v,w in ends] for u in (-x,x)], material)

    def pin(self, start, end, r, material, n=12, taper=1.):
        a,b=np.array(start),np.array(end)
        axis=(b-a)/np.linalg.norm(b-a)
        radial=np.cross(axis,np.eye(3)[np.argmin(np.abs(axis))])
        radial*=r/np.linalg.norm(radial)
        angle=np.arange(n)*math.tau/n
        loop=np.cos(angle[:,None])*radial+np.sin(angle[:,None])*np.cross(axis,radial)
        self.skin([a+loop,b+taper*loop],material)

    def emit(self):
        for (mat,color),batches in self.faces.items():
            tri=self.map(np.vstack(batches))*.001
            if self.mirror:tri=tri[:,::-1]
            normals=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
            ok=np.linalg.norm(normals,axis=1)>1.e-11
            pts=tri[ok].reshape(-1,3)
            normal=normals[ok].repeat(3,0)
            yield (self.tag,mat,color),pts,normal,np.zeros((len(pts),2)),np.arange(len(pts)).reshape(-1,3)

def lamp(side):
    # Work in the diagonal section through the optical assembly. U runs
    # from the inboard turn signal towards the fender, V towards the lens.
    def place(a):
        u,v,w=a.T
        return np.array([1595+(v-u)*.70710678,side*((u+v)*.70710678-1595),w]).T
    m=Form(11+int(side<0),9,place)
    # U, back face, lens, bottom of lens, top edge of rear flange, floor
    stations=[
        (27,2857,2885,616,626,606), (63,2828,2892,619,640,594),
        (104,2790,2906,621,647,579), (135,2744,2918,624,639,573),
        (166,2725,2924,624,642,571), (218,2728,2930,626,659,572),
        (272,2730,2935,631,672,578), (329,2738,2933,636,685,579),
        (378,2745,2931,641,695,587), (420,2756,2923,643,705,601),
        (467,2765,2914,646,709,618), (511,2771,2900,659,714,641),
        (550,2778,2873,676,718,659), (588,2786,2842,702,718,678),
        (622,2789,2816,716,722,707)]
    def shape(s):
        u,b,f,l,t,z=s
        h=min(8,(t-z)*.26)
        k=min(11,(f-b)*.19)
        return [[u,b,t-h],[u,b,z+h],[u,b+k,z],[u,f-k*1.5,z+4],[u,f,l-5],
                [u,f,l],[u,f-k,l+3],[u,b+k,t]]
    m.skin([shape(s) for s in stations],CASE)
    # Mould split line, stepped lower lip and hollow retaining ribs.
    lip,flange=[],[]
    for u,b,f,l,t,z in stations:
        lip.append([[u,b-2,t-12],[u,b-2,t-16],[u,b+4,t-16],[u,b+4,t-12]])
        flange.append([[u,b+7,z+5],[u,b+7,z+1],[u,f-12,z+5],[u,f-12,z+9]])
    m.skin(lip,WEB)
    m.skin(flange,SEAL)
    for u,b,f,l,t,z in stations[3:12]:
        m.box((u,b-2,(t+z)/2),(3,12,t-z-18),WEB,3)
        m.box((u,(b+f)/2,z+2),(3,f-b-15,11),WEB,3)
    # Driver casing and cast heat sink below the projector.
    m.box((322,2740,633),(111,40,82),SOCKET,7,.13)
    m.box((322,2718,633),(96,9,65),ALLOY,3,.13)
    for k in range(-4,5):
        m.box((322+k*9,2711+k*1.17,634),(2.6,18,53-abs(k)*3),HEAD,1.3,.13)
    for s in (-1,1):
        m.pin((322+s*43,2717+s*5.6,632),(322+s*43,2709+s*5.6,632),3.4,HEAD,7)
    # Round vent, socket, seal and the contrasting secondary connector lock.
    for y,r,tint in [(2731,29,SEAL),(2725,25,WEB),(2718,22,CASE)]:
        m.pin((207,y+4,616),(207,y-5,616),r,tint,20)
    for k in range(-2,3):
        m.box((207,2713,616+6*k),(32-abs(k)*4,4,2),WEB)
    m.box((412,2751,655),(51,33,38),SEAL,4,.23)
    m.box((412,2734,655),(40,24,30),SOCKET,3,.23)
    m.box((413,2722,654),(29,6,19),SEAL,3,.23)
    m.box((411,2733,671),(17,11,4),LOCK,1,.23)
    for k in (-1,0,1):
        m.pin((412+7*k,2725+k,654),(413+7*k,2716+k,654),1.2,HEAD,6)
    for u,v,w in [(145,2732,637),(517,2766,708)]:
        m.box((u,v,w),(35,53,6),WEB,1.5,.16)
        m.pin((u,v-14,w+2),(u,v-14,w+4),9,ALLOY)
        m.pin((u,v-14,w+4),(u,v-14,w+4.4),5.5,SEAL)
        for k in (-1,1):m.box((u+k*14,v+4,w-2),(2.1,42,12),CASE,2,.16)
    yield from m.emit()


def tail_lamp(side):
    def place(a):
        u,v,w=a.T
        # The outer return passes the charge door as the lid first
        # opens. Taper the moulding, vent and stud into the available
        # depth together. Leave the lens and its painted recess alone.
        t=np.clip((u-646)/58,0.,1.)
        edge=np.clip(-693+1.05*(u-710),-690,-656)
        depth=np.clip((w-843)/32.,0.,1.)
        edge-=10*depth
        v=v-(.73+.085*depth)*t*t*(3-2*t)*np.maximum(0.,v-edge)
        return np.array([v,side*u,w]).T
    m=Form(13+int(side<0),10,place)
    # Three hollow returns behind the C. The centre of the C stays
    # open to expose the painted recess on the lid.
    def run(rows):
        sections=[]
        for u,f,b,z,t in rows:
            sections.append([[u,f,z+4],[u,f+5,z],[u,b-5,z],[u,b,z+5],
                             [u,b,t-5],[u,b-4,t],[u,f+6,t],[u,f,t-6]])
        m.skin(sections,CASE)
        m.skin([[[u,b-17,t-2],[u,b-17,t-6],[u,b,t-6],[u,b,t-2]] for u,f,b,z,t in rows],WEB)
    run([(411,-825,-795,922,934),(460,-804,-750,921,939),(508,-781,-716,924,944),
         (562,-762,-689,925,948),(615,-742,-673,928,949),(667,-718,-659,927,948),
         (713,-693,-643,920,942),(744,-672,-630,900,923)])
    run([(517,-790,-750,835,845),(564,-777,-715,832,843),(615,-758,-684,831,843),
         (665,-734,-667,828,842),(714,-708,-639,827,843),(754,-677,-625,824,842),
         (766,-662,-631,824,836)])
    run([(695,-694,-666,850,933),(716,-695,-636,837,939),
         (748,-677,-622,827,922),(762,-658,-623,826,885)])
    m.box((724,-628,886),(36,17,80),WEB,4,-.14)
    for k in range(7):
        m.box((724,-619,856+k*10),(32,13,2.2),CASE,1,-.14)
    for u,x,z in [(465,-744,930),(644,-655,834),(741,-617,903)]:
        m.pin((u,x-16,z),(u,x+7,z),9,WEB,10)
        m.pin((u,x+7,z),(u,x+18,z),3.2,ALLOY,8)
        m.pin((u,x+12,z),(u,x+17,z),5.4,HEAD,6)
    m.box((636,-667,939),(39,25,19),SOCKET,4,-.33)
    m.box((641,-653,939),(30,7,12),SEAL,2,-.33)
    m.box((638,-660,950),(17,7,3),LOCK,1,-.33)
    for u in (-8,0,8):m.pin((641+u,-654-u*.31,939),(641+u,-648-u*.31,939),1.1,HEAD,6)
    yield from m.emit()

def fascia():
    # Tabs at the upper and lower seams. Each pair of ribs vanishes
    # with its own fascia when the return tears from the clips.
    m=Form(8,13)
    for s in (-1,1):
        for y in (70,180,302,409):
            x=-947+round(.00032*y*y)
            angle=-s*.00067*y
            m.box((x+22,s*y,592),(48,42,4),CASE,1,angle)
            m.box((x+38,s*(y-7),598),(6,37,11),WEB,2,angle)
            m.pin((x+26,s*(y-5),593),(x+26,s*(y-5),596),5.5,SEAL,8)
            for k in (-1,1):
                m.box((x+8,s*(y-3+16*k),582),(28,3,22),WEB,1,angle)
        for y in (72,191,280,387,471):
            x=-939+.00039*y*y
            angle=-s*y*.00092
            m.box((x+2,s*y,404),(17,30,27),WEB,3,angle)
            m.box((x+13,s*(y-4),404),(10,22,18),CASE,3,angle)
            m.pin((x+5,s*y,410),(x+21,s*(y-4),410),3.8,SEAL,8)
        # Back of the red reflector, including the two locating pins.
        ledge=[]
        for y in range(310,573,18):
            x=-955+.00036*y*y
            ledge.append([[x+25,s*y,374],[x+21,s*y,385],[x+28,s*y,390],[x+33,s*y,387],[x+38,s*y,375]])
        if s>0:ledge.reverse()
        m.skin(ledge,CASE)
        for y in (350,503):
            x=-920+.00036*y*y
            m.pin((x-8,s*y,383),(x+7,s*y,383),4,WEB)
        for y,x,z in [(522,-765,657),(591,-762,755),(677,-717,767),(747,-642,754)]:
            angle=-s*(y-445)*.002
            m.box((x,s*y,z),(41,43,5),WEB,2,angle)
            m.box((x+10,s*(y-11),z+7),(12,27,13),SEAL,3,angle)
            m.box((x+15,s*(y-14),z+12),(12,29,4),SOCKET,1,angle)
        for y in (194,379,505):
            x=-882+.00049*y*y
            m.box((x,s*y,256),(66,4,36),CASE,1,-s*y*.001)
    yield from m.emit()

def mouldings():
    for s in (1,-1):
        yield from lamp(s)
        yield from tail_lamp(s)
    yield from fascia()

