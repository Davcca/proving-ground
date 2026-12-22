"""Convert the CC BY 4.0 Highland study to the game's SI axle frame.

Run with Python, NumPy and SciPy. The precomputed asset ships with the client,
so a normal build never needs a Python install or a network connection.
"""
from pathlib import Path
import struct
import hashlib
import json
import sys
import argparse
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

if __package__:
    from .panels import islands
    from .modules import mouldings
else:
    from panels import islands
    from modules import mouldings

ROOT = Path(__file__).resolve().parents[1]
PRIVATE_SHA = 'b96b1e6d288e76238d264bf78fd41e9445e1801a1cedaa7b0783e6da0679d3b0'
SHA = '6ef6933d93ee0812d4049446a38e9b46273cab03b21be1e2ef1d502eccdb684b'
def read_glb(path):
    raw=Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() not in (SHA,PRIVATE_SHA):
        raise ValueError('Expected the credited Highland source GLB.')
    sig,version,length,jlen,jtag=struct.unpack_from('<4sIII4s',raw)
    assert sig==b'glTF' and version==2 and length==len(raw) and jtag==b'JSON'
    doc=json.loads(raw[20:20+jlen])
    blob=memoryview(raw)[28+jlen:]
    def acc(i):
        a=doc['accessors'][i]
        b=doc['bufferViews'][a['bufferView']]
        n={'VEC3':3,'VEC2':2,'SCALAR':1}[a['type']]
        typ={5125:'<u4',5126:'<f4',5123:'<u2'}[a['componentType']]
        return np.frombuffer(blob,dtype=typ,count=a['count']*n,offset=b.get('byteOffset',0)+a.get('byteOffset',0)).reshape(-1,n).copy()
    meshes=[]
    for o in doc['meshes']:
        p=o['primitives'][0];a=p['attributes']
        pos=acc(a['POSITION']).astype('f8')
        norm=acc(a['NORMAL']).astype('f8')
        uv=acc(a['TEXCOORD_0']).astype('f8') if 'TEXCOORD_0' in a else np.zeros((len(pos),2))
        tri=acc(p['indices']).reshape(-1,3)
        meshes.append((pos,norm,uv,tri))
    return meshes,doc['asset'].get('extras',{})

def connected(p,f,weld=100000):
    if weld:
        _,idx=np.unique(np.rint(p*weld).astype('i8'),axis=0,return_inverse=True)
        idx=idx.reshape(-1)
    else:
        idx=np.arange(len(p))
    v=idx[f];n=idx.max()+1
    graph=coo_matrix((np.ones(v.size,'i4'),(v.ravel(),np.roll(v,1,axis=1).ravel())),shape=(n,n)).tocsr()
    count,labels=connected_components(graph,directed=False)
    groups=labels[v[:,0]]
    return groups

def bounds(p):
    return ' '.join('% .4f'%q for q in np.concatenate((p.min(axis=0),p.max(axis=0))))

def parts(p,f):
    groups=connected(p,f)
    counts=np.bincount(groups)
    idx=np.argsort(groups,kind='stable')
    offset=np.r_[0,np.cumsum(counts)]
    return [idx[offset[j]:offset[j+1]] for j in np.argsort(-counts,kind='stable') if counts[j]]

def info(items,folder):
    folder.mkdir(exist_ok=True,parents=True)
    for i,(p,n,uv,f) in enumerate(items):
        components=parts(p,f)
        print('%2d   %5d faces %4d parts   %s'%(i,len(f),len(components),bounds(p)))
        with open(folder/('%02d.txt'%i),'w') as stream:
            for j,selected in enumerate(components):
                vertices=np.unique(f[selected]);q=p[vertices];avg=n[vertices].mean(0)
                print('%3d %6d %s   avg(%+.2f,%+.2f,%+.2f)'%(j,len(selected),bounds(q),*avg),file=stream)


# All section indices below refer to connected components ranked by triangle
# count in the checksum-pinned source. Separate coincident material boundaries
# are kept. Nothing is selected by face order alone.
PIVOT=np.array([1.8375,.375,.874])
TILT=.318
WHEEL={2,65,166,205,212,213,222,234,246,247,248,249,263,308,309,310,311}
RIM={19,20,21,22,57,58,59,60,122,123,124,125,250,251,253,254}
def unit(a):
    return a/np.maximum(np.linalg.norm(a,axis=1,keepdims=True),1.e-10)

def classify(i,j,points):
    """Section, shader, tint. Transparent items are rendered after the cabin."""
    lo=points.min(axis=0);hi=points.max(axis=0)
    if i==0:return 'cabin','Display',0xffffff
    if i==1:return 'dashboard','Display',0xffffff
    if i==2:return 'cabin','Trim',0x2d3036
    if i in (3,6):return 'cabin','DashLight',0x85e2ff
    if i==4:
        if j in (5,6,7,8):return 'shell','Interior',0x191b21
        if j in (12,13,14,20):return 'shell','Trim',0x2b2c31
        if j in (15,16,23):return 'shell','Lens',0x421925
        return 'shell','Trim',0x101218
    if i==5:return 'windows','Glass',0x485867
    if i==7:
        if j<=3:return 'windows','Cover',0x42343c if j<2 else 0x7d8592
        return 'windows','Glass',0x485867
    if i==8:
        if j==2:return 'shell','BlackGlass',0x18202d
        return 'windows','Glass',0x376073 if j==1 else 0x162333
    if i==9:return 'shell','Body',0xffffff
    if i==10:
        if j in (0,1,8,9):return 'shell','Chrome',0xa7b0be
        if j in (2,7):return 'shell','Chrome',0xf3f5ff
        if j in (3,4,5,6):return 'shell','Led',0xc5e5ff
        if j in (16,17,29):return 'shell','Lens',0x7d1114
        if j in (20,21,22):return ('cabin' if j==20 else 'shell'),'Mirror',0x9eabba
        if j in (24,25):return 'shell','Brake',0xff2125
        if j in (14,15,18,19):return 'shell','Chrome',0x868993
        return 'cabin','WheelMetal',0x79818c
    if i==11:
        if j in RIM:return None
        if j in WHEEL:
            if j==2:return 'steering','Leather',0x27282b
            if j in (65,263):return 'steering','Trim',0x36393e
            return 'steering','WheelMetal',0xcfd4d9
        if hi[0]<-.79 and lo[2]>.64:return 'shell','Chrome',0xeeeef1
        if j in (36,37):return 'frontSeat','Interior',0x212329
        if j in (1,5,6,15,16,23,24,38,39):return 'shell','Grill',0x1e1f23
        if j in (0,3):return 'shell','Interior',0x191b20
        if lo[0]>=.2 and hi[0]<=2.485 and lo[1]>-.793 and hi[1]<.793:
            return 'cabin','Interior',0x202327
        return 'shell','Trim',0x11131b
    if i==12:
        if j in (8,9):return 'cabin','Fabric',0xb7b5b1
        if j in (5,16):return 'dashboard','Fabric',0x686967
        if j in (3,12):return 'dashboard','Interior',0x2e3135
        if j==14:return 'dashboard','Trim',0x11131a
        if j in (1,19,22):return 'cabin','Trim',0x2c3037
        return 'cabin','Interior',0x2b2e33
    if i==14:
        if j in (8,9):return 'shell','Lens',0xa51421
        if j==10:return None
        return 'shell','Tail',0xff1824
    if i==15:return 'shell','Indicator',0x493333 if j<2 else 0x8c9196
    if i==16:
        if j in (6,7):return 'shell','Led',0xd6e8ff
        if j in (14,15):return 'shell','Chrome',0xb2becb
        return ('frontSeat' if j in (1,2,3,5,8,9,12) else 'cabin'),'Leather',0x36383e
    return None

def axle_frame(p,n):
    # Include the 18-inch setup's ride datum in the adaptation. Preserve
    # wheelbase, silhouette and the location of both bumper extremities.
    p=p.copy()
    p[:,0]=np.interp(p[:,0],[-.9690,0.,2.873,3.751],[-.977,0,2.875,3.743])
    p[:,1]=(p[:,1]+.0001)*.99989
    z=p[:,2].copy()
    # The donor uses a larger rolling assembly. Refit the wheel openings to
    # the loaded 18-inch hubs, retaining the sill, glass and roof datums.
    arch=np.minimum(abs(p[:,0]),abs(p[:,0]-2.875))
    wheel=np.exp(-np.power(arch/.41,4)-np.power((z-.64)/.226,4))
    wheel*=np.clip((abs(p[:,1])-.635)/.17,0,1)
    p[:,2]=z+.0287+.0136*np.square(np.maximum(0,(.65-z)/.5543))-.017*wheel
    return p,n.copy()


def body_normals(p,n,f):
    """Filter only within a smooth patch. Preserve original sharp folds."""
    edges=np.vstack((f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]))
    a,b=edges.T
    gap=np.linalg.norm(p[b]-p[a],axis=1)
    change=np.linalg.norm(n[b]-n[a],axis=1)
    w=np.exp(-np.square(gap/.078)-np.square(change/.17))
    w*=np.minimum(1,gap/.007)
    mass=np.bincount(a,w,len(p))+np.bincount(b,w,len(p))
    mass=np.maximum(.85,mass)
    q=n.copy()
    for _ in range(2):
        delta=q[b]-q[a]
        avg=np.column_stack([np.bincount(a,d*w,len(p))-np.bincount(b,d*w,len(p)) for d in delta.T])
        q=unit(q+.335*avg/mass[:,None])
    return q

def fair_normals(p,n):
    """Regularise long highlights in 3D without blurring the split normals
    of separate stampings, cut lines, arch returns or hemmed edges."""
    from scipy.spatial import cKDTree
    tree=cKDTree(p)
    result=np.empty_like(n)
    for i in range(0,len(p),4096):
        sl=slice(i,i+4096)
        distance,index=tree.query(p[sl],min(68,len(p)))
        # A first-order fit in the local tangent plane preserves a uniform
        # change of normal across curved surfaces even near a boundary.
        center=n[sl]
        e=np.zeros_like(center)
        e[np.arange(len(e)),np.argmin(np.abs(center),axis=1)]=1.
        u=unit(np.cross(e,center))
        v=np.cross(center,u)
        off=(p[index]-p[sl,None,:])/.044
        delta=n[index]-n[sl,None,:]
        proj=lambda a:np.einsum('ijk,ik->ij',off,a)
        weights=np.exp(-(distance/.042)**2-np.sum(delta**2,axis=2)/.0225-(proj(center)/.13)**2)
        design=np.stack([np.ones_like(distance),proj(u),proj(v)],axis=2)
        mat=design.swapaxes(1,2)*weights[:,None,:]
        beta=np.linalg.solve(mat@design+np.diag([.01,.04,.04]),mat@delta)
        result[sl]=unit(center+.92*beta[:,0,:])
    return result

def split_smooth(p,n,uv,f,span,liner=False):
    """Conforming long-edge splits. Evaluate a cubic Hermite midpoint in
    the end tangent planes. Boundary edges stay straight at panel seams."""
    raw=f[:,[[0,1],[1,2],[2,0]]].reshape(-1,2)
    edges,inv,count=np.unique(np.sort(raw,axis=1),axis=0,return_inverse=True,return_counts=True)
    mask=np.linalg.norm(p[edges[:,1]]-p[edges[:,0]],axis=1)>span
    if liner:
        # A long face of the cargo liner or door card can cut the chord
        # of a narrow pole even when both its end points clear the steel.
        # Keep the low-density mesh in the middle of the cabin.
        active=(p[:,0]<-.28)|(p[:,0]>2.32)|(abs(p[:,1])>.619)
        mask&=active[edges].any(axis=1)
    if not mask.any():return p,n,uv,f
    a,b=edges[mask].T
    ids=np.full(len(edges),-1)
    ids[mask]=np.arange(len(a))+len(p)
    mids=ids[inv.reshape(-1,3)]
    d=p[b]-p[a];gap=np.linalg.norm(d,axis=1)
    nd0=np.einsum('ij,ij->i',d,n[a]);nd1=np.einsum('ij,ij->i',d,n[b])
    k=np.maximum(np.abs(nd0),np.abs(nd1))/gap
    w=(count[mask]==2)*np.clip((.38-k)*5,0,1)*np.clip((.006-abs(nd1-nd0)*.125)*416,0,1)
    shift=(nd1[:,None]*n[b]-nd0[:,None]*n[a])*(.125*w[:,None])
    pp=np.vstack((p,.5*(p[a]+p[b])+shift))
    nn=unit(np.vstack((n,n[a]+n[b])))
    tt=np.vstack((uv,.5*(uv[a]+uv[b])))
    result=[]
    for (a,b,c),(ab,bc,ca) in zip(f,mids):
        if ab==bc==ca==-1:result.append((a,b,c));continue
        if min(ab,bc,ca)>=0:
            result.extend(((a,ab,ca),(ab,b,bc),(ca,bc,c),(ab,bc,ca)))
            continue
        while ab==-1 or ca!=-1:
            a,b,c=b,c,a
            ab,bc,ca=bc,ca,ab
        if bc==-1:result.extend(((a,ab,c),(ab,b,c)))
        else:
            result.append((ab,b,bc))
            if np.linalg.norm(pp[a]-pp[bc])<np.linalg.norm(pp[c]-pp[ab]):
                result.extend(((a,ab,bc),(a,bc,c)))
            else:result.extend(((a,ab,c),(ab,bc,c)))
    return pp,nn,tt,np.asarray(result)


def pieces(items):
    for i,(p,n,uv,f) in enumerate(items):
        if i in (13,17):continue   # Replace the show wheels with physical 18s
        for j,s in enumerate(parts(p,f)):
            for owner,fi in islands(i,j,p,f[s]):
                ids,idx=np.unique(fi,return_inverse=True)
                pts=p[ids]
                mat=classify(i,j,pts)
                if not mat:continue
                # Replace low-detail hood links, catch and filler plug with
                # articulated hardware and the washer reservoir in bay.cpp.
                if i==11 and j in (87,104,116,117,132,146):continue
                # Named subgroups survive the visibility bake and remain independent
                # when a contact opens a seam. Numbers match client/skin.hpp.
                tag=0
                if (i,j) in ((9,6),(11,0)):tag=1
                if i==9 and j in (1,4):tag=2
                # The camera pod, lens and amber repeater belong to the
                # removable wing. They must ride the same local fold.
                if (i==10 and j in (18,19) or i==11 and j in (28,29,191,192)
                    or i==15 and j in (4,5)):tag=2
                if i==9 and j in (2,3,5) or i==11 and j in (4,7,8,12):tag=3
                if i==9 and j in (7,8):tag=4
                if i==8:tag=(7,5,6)[j] if j<=2 else 0
                if i==5 or (i==7 and j>3):tag=8
                if i==7 and j<=3:tag=9 if j>=2 else 10
                if owner in (13,14):tag=10
                if (i==14 and j in (6,7)) or (i==4 and j in (3,15,16,17,18,23)):tag=23
                if i==11 and owner==7:tag=11
                if i==11 and (j in (3,26,55,231,302) or
                              109<=j<=114 or 168<=j<=184 or 273<=j<=278):tag=12
                if i==11 and j in (15,16,24,38,39):tag=17
                if i==4 and j in (5,6,7,8,12,13,14,20):tag=3
                if i==10 and j in (2,7):tag=1
                if i==10 and j in (0,1,3,4,5,6,8,9,14,15):tag=9
                # Lens surrounds, inner bezels and the return around the
                # projector share the three lamp mounts with the clear cover.
                if i==11 and j in (45,46,52,53,257,258,303,304):tag=9
                if i==11 and j in (91,97):tag=16
                if i==11 and j in (31,32) or i==10 and j in (21,22):tag=4
                tag+=owner<<8
                if tag:mat=(mat[0]+'_'+str(tag),*mat[1:])
                pp,nn=axle_frame(pts,n[ids]);tex=uv[ids].copy()
                # Both rear optical covers in the source sit inside
                # the cargo liner. Refit over the outer edge of the
                # C-shaped light and its indicator, with a small air gap.
                if i==7 and j<=1:pp[:,0]-=.274
                # The right boot liner breaches the outer skin below DUAL MOTOR.
                if i==12 and j==11:
                    pp[:,0]+=.025*np.clip((-.62-pp[:,0])/.18,0,1)
                if mat[0]=='steering':
                    c,s=np.cos(TILT),np.sin(TILT)
                    r=np.array([[c,0,s],[0,1,0],[-s,0,c]])
                    pp=(pp-PIVOT)@r
                    nn=nn@r
                if mat[1]=='Display':tex[:,1]=1-tex[:,1]
                if mat[1]=='Mirror':
                    tex=(pp[:,1:]-pp[:,1:].min(0))/np.ptp(pp[:,1:],0)
                    tex=1.-tex
                faces=idx.reshape(-1,3)
                if i==9 and j<9:nn=body_normals(pp,nn,faces)
                if i==9 or i in (5,7,8):
                    for span in (.115,.065,.037,.026):
                        pp,nn,tex,faces=split_smooth(pp,nn,tex,faces,span)
                    if i==9 and j<9:
                        nn=fair_normals(pp,fair_normals(pp,nn))
                elif mat[0].startswith(('shell','windows')):
                    for span in (.22,.12,.068,.045,.032 if tag&255 in (1,9,11,12) else .045):
                        pp,nn,tex,faces=split_smooth(pp,nn,tex,faces,span)
                    if tag&255==1 and mat[1]=='Interior':
                        # Preserve the shallow stamped ribs across a crease.
                        # The turned edge of the source on the left grazes
                        # the paint. Seat both rolled hems below the outside.
                        for span in (.020,.019):
                            pp,nn,tex,faces=split_smooth(pp,nn,tex,faces,span)
                        pp[:,2]-=.00022*np.clip((abs(pp[:,1])-.46)/.063,0.,1.)
                elif mat[0].startswith(('cabin','dashboard')) and mat[1] in ('Interior','Trim','Fabric','Leather'):
                    for span in (.241,.135,.082,.054,.044,.038,.038):
                        pp,nn,tex,faces=split_smooth(pp,nn,tex,faces,span,True)
                yield mat,pp,nn,tex,faces
    # The long return walls of the lamp cases fold just behind the
    # lens. Subdivide them too, so no wall can span a cylindrical die.
    for mat,pp,nn,tex,faces in mouldings():
        nn=unit(nn)
        for span in (.156,.076,.038,.023,.023):
            pp,nn,tex,faces=split_smooth(pp,nn,tex,faces,span)
        yield mat,pp,nn,tex,faces

def personal_parts(items):
    # Unattached steering column groups in the supplied preview use their
    # own origin and are already centred for rotation about the longitudinal
    # axis. Leave them in the moving frame. No preview textures are used.
    for i in [34,35]:
        p,n,uv,f=items[i]
        p=p[:,[1,0,2]]*[-1,1,1]*.00769
        n=n[:,[1,0,2]]*[-1,1,1]
        for j,s in enumerate(parts(p,f)):
            mat=('steering','Leather',0x2b2c30) if i==34 else ('steering','WheelMetal',0x7e8188 if j==0 else 0x96999e)
            yield mat,p,n,uv,f[s]

def write_sections(pieces,out):
    groups={}
    for key,p,n,t,f in pieces:
        a,b,c=p[f].transpose(1,0,2)
        cross=np.cross(b-a,c-a)
        good=np.linalg.norm(cross,axis=1)>1.e-11
        if not any(good):continue
        used,idx=np.unique(f[good],return_inverse=True)
        vv=np.hstack([p[used],unit(n[used]),t[used]])
        assert np.isfinite(vv).all() and np.abs(vv[:,:3]).max()<6
        groups.setdefault(key,[]).append((vv,idx.reshape(-1,3)))
    data=bytearray(struct.pack('<4sI',b'PGA2',len(groups)))
    total=0
    for (section,kind,color),batches in groups.items():
        vertices=[];faces=[];base=0
        for v,f in batches:
            vertices.append(v);faces.append(f+base);base+=len(v)
        vertices=np.vstack(vertices).astype('<f4')
        faces=np.vstack(faces).astype('<u4')
        total+=len(faces)
        assert len(section)<16 and len(kind)<16
        data+=struct.pack('<16s16sIII',section.encode(),kind.encode(),color,len(vertices),len(faces))
        data+=vertices.tobytes()+faces.tobytes()
    out.parent.mkdir(exist_ok=True,parents=True)
    out.write_bytes(data)
    print(out,len(groups),'groups,',total,'triangles,',len(data),'bytes')

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('--private',type=Path,help='Optional supplied local preview, kept outside Git')
    parser.add_argument('--inspect',action='store_true')
    ns=parser.parse_args()
    items,meta=read_glb(ns.source)
    assert len(items)==18 and meta['author'].startswith('RBLXSupercars')
    for p,n,uv,f in items:p[:]=(p-[-10.428,-9.930,0])*.2695
    if ns.inspect:info(items,ROOT/'scratch/highland/parts')
    write_sections(pieces(items),ROOT/'assets/Highland.pgmesh')
    if ns.private:
        items,_=read_glb(ns.private)
        assert len(items)==36
        write_sections(personal_parts(items),ROOT/'assets/local/Steering.pgmesh')

if __name__=='__main__':main()
