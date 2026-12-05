"""S08 components from origin/Kabigon c92c628, simulation/E104/reconstruct.py.
Adaptation for the scan dashboard. Coordinates are in mm with the board at z=0.
"""
import cv2 as cv
import numpy as np
import open3d as o3d
from scipy import ndimage as ndi
from scipy.spatial import cKDTree

PITCH=1.25
BIN=7
FLOOR_EPS=1e-6

def tx(p,T):
    return np.asarray(p) @ T[:3,:3].T + T[:3,3]

def cloud(p,n=None):
    c=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(p))
    if n is not None:
        c.normals=o3d.utility.Vector3dVector(n)
    return c

def mesh(v,f):
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.asarray(v,float)),
                                     o3d.utility.Vector3iVector(np.asarray(f,int)))

def clean(m,min_component=30):
    m.remove_duplicated_vertices().remove_degenerate_triangles().remove_duplicated_triangles()
    if not len(m.triangles):
        return m
    labels,n,area=m.cluster_connected_triangles()
    keep=(np.asarray(n)>=min_component)&(np.asarray(area)>=1.)
    keep[np.argmax(area)]=True
    m.remove_triangles_by_mask(~keep[np.asarray(labels)])
    m.remove_unreferenced_vertices()
    return m

def screened(p,n):
    m,d=o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(cloud(p,n),depth=7,scale=1.13,n_threads=1)
    # Keep a dense-supported visible mesh separately. For fair extrapolation the raw method is also saved.
    visible=o3d.geometry.TriangleMesh(m)
    density=np.asarray(d)
    q=np.asarray(visible.vertices)
    weak=(density<np.quantile(density,.04))|(cKDTree(p).query(q)[0]>3.5)
    visible.remove_vertices_by_mask(weak)
    return clean(m),clean(visible)

def scene(m):
    sc=o3d.t.geometry.RaycastingScene(nthreads=1)
    sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    return sc

def pixels(frame,p,cal):
    q=tx(p,frame['to_camera'])
    u=cv.projectPoints(q,np.zeros(3),np.zeros(3),cal['cam_int'],cal['cam_dist'])[0][:,0]
    uv=np.rint(np.clip(u/BIN,-20000,20000)).astype(int)
    return uv,q[:,2]

def depth_map(frame,cal):
    wh=np.ceil(np.array(cal['shape'])[::-1]/BIN).astype(int)+1
    uv,z=pixels(frame,frame['p'],cal)
    ok=((uv>=0)&(uv<wh)).all(1)&(z>0)
    flat=np.full(wh.prod(),np.inf)
    np.minimum.at(flat,uv[ok,1]*wh[0]+uv[ok,0],z[ok])
    return flat,wh

def rays(grid,frames,cal,mu=4.5):
    free=np.zeros(len(grid),np.uint8)
    total=np.zeros(len(grid))
    count=np.zeros(len(grid),np.uint8)
    for f in frames:
        depth,wh=depth_map(f,cal)
        uv,z=pixels(f,grid,cal)
        ids=np.flatnonzero(((uv>=0)&(uv<wh)).all(1)&(z>0))
        d=depth[uv[ids,1]*wh[0]+uv[ids,0]]-z[ids]
        free[ids]+=np.isfinite(d)&(d>3.)
        good=np.isfinite(d)&(d>=-mu)
        take=ids[good]
        total[take]+=np.clip(d[good]/mu,-1.,1.)
        count[take]+=1
    avg=np.divide(total,count,out=np.ones_like(total),where=count>0)
    return free,avg,count

def floor_cap_keys(field,covered,shape):
    """Clip the z=0 lattice triangles; use the same edge IDs as the upper surface."""
    x,y=np.indices(np.array(shape[:2])-1)
    corners=np.stack([np.c_[x.ravel()+a,y.ravel()+b,np.zeros(x.size,dtype=int)]
                      for a,b in ((0,0),(1,0),(1,1),(0,1))],axis=1)
    ids=np.ravel_multi_index(np.moveaxis(corners,-1,0),shape)
    values=field.ravel()
    caps=[]
    for triangle in ((0,2,1),(0,3,2)):
        indices=ids[:,triangle]
        valid=covered.ravel()[indices].all(1)
        state=(values[indices]>0).astype(int)@np.array([1,2,4])
        for code in range(1,8):
            q=indices[valid&(state==code)]
            if not len(q):
                continue
            keys=[]
            for i in range(3):
                j=(i+1)%3
                inside=bool(code&(1<<i))
                other=bool(code&(1<<j))
                if inside:
                    keys.append(np.c_[q[:,i],q[:,i]])
                if inside!=other:
                    keys.append(np.sort(q[:,[i,j]],axis=1))
            polygon=np.stack(keys,axis=1)
            for j in range(1,len(keys)-1):
                caps.append(polygon[:,[0,j,j+1]])
    return caps

def projective_surface(val,count,lo,shape,pitch=PITCH,*,cap_floor=False):
    """March tetrahedra and optionally triangulate the exact calibrated planar base."""
    field=-val.reshape(shape)
    covered=count.reshape(shape)>0
    if cap_floor and abs(lo[2])>FLOOR_EPS:
        raise ValueError('A capped surface must start exactly on the calibrated board plane.')
    offsets=np.array([[0,0,0],[1,0,0],[1,1,0],[0,1,0],[0,0,1],[1,0,1],[1,1,1],[0,1,1]])
    size=np.array(shape)-1
    def slices(a):
        return tuple(slice(x,x+y) for x,y in zip(a,size))
    valid=np.logical_and.reduce([covered[slices(a)] for a in offsets])
    signs=np.stack([field[slices(a)]>0 for a in offsets],axis=-1)
    loc=np.argwhere(valid & signs.any(-1) & ~signs.all(-1))
    if not len(loc):
        return o3d.geometry.TriangleMesh()
    signs=signs[tuple(loc.T)]
    tetra=((0,5,1,6),(0,1,2,6),(0,2,3,6),(0,3,7,6),(0,7,4,6),(0,4,5,6))
    edges=[]
    for tet in tetra:
        state=signs[:,tet].astype(int)@np.array([1,2,4,8])
        xyz=offsets[list(tet)]
        for code in range(1,15):
            bases=loc[state==code]
            if not len(bases):
                continue
            pos=[i for i in range(4) if code&(1<<i)]
            neg=[i for i in range(4) if not code&(1<<i)]
            if len(pos)==2:
                a,b=pos;c,d=neg
                pair=[[a,c],[a,d],[b,d],[b,c]]
            else:
                pair=[[a,b] for a in pos for b in neg]
            pair=np.array(pair)
            middle=xyz[pair].mean(1)
            outward=xyz[neg].mean(0)-xyz[pos].mean(0)
            if np.cross(middle[1]-middle[0],middle[2]-middle[0])@outward<0:
                pair=pair[::-1]
            for tri in ([[0,1,2],[0,2,3]] if len(pair)==4 else [[0,1,2]]):
                coords=bases[:,None,None,:]+xyz[pair[tri]][None]
                ids=np.ravel_multi_index(np.moveaxis(coords,-1,0),shape)
                edges.append(np.sort(ids,axis=2))
    if cap_floor:
        edges.extend(floor_cap_keys(field,covered,shape))
    keys,faces=np.unique(np.concatenate(edges).reshape(-1,2),axis=0,return_inverse=True)
    values=field.ravel()[keys]
    weight=np.divide(values[:,0],values[:,0]-values[:,1],out=np.zeros(len(keys)),
                     where=keys[:,0]!=keys[:,1])
    a,b=[np.array(np.unravel_index(k,shape)).T for k in keys.T]
    points=lo+(a+(b-a)*weight[:,None])*pitch
    return clean(mesh(points,faces.reshape(-1,3)),10)

def precise_closure(prior, points, frames, cal, step=.55):
    """Adapted from simulation/E201/plate_closure.py, origin/Kabigon c92c628."""
    p=points
    lo=np.floor((np.min(p,axis=0)-2.2)/step)*step
    lo[2]=0.
    hi=np.max(p,axis=0)+2.2
    dims=tuple(np.ceil((hi-lo)/step).astype(int)+1)
    if min(dims)<2 or np.prod(dims)>12_000_000:
        raise ValueError('S08 网格范围异常，请检查底板及物体裁剪参数')
    grid=lo+np.indices(dims).reshape(3,-1).T*step
    free,_,_=rays(grid,frames,cal)
    tracer=scene(prior)
    val=np.empty(len(grid),np.float32)
    for ids in np.array_split(np.arange(len(grid)),1+len(grid)//85000):
        t=o3d.core.Tensor(grid[ids].astype('float32'))
        val[ids]=tracer.compute_signed_distance(t,nthreads=1,nsamples=3).numpy()
    measured_free=(free>=3)
    val=ndi.gaussian_filter(np.clip(val,-3.,3.).reshape(dims),sigma=.36).ravel()
    val[measured_free]=np.maximum(val[measured_free],.10)
    val=np.copysign(np.maximum(abs(val),.023),val)
    m=projective_surface(val,np.ones_like(val,bool),lo,dims,step,cap_floor=True)
    if not m.has_triangles():
        raise ValueError('S08 未生成曲面，请检查输入点云和底板方向')
    ids,_,area=m.cluster_connected_triangles();sizes=np.asarray(area)
    if len(sizes)>1:
        m.remove_triangles_by_mask(sizes[np.asarray(ids)]<.003*sizes.max())
        m.remove_unreferenced_vertices()
    m=clean(m,40)
    if m.is_orientable():
        m.orient_triangles()
        vertices=np.asarray(m.vertices);faces=np.asarray(m.triangles)
        signed=np.einsum('ij,ij->i',vertices[faces[:,0]],np.cross(vertices[faces[:,1]],vertices[faces[:,2]])).sum()
        if signed<0:
            m.triangles=o3d.utility.Vector3iVector(faces[:,::-1].copy())
    return m
