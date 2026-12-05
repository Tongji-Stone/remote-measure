"""Incremental experimental 3-D preview from completed Gray-code views.

The output is for operator feedback, not a validated watertight measurement.
"""
import argparse
import hashlib
import json
import os
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from automatic_marker_merge import read_calibration
from calibration_target import CalibrationTarget
from paper_turntable import pnp, depth_errors
from reconstruct_object import decode, image, triangulate, save_ply


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scan', type=Path); ap.add_argument('calibration', type=Path)
    ap.add_argument('--columns', type=int, default=15); ap.add_argument('--rows', type=int, default=15)
    ap.add_argument('--square-size', type=float, default=10); ap.add_argument('--marker-size', type=float, default=7)
    ap.add_argument('--radius', type=float, default=90); ap.add_argument('--clearance', type=float, default=1.5)
    ap.add_argument('--step', type=int, default=4); ap.add_argument('--bits', type=int, choices=(0, 1, 2), default=0)
    args = ap.parse_args()
    if args.step < 1 or args.radius <= 0 or args.clearance < 0:
        ap.error('请检查采样间隔、裁剪半径和离板距离')
    cv2.setNumThreads(2)
    import open3d as o3d
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    scan = args.scan.resolve(); cal = args.calibration.resolve()
    for attempt in range(10):
        try:
            session = json.loads((scan/'session.json').read_text(encoding='utf8'))
            break
        except (OSError, ValueError):
            if attempt == 9: raise
            time.sleep(.1)
    if session.get('projector_pixels', [1280, 720]) != [1280, 720]:
        raise ValueError('预览仅支持 1280×720 结构光序列')
    views = [v for v in session['views'] if v.get('status') == 'complete' and
             (v.get('nominal_angle_degrees') is None or abs(v['nominal_angle_degrees']) < 360)]
    if not views: raise ValueError('没有完整视角')
    model = read_calibration(cal); K = model['cam_int']; dist = model['cam_dist']
    fs=cv2.FileStorage(cal.read_text(encoding='utf8'),cv2.FILE_STORAGE_READ|cv2.FILE_STORAGE_MEMORY)
    camera_shape=fs.getNode('img_shape').mat(); projector_shape=fs.getNode('proj_shape').mat();fs.release()
    if projector_shape is not None and tuple(projector_shape.ravel().astype(int)) != (720,1280):
        raise ValueError('标定投影尺寸与采集不一致')
    target = CalibrationTarget(SimpleNamespace(board='charuco', columns=args.columns, rows=args.rows,
        square_size=args.square_size, marker_size=args.marker_size, dictionary='DICT_5X5_250', legacy_pattern=False))
    usb_cal = cal.with_name(cal.stem+'_usb.xml'); stereo_file = cal.with_name(cal.stem+'_stereo.json')
    color_model = None
    if usb_cal.is_file() and stereo_file.is_file():
        stereo = json.loads(stereo_file.read_text(encoding='utf8'))
        if stereo.get('coordinate_transform') != 'X_usb = R @ X_hik + T':
            raise ValueError('彩色相机外参方向不受支持')
        color_model = (read_calibration(usb_cal), np.asarray(stereo['rotation']), np.asarray(stereo['translation_mm']))
    output = scan/'live_preview'; output.mkdir(exist_ok=True)
    signature = hashlib.sha256(cal.read_bytes() + Path(__file__).read_bytes() +
        json.dumps(vars(args), default=str, sort_keys=True).encode() +
        (usb_cal.read_bytes() if color_model else b'') + (stereo_file.read_bytes() if color_model else b''))
    pieces=[]; colors=[]; cameras=[]; descriptions=[]; ray_frames=[]; color_points=[]; color_values=[]
    for v in views:
        folder = scan/v['folder']
        version=signature.copy()
        for path in sorted(folder.glob('graycode_*.png')) + ([folder/'texture.png'] if (folder/'texture.png').exists() else []):
            stat=path.stat();version.update(f'{path.name}:{stat.st_size}:{stat.st_mtime_ns}'.encode())
        cache = output/(v['folder']+'_'+version.hexdigest()[:16]+'.npz')
        if cache.exists():
            with np.load(cache) as d:
                points, rgb, camera = d['points'], d['rgb'], d['camera']
                H, color_valid = d['pose'], d['color_valid']
                projector_error_median = float(d['projector_error_median'])
        else:
            try:
                world, pixels, ids = target.observe(image(folder/'graycode_42.png'), markers=True)
                H, inliers = pnp(world, pixels, K, dist)
                if len(inliers) < 12: raise ValueError('底板有效角点不足')
                decoded=decode(folder,(1280,720),args.step,args.bits)
                if camera_shape is not None and tuple(camera_shape.ravel().astype(int)) != tuple(decoded['shape']):
                    raise ValueError('相机图像尺寸与标定不一致')
                xyz, front=triangulate(decoded,K,dist,model['proj_int'],model['proj_dist'],model['rotation'],model['translation'])
            except (ValueError, OSError, cv2.error) as exc:
                descriptions.append(v['folder']+': '+str(exc));continue
            cp=decoded['camera_pixels'][front]; pp=decoded['projector_pixels'][front]
            _, ep=depth_errors(xyz,model,cp,pp)
            projector_error_median = float(np.median(ep))
            board=(xyz-H[:3,3])@H[:3,:3]
            camera=-H[:3,:3].T@H[:3,3]; sign=1 if camera[2]>=0 else -1
            height=sign*board[:,2]
            center=np.array([args.columns*args.square_size/2,args.rows*args.square_size/2])
            mask=(height>args.clearance)&(height<160)&(np.linalg.norm(board[:,:2]-center,axis=1)<args.radius)&(ep<1.5)
            points=board[mask].astype(np.float32)
            brightness=decoded['brightness'][front][mask]; rgb=np.repeat(brightness[:,None],3,axis=1)
            color_valid=np.zeros(len(points),dtype=bool)
            texture=folder/'texture.png'
            if color_model and texture.is_file() and len(points):
                u, R, t=color_model; image_color=cv2.imdecode(np.fromfile(str(texture),np.uint8),cv2.IMREAD_COLOR)
                xyz_selected=xyz[mask]; uv=cv2.projectPoints(xyz_selected,cv2.Rodrigues(R)[0],t,u['cam_int'],u['cam_dist'])[0].reshape(-1,2)
                px=np.rint(uv[:,0]).astype(int); py=np.rint(uv[:,1]).astype(int); z=(xyz_selected@R.T+t)[:,2]
                h,w=image_color.shape[:2]; valid=(z>0)&(px>=0)&(px<w)&(py>=0)&(py<h)
                # Reject points hidden behind a closer observed surface in the colour camera.
                indices=np.flatnonzero(valid)
                if len(indices):
                    cell=py[indices]*w+px[indices]
                    depth=np.full(h*w,np.inf,dtype=np.float32)
                    np.minimum.at(depth,cell,z[indices])
                    color_valid[indices]=z[indices]<=depth[cell]+2.0
                rgb[color_valid]=image_color[py[color_valid],px[color_valid],::-1]
            np.savez_compressed(cache, points=points, rgb=rgb, camera=camera, pose=H,
                                color_valid=color_valid, projector_error_median=projector_error_median)
        if len(points)<30:
            descriptions.append(f"{v['folder']}: 物体点 {len(points)}，投影重投影误差中位数 {projector_error_median:.1f} px（阈值 1.5 px）"); continue
        # Per-view normals face that view's camera; this is required for Poisson.
        cloud=o3d.geometry.PointCloud();cloud.points=o3d.utility.Vector3dVector(points.astype(float));cloud.colors=o3d.utility.Vector3dVector(rgb.astype(float)/255)
        cloud=cloud.voxel_down_sample(0.8)
        cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3,max_nn=30))
        cloud.orient_normals_towards_camera_location(camera.astype(float))
        pieces.append(cloud);colors.append(len(points));cameras.append(camera)
        ray_frames.append({'p':points.astype(float), 'to_camera':H.copy()})
        if color_valid.any():
            color_points.append(points[color_valid].astype(float));color_values.append(rgb[color_valid].astype(float)/255.)
    if not pieces:
        raise ValueError('没有足够物体点；'+('；'.join(descriptions[:2]) if descriptions else '请检查底板、标定和裁剪参数'))
    fused=o3d.geometry.PointCloud()
    for part in pieces:fused+=part
    continuation = scan/'continuation.json'
    registration_note = ''
    if continuation.is_file():
        from moved_scan_registration import register_moved
        base_scan = Path(json.loads(continuation.read_text(encoding='utf8'))['base_scan'])
        base_file = base_scan/'live_preview'/'interactive_geometry.npz'
        with np.load(base_file) as saved:
            base_points=saved['points'].copy(); base_colors=saved['colors'].copy(); base_camera=saved['camera'].copy()
        base=o3d.geometry.PointCloud();base.points=o3d.utility.Vector3dVector(base_points.astype(float))
        base.colors=o3d.utility.Vector3dVector(base_colors.astype(float))
        base.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3,max_nn=30))
        base.orient_normals_towards_camera_location(base_camera.astype(float))
        base_ray_path=base_scan/'live_preview'/'s08_rays.npz'
        if not base_ray_path.is_file():
            raise ValueError('上一轮缺少 S08 视角数据，请先重新更新上一轮三维预览')
        with np.load(base_ray_path) as saved_rays:
            offsets=saved_rays['offsets']; positions=saved_rays['points']; poses=saved_rays['poses']
            base_frames=[{'p':positions[offsets[i]:offsets[i+1]].copy(), 'to_camera':pose.copy()} for i,pose in enumerate(poses)]
        with np.load(base_file) as saved_colors:
            base_color_points=saved_colors['color_points'].copy();base_color_values=saved_colors['color_values'].copy()
        try:
            transform,fitness,rmse=register_moved(fused,base)
            fused.transform(transform)
            for frame in ray_frames:
                frame['p']=frame['p']@transform[:3,:3].T+transform[:3,3]
                frame['to_camera']=frame['to_camera']@np.linalg.inv(transform)
            color_points=[p@transform[:3,:3].T+transform[:3,3] for p in color_points]
            fused += base
            ray_frames=base_frames+ray_frames
            if len(base_color_points):color_points.insert(0,base_color_points);color_values.insert(0,base_color_values)
            registration_note=f'已与上一轮配准：匹配 {fitness:.0%}，误差 {rmse:.2f} mm'
        except ValueError as exc:
            fused=base
            ray_frames=base_frames
            color_points=[base_color_points] if len(base_color_points) else []
            color_values=[base_color_values] if len(base_color_values) else []
            registration_note='新一轮未并入：'+str(exc)
            descriptions.append(registration_note)
        cameras=[base_camera]
    fused=fused.voxel_down_sample(.7)
    if len(fused.points)>100000:fused=fused.uniform_down_sample(int(np.ceil(len(fused.points)/100000)))
    save_ply(output/'points_before_filter.ply',np.asarray(fused.points),np.uint8(np.clip(np.asarray(fused.colors)*255,0,255)))
    # Preview retains the largest spatial component to limit lifted board and background.
    # Disconnected details can be lost, so the result must never replace raw observations.
    labels=np.asarray(fused.cluster_dbscan(eps=2.5,min_points=8,print_progress=False))
    counts=np.bincount(labels[labels>=0])
    if len(counts):
        fused=fused.select_by_index(np.flatnonzero(labels==int(np.argmax(counts))))
    points=np.asarray(fused.points);rgb=np.asarray(fused.colors)
    if len(points)<30: raise ValueError('预览去噪后物体点不足')
    save_ply(output/'points.ply', points, np.uint8(np.clip(rgb*255,0,255)))
    # S08 uses a positive-up board coordinate system, then restores original coordinates.
    from s08_precise import screened, precise_closure
    from scipy.spatial import cKDTree
    sign=1 if cameras[0][2]>=0 else -1
    coordinate=np.diag([1.,1.,sign,1.])
    s08_points=points.copy();s08_points[:,2]*=sign
    s08_normals=np.asarray(fused.normals).copy();s08_normals[:,2]*=sign
    s08_frames=[]
    for frame in ray_frames:
        q=frame['p'].copy();q[:,2]*=sign
        s08_frames.append({'p':q,'to_camera':frame['to_camera']@coordinate})
    if camera_shape is None: raise ValueError('S08 需要标定中的海康相机图像尺寸')
    s08_cal={'cam_int':K,'cam_dist':dist,'shape':tuple(camera_shape.ravel().astype(int))}
    prior,_=screened(s08_points,s08_normals)
    mesh=precise_closure(prior,s08_points,s08_frames,s08_cal,step=.55)
    vertex=np.asarray(mesh.vertices);vertex[:,2]*=sign
    if sign<0:mesh.triangles=o3d.utility.Vector3iVector(np.asarray(mesh.triangles)[:,::-1].copy())
    # S08 uses distance-weighted observed colour; exclude missing or occluded observations.
    color_points=np.vstack(color_points) if color_points else np.empty((0,3))
    color_values=np.vstack(color_values) if color_values else np.empty((0,3))
    if len(color_points):
        distances,indices=cKDTree(color_points).query(np.asarray(mesh.vertices),k=min(4,len(color_points)))
        if distances.ndim==1:distances=distances[:,None];indices=indices[:,None]
        weights=np.exp(-.5*((distances-distances[:,0,None])/.48)**2)
        vertex_color=np.einsum('ij,ijk->ik',weights,color_values[indices])/weights.sum(axis=1)[:,None]
        mesh.vertex_colors=o3d.utility.Vector3dVector(vertex_color.clip(0,1))
    else:
        distances,indices=cKDTree(points).query(np.asarray(mesh.vertices),k=1)
        mesh.vertex_colors=o3d.utility.Vector3dVector(rgb[indices])
    mesh.compute_vertex_normals()
    offsets=np.r_[0,np.cumsum([len(frame['p']) for frame in ray_frames])]
    np.savez_compressed(output/'s08_rays.npz',points=np.vstack([frame['p'] for frame in ray_frames]),
                        poses=np.stack([frame['to_camera'] for frame in ray_frames]),offsets=offsets)
    original=os.getcwd()
    try:
        os.chdir(output);o3d.io.write_triangle_mesh('surface_poisson_experimental.ply',mesh,write_vertex_colors=True)
    finally:os.chdir(original)
    # Keep actual geometry and the first successful camera position for the interactive UI.
    np.savez_compressed(output/'interactive_geometry.npz', points=points, colors=rgb,
                        vertices=np.asarray(mesh.vertices), triangles=np.asarray(mesh.triangles),
                        vertex_colors=np.asarray(mesh.vertex_colors), camera=cameras[0],
                        board_width=args.columns*args.square_size, board_height=args.rows*args.square_size,
                        board_square=args.square_size,color_points=color_points,color_values=color_values)
    # Static images remain available as exported previews.
    sign=1 if cameras[0][2]>=0 else -1
    def setup(ax):
        center=np.median(points,axis=0); direction=np.asarray(cameras[0])-center
        # View-only Z reflection puts the camera-facing side above the board.
        sign=1 if cameras[0][2]>=0 else -1
        ax.view_init(elev=np.degrees(np.arctan2(abs(direction[2]),np.hypot(*direction[:2]))),
                     azim=np.degrees(np.arctan2(direction[1],direction[0])));ax.set_axis_off()
        ax.patch.set_alpha(0)
        display_points=points.copy();display_points[:,2]*=sign
        low=np.percentile(display_points,1,axis=0);high=np.percentile(display_points,99,axis=0);mid=(low+high)/2;half=max(high-low)/2
        for setter, c in zip((ax.set_xlim,ax.set_ylim,ax.set_zlim),mid):setter(c-half,c+half)
        ax.set_box_aspect((1,1,1))
    fig=plt.figure(figsize=(6,4));ax=fig.add_subplot(projection='3d'); setup(ax)
    shown_points=points.copy();shown_points[:,2]*=sign
    stride=max(1,len(points)//20000);ax.scatter(*shown_points[::stride].T,c=rgb[::stride],s=.5,depthshade=False)
    fig.tight_layout();fig.savefig(output/'points.png',dpi=100,transparent=True);plt.close(fig)
    verts=np.asarray(mesh.vertices).copy();verts[:,2]*=sign;tri=np.asarray(mesh.triangles);vc=np.asarray(mesh.vertex_colors)
    fig=plt.figure(figsize=(6,4));ax=fig.add_subplot(projection='3d');setup(ax)
    if len(tri):
        facecolor=vc[tri].mean(axis=1) if len(vc)==len(verts) else np.tile([.7,.7,.7],(len(tri),1))
        ax.add_collection3d(Poly3DCollection(verts[tri],facecolors=facecolor,linewidths=0))
    fig.tight_layout();fig.savefig(output/'surface.png',dpi=100,transparent=True);plt.close(fig)
    # Composite transparent geometry over a subtle blue-black vertical gradient.
    from PIL import Image
    for name in ('points.png','surface.png'):
        path=output/name
        with Image.open(path) as image_preview:
            overlay=image_preview.convert('RGBA')
        width,height=overlay.size
        y=np.linspace(0,1,height)[:,None,None]
        top=np.array([25,43,66])[None,None,:]; bottom=np.array([6,12,23])[None,None,:]
        gradient=np.broadcast_to((top*(1-y)+bottom*y).astype(np.uint8),(height,width,3)).copy()
        background=Image.fromarray(gradient,'RGB').convert('RGBA')
        Image.alpha_composite(background,overlay).convert('RGB').save(path)

    report={'views':[v['folder'] for v in views], 'calibration':str(cal), 'colored':bool(color_model), 'points':len(points),
            'triangles':len(mesh.triangles), 'algorithm':'S08-PrecisePoisson adapted',
            's08_grid_step_mm':.55, 's08_ray_views':len(ray_frames), 'sampling_step':args.step, 'warnings':descriptions+['单视角板位姿拼接；泊松面包含推断，不可直接用于尺寸/体积',
            '预览只保留最大连通分量，可能丢掉分离的部件',
            '颜色遮挡基于采样点深度近似，多视角曝光尚未校正' if color_model else '缺少同名 USB 标定及双相机外参：使用灰度']}
    (output/'info.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
    print((registration_note+'；' if registration_note else '')+f"已更新 {len(pieces)}/{len(views)} 个视角"+('；部分视角未通过' if descriptions else '')+('' if color_model else '；缺少双相机标定，当前为灰度'),flush=True)

if __name__=='__main__':main()
