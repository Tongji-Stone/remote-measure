"""Resizable software-rendered point/mesh view; reconstruction coordinates stay unchanged."""
import math
import queue
import threading
import tkinter as tk
from tkinter import ttk

import numpy as np
from PIL import Image, ImageDraw, ImageTk


def render_preview(data, mesh, width, height, azimuth, elevation, zoom):
    target_width=max(2,int(width)); target_height=max(2,int(height))
    resolution=min(1.,900/target_width,900/target_height)
    width=max(2,round(target_width*resolution)); height=max(2,round(target_height*resolution))
    y=np.linspace(0,1,height)[:,None,None]
    top=np.array([25,43,66])[None,None,:]; bottom=np.array([6,12,23])[None,None,:]
    background=np.broadcast_to((top*(1-y)+bottom*y).astype(np.uint8),(height,width,3)).copy()
    image=Image.fromarray(background,'RGB'); draw=ImageDraw.Draw(image)
    points=np.asarray(data['points'],dtype=float)
    if not len(points): return image
    # ChArUco PnP may put the camera at negative board Z. Flip only the display Z.
    sign=1.0 if data['camera'][2]>=0 else -1.0
    p=points.copy();p[:,2]*=sign
    lo,hi=np.percentile(p,[1,99],axis=0); center=(lo+hi)/2
    # Keep a useful amount of the board plane visible beneath the object.
    center[2]=(min(0.0,lo[2])+hi[2])/2
    span=max(float(np.max(hi-lo))*1.45,hi[2]-min(0.,lo[2]),10.)/zoom
    az=math.radians(azimuth); el=math.radians(elevation)
    right=np.array([-math.sin(az), math.cos(az),0.])
    up=np.array([-math.sin(el)*math.cos(az),-math.sin(el)*math.sin(az),math.cos(el)])
    eye=np.array([math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el)])
    scale=min(width,height)*.78/span
    def project(values):
        delta=values-center
        return np.column_stack((width/2+delta@right*scale,height/2-delta@up*scale,delta@eye))
    # A fine grid denotes the actual XY plane; clip to board extents (15 x 15, 10 mm).
    bw=float(data.get('board_width',150.));bh=float(data.get('board_height',150.));square=float(data.get('board_square',10.))
    xlo=max(0.,center[0]-span);xhi=min(bw,center[0]+span)
    ylo=max(0.,center[1]-span);yhi=min(bh,center[1]+span)
    if xlo < xhi and ylo < yhi:
        for x in np.arange(math.ceil(xlo/square)*square,xhi+.01,square):
            q=project(np.array([[x,ylo,0.],[x,yhi,0.]]));draw.line([tuple(q[0,:2]),tuple(q[1,:2])],fill=(49,72,92),width=1)
        for yy in np.arange(math.ceil(ylo/square)*square,yhi+.01,square):
            q=project(np.array([[xlo,yy,0.],[xhi,yy,0.]]));draw.line([tuple(q[0,:2]),tuple(q[1,:2])],fill=(49,72,92),width=1)
    if mesh:
        verts=np.asarray(data['vertices'],dtype=float).copy();verts[:,2]*=sign
        triangles=np.asarray(data['triangles'],dtype=int)
        colors=np.asarray(data['vertex_colors'])
        coords=project(verts);z=coords[triangles,2].mean(axis=1)
        facecolors=(colors[triangles].mean(axis=1) if len(colors)==len(verts) else np.full((len(triangles),3),.7))
        facecolors=np.uint8(np.clip(facecolors*255,0,255))
        for idx in np.argsort(z):
            poly=coords[triangles[idx],:2]
            if np.isfinite(poly).all(): draw.polygon([tuple(v) for v in poly],fill=tuple(facecolors[idx]))
    else:
        colors=np.asarray(data['colors']);coords=project(p)
        order=np.argsort(coords[:,2]);step=max(1,int(math.ceil(len(order)/30000)))
        for idx in order[::step]:
            px,py=coords[idx,:2]
            if 0<=px<width and 0<=py<height:
                color=tuple(np.uint8(np.clip(colors[idx]*255,0,255)))
                draw.ellipse((px-1,py-1,px+1,py+1),fill=color)
    if image.size != (target_width,target_height):
        image=image.resize((target_width,target_height),Image.Resampling.BILINEAR)
    return image


class Interactive3DPreview(ttk.Frame):
    def __init__(self, parent, title, mesh=False):
        super().__init__(parent)
        self.mesh=mesh;self.name=title;self.data=None;self.scan=None
        self.azimuth=-45.;self.elevation=35.;self.zoom=1.;self.initial=(-45.,35.)
        self.last_pointer=None;self.generation=0
        self.requests=queue.Queue(maxsize=1);self.results=queue.Queue(maxsize=1)
        header=ttk.Frame(self);header.pack(fill='x')
        ttk.Label(header,text=title).pack(side='left')
        ttk.Button(header,text='重置视角',command=self.reset_view).pack(side='right')
        self.canvas=tk.Canvas(self,bg='#101820',width=1,height=1,highlightthickness=0)
        self.canvas.pack(fill='both',expand=True)
        self.image_id=self.canvas.create_image(0,0,anchor='nw')
        self.text_id=self.canvas.create_text(0,0,text='等待采集',fill='#d7dee8')
        self.photo=None
        self.canvas.bind('<Configure>',lambda e:self.render())
        self.canvas.bind('<ButtonPress-1>',self._press)
        self.canvas.bind('<B1-Motion>',self._drag)
        self.canvas.bind('<MouseWheel>',self._wheel)
        threading.Thread(target=self._worker,daemon=True).start()
        self.after(60,self._poll)

    def _press(self,event):self.last_pointer=(event.x,event.y)
    def _drag(self,event):
        if self.last_pointer:
            dx,dy=event.x-self.last_pointer[0],event.y-self.last_pointer[1]
            self.azimuth-=dx*.6;self.elevation=max(-85.,min(85.,self.elevation+dy*.5))
            self.last_pointer=(event.x,event.y);self.render()
    def _wheel(self,event):
        self.zoom=max(.25,min(8.,self.zoom*(1.15 if event.delta>0 else 1/1.15)));self.render()
    def reset_view(self):
        self.azimuth,self.elevation=self.initial;self.zoom=1.;self.render()
    def show_geometry(self,data,scan):
        is_new=self.scan!=scan;self.scan=scan;self.data=data
        center=np.median(data['points'],axis=0);camera=np.asarray(data['camera'])-center
        az=math.degrees(math.atan2(camera[1],camera[0]))
        # Present the object as above the XY board regardless of raw board normal.
        el=math.degrees(math.atan2(abs(camera[2]),math.hypot(camera[0],camera[1])))
        self.initial=(az,max(20.,min(70.,el)))
        if is_new:self.azimuth,self.elevation=self.initial;self.zoom=1.
        self.render()
    def render(self,**_):
        w=self.canvas.winfo_width();h=self.canvas.winfo_height()
        self.canvas.coords(self.text_id,w//2,h//2)
        if self.data is None or not self.winfo_ismapped() or min(w,h)<5:return
        self.generation+=1
        request=(self.generation,self.data,self.mesh,w,h,self.azimuth,self.elevation,self.zoom)
        try:self.requests.get_nowait()
        except queue.Empty:pass
        try:self.requests.put_nowait(request)
        except queue.Full:pass
    def _worker(self):
        while True:
            gen,data,mesh,w,h,az,el,zoom=self.requests.get()
            try: result=(gen,render_preview(data,mesh,w,h,az,el,zoom),None)
            except Exception as exc:result=(gen,None,str(exc))
            try:self.results.get_nowait()
            except queue.Empty:pass
            try:self.results.put_nowait(result)
            except queue.Full:pass
    def _poll(self):
        try:
            gen,img,error=self.results.get_nowait()
            if gen==self.generation:
                if img is not None:
                    self.photo=ImageTk.PhotoImage(img,master=self.canvas)
                    self.canvas.itemconfigure(self.image_id,image=self.photo)
                    self.canvas.itemconfigure(self.text_id,text='')
                elif error:
                    self.canvas.itemconfigure(self.text_id,text='预览失败：'+error)
        except queue.Empty:pass
        if self.winfo_exists():self.after(60,self._poll)
