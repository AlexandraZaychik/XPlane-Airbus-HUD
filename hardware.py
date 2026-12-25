"""Convert the user-supplied FBW LOD01 HUD to ToLiss OBJ8 attachments."""
import json
from pathlib import Path
import numpy as np
import re
from math import sin,cos,tau,pi,hypot
from PIL import Image,ImageFont,ImageDraw

# Coordinates in metres in the cockpit_INN attachment frame, +Z aft.
PANEL=(-.518,.375,-4.410)
def xyz(v): return ' '.join(f'{k:.7f}' for k in v)
def translate(p): return f'ANIM_trans {xyz(p)} {xyz(p)}'
panelrot='ANIM_rotate 1 0 0 -18 -18'

class Mesh:
    def __init__(self,vbase=0,ibase=0):
        self.v=[]; self.i=[]; self.cmd=[]
        self.vbase=vbase; self.ibase=ibase; self.start=ibase
    def polygon(self,points,n=(0,0,1),uv=(.05,.1)):
        base=self.vbase+len(self.v)
        for j,p in enumerate(points):
            coord=uv if len(uv)==2 else uv[j]
            self.v.append(f'VT {xyz(p)} {xyz(n)} {xyz(coord)}')
        for j in range(1,len(points)-1):
            self.i.extend((base,base+j+1,base+j))
    def box(self,x,y,z,w,h,d,uv=(.05,.1)):
        a,b=x-w/2,x+w/2; c,e=y-h/2,y+h/2; f,g=z-d/2,z+d/2
        for pts,n in [
            ([(a,c,g),(b,c,g),(b,e,g),(a,e,g)],(0,0,1)),
            ([(b,c,f),(a,c,f),(a,e,f),(b,e,f)],(0,0,-1)),
            ([(a,c,f),(a,c,g),(a,e,g),(a,e,f)],(-1,0,0)),
            ([(b,c,g),(b,c,f),(b,e,f),(b,e,g)],(1,0,0)),
            ([(a,e,g),(b,e,g),(b,e,f),(a,e,f)],(0,1,0)),
            ([(a,c,f),(b,c,f),(b,c,g),(a,c,g)],(0,-1,0))]:
            self.polygon(pts,n,uv)
    def surface(self, rings, uv):
        # Each closed ring is counterclockwise viewed from the end of the axis.
        # Duplicate the seam between profile segments to preserve hard edges.
        from math import hypot
        for a,b in zip(rings,rings[1:]):
            base=len(self.v)
            for j,(p,q) in enumerate(zip(a,b)):
                u,v=a[j-1],a[(j+1)%len(a)]
                if u==v: u,v=b[j-1],b[(j+1)%len(a)]
                x,y,z=[s-t for s,t in zip(v,u)]
                h,k,l=[s-t for s,t in zip(q,p)]
                n=(y*l-z*k,z*h-x*l,x*k-y*h)
                length=hypot(*n)
                normal=xyz(t/length for t in n)
                for pt in (p,q):
                    self.v.append(f'VT {xyz(t*.001 for t in pt)} {normal} {xyz(uv)}')
            for j in range(len(a)):
                p=base+2*j; q=base+2*((j+1)%len(a))
                if a[j]!=a[(j+1)%len(a)]: self.i.extend((p,q+1,q))
                if b[j]!=b[(j+1)%len(a)]: self.i.extend((p,p+1,q+1))

    def turn(self,origin,profile,uv,axis='z',count=48,flute=0):
        # Millimetres. Profile pairs are (axial distance, radius).
        def point(i,d,r):
            angle=tau*i/count+tau/4
            if i%2 and r: r-=flute
            x,y=r*cos(angle),r*sin(angle)
            local={'x':(d,x,y),'y':(y,d,x),'z':(x,y,d)}[axis]
            return tuple(a+b for a,b in zip(origin,local))
        self.surface([[point(i,d,r) for i in range(count)] for d,r in profile],uv)

    def shell(self,center,w,h,r,depth,bevel,uv):
        x,y,z=center
        def outline(shrink,d):
            for j,(sx,sy) in enumerate([(1,1),(-1,1),(-1,-1),(1,-1)]):
                for i in range(9):
                    t=tau*(j+i/8)/4
                    yield (x+sx*(w/2-r)+(r-shrink)*cos(t),
                           y+sy*(h/2-r)+(r-shrink)*sin(t),z+d)
        b=bevel
        rings=[list(outline(k,d)) for k,d in [(b,0),(0,b),(0,depth-b),(.3*b,depth-.3*b),(b,depth)]]
        self.surface(rings,uv)
        for ring,n in [(rings[0][::-1],-1),(rings[-1],1)]:
            self.polygon([tuple(v*.001 for v in p) for p in ring],(0,0,n),uv)

    def flush(self,*cmd):
        self.cmd.extend(cmd)
        end=self.ibase+len(self.i)
        if end>self.start: self.cmd.append(f'TRIS {self.start} {end-self.start}')
        self.start=end
    def indices(self):
        bulk=len(self.i)//10*10
        return ['IDX10 '+' '.join(map(str,self.i[j:j+10])) for j in range(0,bulk,10)]+[f'IDX {i}' for i in self.i[bulk:]]
    def export(self,glass=False):
        self.flush()
        header=['I','800','OBJ','','GLOBAL_cockpit_lit','TEXTURE ToLissHUD.png']
        if glass: header+=['BLEND_GLASS']
        else: header+=['TEXTURE_LIT ToLissHUD_LIT.png']
        header+=[f'POINT_COUNTS {len(self.v)} 0 0 {len(self.i)}']
        return ('\n'.join(header+self.v+self.indices()+self.cmd)+'\n').encode()

# Atlas swatches for painted metal, anodized fittings and glass.
BLACK,DARK,BODY,RIM,STEEL,LIGHT,INK,GLASS,EDGE=[((i+.5)/10,.15) for i in range(9)]
# A339 captain manipulator centres relative to the brightness rheostat.
SWITCH_X,BUTTON_X=-.0228,.02335
def atlas(folder):
    # Shared combiner face and bevel. Keep tint low over dark cockpit surfaces.
    face,edge=(18,22,23,10),(39,48,49,45)
    im=Image.new('RGBA',(2048,1024),(65,81,97,255))
    pen=ImageDraw.Draw(im)
    for i,color in enumerate(['#161c23','#293340','#425264','#667686','#9ea8b0','#ced1cc','#fff6de',
                              face,edge,'#ab2721']):
        pen.rectangle((i*205,550,i*205+204,1024),fill=color)
    # Map the 102 x 46 mm face to the upper half of the texture.
    from math import pi
    def pos(x,y): return (round(1024+x*2048/102),round(256-y*512/46))
    def bounds(x,y,r): return (*pos(x-r,y+r),*pos(x+r,y-r))
    ink='#f7f3de'
    for x,y,txt in [(SWITCH_X*1000,13.4,'NORM'),(SWITCH_X*1000,-13.4,'X-WIND'),(0,16.4,'HUD'),
                    (-10,-10.9,'OFF'),(10,-10.9,'BRT'),(BUTTON_X*1000,13.4,'DECLUTTER')]:
        # Draw in physical aspect ratio before packing into the atlas.
        font=ImageFont.truetype('arialbd.ttf',96 if txt=='HUD' else 80)
        tile=Image.new('RGBA',(740,125))
        ImageDraw.Draw(tile).text((370,62),txt,font=font,fill=ink,anchor='mm')
        tile=tile.resize((740,69),Image.Resampling.LANCZOS)
        a,b=pos(x,y)
        im.alpha_composite(tile,(a-370,b-34))
    for x,r in [(SWITCH_X*1000,9.5),(0,9.4),(BUTTON_X*1000,10.1)]:
        pen.ellipse(bounds(x,0,r),fill='#26313b')
    for i in range(301):
        t=pi*(.85+i/300*1.27)
        pen.ellipse(bounds(11.5*cos(t),-11.5*sin(t),.32),fill=ink)
    pen.polygon([pos(9.55,-3.4),pos(12.65,-4.3),pos(9.6,-6.9)],fill=ink)
    im.save(folder/'ToLissHUD.png')
    # Recover antialiased lettering from the painted face only. Match ToLiss text_LIT.
    mask=im.crop((0,0,2048,512)).getchannel('R').point(
        lambda r: max(0,(r-65)*255/(247-65)))
    lit=Image.new('RGB',im.size)
    lit.paste('#ff9659',(0,0,2048,512),mask)
    # Full backlight only on the index. A faint spill on the fittings keeps the
    # two controls locatable without lighting the caps or the shared HUD arm.
    glow=ImageDraw.Draw(lit)
    glow.rectangle((1250,800,1410,970),fill='#ff9659')
    glow.rectangle((640,580,1000,735),fill='#150f0b')
    lit.save(folder/'ToLissHUD_LIT.png')

# FBW's MSFS export uses clockwise indices, byte normals, interleaved buffers
# and a cockpit coordinate system rotated 180 degrees about the vertical.
SOURCE=Path(__file__).parent/'third_party/fbw320-hud/A320_NEO_INTERIOR_LOD01.gltf'
AXIS=np.array([-1.,1.,-1.])
OFFSET=np.array([.07028,-1.4484,7.5608])
ARM='ARM1_L'
LOCK='ARM1_LOCK_L'
FRAME='HUD_SCREEN_FRAME_L'
PANE='HUD_SCREEN_L'

class Interior:
    def __init__(self,calibra=False):
        self.mount=OFFSET+A330_SHIFT if calibra else OFFSET
        self.calibra=calibra
        self.doc=json.loads(SOURCE.read_bytes())
        buf,=self.doc['buffers']
        if buf['uri']!=SOURCE.with_suffix('.bin').name: raise ValueError('Expected matching LOD01 buffer')
        self.data=SOURCE.with_suffix('.bin').read_bytes()
        if len(self.data)!=buf['byteLength']: raise ValueError('Incomplete cockpit buffer')
        self.nodes={n['name']:n for n in self.doc['nodes'] if 'name' in n}
        self.anim={a['name']:a for a in self.doc['animations']}

    def read(self,index):
        a=self.doc['accessors'][index]
        b=self.doc['bufferViews'][a['bufferView']]
        dt=np.dtype({5126:'<f4',5123:'<u2',5120:'i1',5125:'<u4'}[a['componentType']])
        w=1 if a['type']=='SCALAR' else int(a['type'][-1])
        return np.ndarray((a['count'],w),dt,self.data,b.get('byteOffset',0)+a.get('byteOffset',0),
                          (b.get('byteStride',w*dt.itemsize),dt.itemsize))

    def position(self,name):
        return AXIS*self.nodes[name].get('translation',[0,0,0])

    def emit(self,m,name,uv,offset=None,rotation=None,scale=1):
        node=self.nodes[name]
        prim,=self.doc['meshes'][node['mesh']]['primitives']
        attr=prim['attributes']
        pts=self.read(attr['POSITION'])*AXIS
        normals=self.read(attr['NORMAL'])[:,:3]*AXIS
        normals/=np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1)
        if rotation is not None:
            pts=pts@rotation.T
            normals=normals@rotation.T
        pts=pts*scale+(self.position(name) if offset is None else offset)
        if self.calibra and name==PANE:
            # Extend along the tilted pane below its hinge, preserving thickness.
            pts[:,2]-=.06993*pts[:,1]*(A330_HEIGHT-1)
            pts[:,1]*=A330_HEIGHT
        ids=self.read(prim['indices']).ravel().astype(int)
        assert ids.max()<len(pts) and len(ids)%3==0
        if name==PANE:
            # Split edges to keep atlas coordinates constant across each triangle.
            for tri in ids.reshape(-1,3):
                a,b,c=pts[tri]
                normal=np.cross(b-a,c-a)
                length=np.linalg.norm(normal)
                if length<1e-12: continue
                normal/=length
                color=uv if abs(normal[2])>.9 else EDGE
                for point in pts[tri]:
                    m.i.append(len(m.v))
                    m.v.append(f'VT {xyz(point)} {xyz(normal)} {xyz(color)}')
            return
        m.i.extend((ids+len(m.v)).tolist())
        for p,n in zip(pts,normals):
            color=uv
            m.v.append(f'VT {xyz(p)} {xyz(n)} {xyz(color)}')

    def joint(self,name):
        a=self.anim[name]
        s,=a['samplers']
        times=self.read(s['input']).ravel()
        q=self.read(s['output'])
        assert np.max(np.abs(q[:,1:3]))<.0001
        angles=-np.degrees(np.unwrap(2*np.arctan2(q[:,0],q[:,3])))
        # Only keep keys at changes of angular velocity.
        keys=[0,*list(np.flatnonzero(abs(np.diff(angles,2))>.01)+1),len(times)-1]
        origin=self.position(name)+(self.mount if name==ARM else 0)
        return ['ANIM_begin',translate(origin),'ANIM_rotate_begin 1 0 0 ToLissHUD/stow',
                *(f'ANIM_rotate_key {times[i]/times[-1]:.6f} {angles[i]:.4f}' for i in keys),
                'ANIM_rotate_end']

# A339 deployed pane measures 242 x 207 mm, centre ~12 mm above eye.
# Move the roof assembly only. Keep the controls on the glareshield.
# v3: median of FCU, glareshield, overhead and throttle quadrant offsets
# from v2 in cockpit axes (right/up/aft), in metres. Panel stays on its fascia.
A330_SHIFT=np.array([-.037,.069,.073])
A330_HEIGHT=1.15
A332_MOUNT=(.04,1.06,19.45)
A332_OFFSET=np.array(A332_MOUNT)*.3048
# A330_int3.obj: centre between the inner lamp bezels. Follow the -18 deg
# fascia plane, with the back of the 4 mm housing recessed by 0.75 mm.
A332_PANEL_X=(-.55207-.39613)/2
A332_PANEL_Y=.83075
A332_PANEL_Z=1.91406-(A332_PANEL_Y-.81837)*np.tan(np.deg2rad(18))+.00025
A332_PANEL=np.array([A332_PANEL_X,A332_PANEL_Y,A332_PANEL_Z])-A332_OFFSET

def panel(m,src,calibra=False):
    light='sim/cockpit2/electrical/instrument_brightness_ratio_manual[13]' if calibra else 'ckpt/brt/fcu'

    m.flush('ANIM_begin',translate(A332_PANEL if calibra else PANEL),panelrot,f'ATTR_light_level 0 1 {light} 1500')
    # Crop the blank atlas margins to fit the tapered A332 glareshield.
    # Keep physical label, switch and click-target spacing unchanged.
    w,h,screw=(94,44,17) if calibra else (106,50,19)
    m.shell((0,0,-1),w,h,4,6,1.3,BODY)
    x,y=(w-4)/2000,(h-4)/2000
    corners=[(-x,-y),(x,-y),(x,y),(-x,y)]
    m.polygon([(u,v,.0051) for u,v in corners],
              uv=[(.5+u/.102,.75+v/.092) for u,v in corners])
    m.turn((-12.5,screw,5),[(0,2.9),(.6,2.9),(1,2.5),(1.2,0)],STEEL)
    m.shell((-12.5,screw,6.2),3.6,.65,.3,.16,.05,BLACK)
    # Un-tilt FBW's glareshield and fit the controls to the ToLiss faceplate.
    t=.301
    R=np.array([[1,0,0],[0,cos(t),-sin(t)],[0,sin(t),cos(t)]])
    knob='KNOB_EFIS_HUD_L_BRIGHTNESS'
    button='PUSH_EFIS_HUD_L_DECLUTTER'
    switch='SWITCH_EFIS_HUD_L_XWIND'
    for name,x,depth,col,k in [(button,BUTTON_X,.0055,RIM,1.22),(switch,SWITCH_X,.0046,STEEL,.97)]:
        src.emit(m,'BASE_'+name,(col[0],.35),np.array([x,0,depth])-k*R@src.position(name),R,k)
    m.flush()
    m.flush('ANIM_begin',translate((SWITCH_X,0,.0046)),'ANIM_rotate 1 0 0 5.7 45.7 0 1 ToLissHUD/xwind_active')
    src.emit(m,switch,LIGHT,(0,0,.001),R,.72)
    m.flush()
    m.flush('ANIM_end','ANIM_begin',translate((BUTTON_X,0,.0055)),'ANIM_trans 0 0 0 0 0 -0.0031 0 1 ToLissHUD/pressed')
    src.emit(m,button,DARK,0,R,1.22)
    m.flush()
    m.flush('ANIM_end','ANIM_begin','ANIM_rotate 0 0 1 117 -117 0 1 ToLissHUD/brightness')
    yaw=-.0304
    Y=np.array([[cos(yaw),0,sin(yaw)],[0,1,0],[-sin(yaw),0,cos(yaw)]])
    # Center the molded index groove on the local +Y axis.
    angle=-tau*136/360
    Z=np.array([[cos(angle),-sin(angle),0],[sin(angle),cos(angle),0],[0,0,1]])
    src.emit(m,knob,DARK,(0,0,.0053),Z@R@Y,.79)
    m.shell((0,2.4,20),1.25,5.1,.55,.88,.12,INK)
    m.flush()
    m.flush('ANIM_end','ATTR_light_level_reset','ANIM_end')

def generate(folder,calibra=False):
    atlas(folder)
    src=Interior(calibra)
    m=Mesh()
    m.flush('ATTR_no_shadow','ANIM_begin',translate(src.mount))
    for part,col in [('BASE',DARK),('ROOF_MOUNT.',BLACK),('ROOF_MOUNT2',DARK),
                     ('PIVOT.',STEEL),('TIGHTLOCK',(.95,.15)),('PROJ_CASE',BODY),
                     ('PROJ_BOTTOM',DARK),('PROJ_PIVOTS',RIM),('PROJ_FLOOD_LIGHT',LIGHT),
                     ('PROJ_LENS',BLACK),('PROJ_LENS_CASE',DARK)]:
        src.emit(m,'HUD_L_'+part,col)
    m.flush()
    m.flush('ANIM_end',*src.joint(ARM))
    src.emit(m,ARM,DARK,0)
    m.flush()
    m.flush(*src.joint(LOCK))
    src.emit(m,LOCK,BODY,0)
    m.flush()
    m.flush('ANIM_end',*src.joint(FRAME))
    src.emit(m,FRAME,DARK,0)
    m.flush()
    m.flush('ANIM_end','ANIM_end')
    panel(m,src,calibra)
    glass=Mesh()
    glass.flush('ATTR_no_shadow',*src.joint(ARM),*src.joint(FRAME))
    src.emit(glass,PANE,GLASS)
    glass.flush()
    glass.flush('ANIM_end','ANIM_end')
    (folder/'ToLissHUD.obj').write_bytes(m.export())
    pane=glass.export(True)
    if calibra:
        pane=pane.replace(b'BLEND_GLASS\n',b'BLEND_GLASS\n# A330 pane v3\n')
    (folder/'ToLissHUDGlass.obj').write_bytes(pane)

def arm_blocker(m,src):
    # Invisible ATTR_manip_noop solids matching ARM1_L in its local arm frame:
    # x right, t perpendicular in YZ, s along the arm from pivot toward the frame.
    dy,dz=src.position(LOCK)[1:]
    length=hypot(dy,dz)
    ct,st=-dy/length,-dz/length
    def to_xyz(x,t,s): return (x,t*st-s*ct,-t*ct-s*st)
    def add_quad(pts,out):
        a,b,c,d=pts
        n=np.cross(np.subtract(b,a),np.subtract(c,a))
        # m.polygon emits X-Plane CW triangles (cross(v2-v0, v1-v0) opposite outward n).
        if np.dot(n,out)<0: pts=pts[::-1]
        m.polygon(pts,out)
    def add_cap(pts,out):
        a,b,c=pts[:3]
        n=np.cross(np.subtract(b,a),np.subtract(c,a))
        if np.dot(n,out)<0: pts=pts[::-1]
        m.polygon(pts,out)
    def prism_x(x0,x1,ring):
        left=[to_xyz(x0,t,s) for t,s in ring]
        right=[to_xyz(x1,t,s) for t,s in ring]
        add_cap(left,(-1,0,0))
        add_cap(right,(1,0,0))
        for j in range(len(ring)):
            k=(j+1)%len(ring)
            t0,s0=ring[j]; t1,s1=ring[k]
            dt,ds=t1-t0,s1-s0
            out=np.array(to_xyz(0,ds,-dt))
            mid=np.mean([left[j],left[k],right[k],right[j]],axis=0)
            c=np.mean(left+right,axis=0)
            if np.dot(out,mid-c)<0: out=-out
            add_quad([left[j],left[k],right[k],right[j]],tuple(out/np.linalg.norm(out)))
    def prism_t(t0,t1,poly_xs):
        n0=tuple(to_xyz(0,-1,0))
        n1=tuple(to_xyz(0,1,0))
        p0=[to_xyz(x,t0,s) for x,s in poly_xs]
        p1=[to_xyz(x,t1,s) for x,s in poly_xs]
        add_cap(p0,n0)
        add_cap(p1,n1)
        c=np.mean(p0+p1,axis=0)
        for j in range(len(poly_xs)):
            k=(j+1)%len(poly_xs)
            x0,s0=poly_xs[j]; x1,s1=poly_xs[k]
            out=np.array(to_xyz(-(s1-s0),0,x1-x0))
            mid=np.mean([p0[j],p0[k],p1[k],p1[j]],axis=0)
            if np.dot(out,mid-c)<0: out=-out
            add_quad([p0[j],p0[k],p1[k],p1[j]],tuple(out/np.linalg.norm(out)))
    # Main arm blade (rounded stadium, stays inside the stow_toggle X bounds at the lock).
    blade=[]
    for i in range(9):
        a=-pi+pi*i/8
        blade.append((.0255*cos(a),.0255*sin(a)))
    for i in range(9):
        a=pi*i/8
        blade.append((.0255*cos(a),.200+.0255*sin(a)))
    prism_x(-.0278,-.0120,blade)
    # Upper pivot boss cylinder.
    boss=[(.0255*cos(tau*i/16),.0255*sin(tau*i/16)) for i in range(16)]
    prism_x(-.1295,-.0406,boss)
    # Tapered gusset between pivot boss and main blade.
    prism_t(-.0255,.0255,[(-.085,.010),(-.0278,.010),(-.0278,.0594),(-.062,.0594)])

def patch_cockpit(data,calibra=False):
    text=data.decode('latin1').replace('\r\n','\n')
    counts=re.search(r'POINT_COUNTS\s+(\d+)\s+0\s+0\s+(\d+)',text)
    v,i=map(int,counts.groups())
    m=Mesh(v,i)
    if calibra: m.flush("ANIM_begin",translate(A332_OFFSET))
    m.flush('ATTR_no_cockpit','ATTR_draw_disable','ANIM_begin',translate(A332_PANEL if calibra else PANEL),panelrot)
    for x,cmd in [(SWITCH_X,'ATTR_manip_command button ToLissHUD/xwind HUD NORM / X-WIND'),
                  (0,'ATTR_manip_drag_axis rotate_large 0.060 0 0 0 1 ToLissHUD/brightness HUD OFF / BRT'),
                  (BUTTON_X,'ATTR_manip_command button ToLissHUD/declutter HUD DECLUTTER')]:
        w,h,d={SWITCH_X:(.015,.023,.021),0:(.019,.019,.016),BUTTON_X:(.014,.014,.008)}[x]
        m.box(x,0,.005+d/2,w,h,d)
        m.flush(cmd,*(['ATTR_manip_wheel 0.060'] if x==0 else []))
    src=Interior(calibra)
    m.flush('ANIM_end',*src.joint(ARM),*src.joint(LOCK))
    m.box(0,0,0,.044,.057,.092)
    m.flush('ATTR_manip_command button ToLissHUD/stow_toggle Stow / deploy HUD')
    m.flush('ANIM_end')
    arm_blocker(m,src)
    m.flush('ATTR_manip_noop')
    m.flush('ANIM_end','ATTR_manip_none','ATTR_draw_enable')
    if calibra: m.flush("ANIM_end")
    text=text[:counts.start()]+f'POINT_COUNTS {v+len(m.v)} 0 0 {i+len(m.i)}'+text[counts.end():]
    end=max(t.end() for t in re.finditer(r'^IDX.*$',text,re.M))
    text=text[:end]+'\n'+'\n'.join(m.indices())+text[end:]
    start=text.index('\nIDX')
    text=text[:start]+'\n'+'\n'.join(m.v)+text[start:]
    text+='\n# ToLissHUD\n'+'\n'.join(m.cmd)+'\n'
    return text.replace('\n','\r\n').encode('latin1')

def patch_acf(data):
    text=data.decode('latin1')
    for source,index,file in [(4,51,'ToLissHUD.obj'),(44,52,'ToLissHUDGlass.obj')]:
        block=re.findall(f'^P _obja/{source}/.*$',text,re.M)
        block=[re.sub(r'(_v10_att_file_stl ).*',r'\g<1>'+file,line).replace(f'_obja/{source}/',f'_obja/{index}/') for line in block]
        assert len(block)==14
        text=text.replace('P _obja/6/_obj_flags','\n'.join(block)+'\nP _obja/6/_obj_flags',1)
    return text.replace('P _obja/count 51\n','P _obja/count 53\n').encode('latin1')

def patch_a330(data,count):
    text=data.decode('latin1').replace('\r\n','\n')
    blocks=[]
    for source,index,file in [(17,count,'ToLissHUD.obj'),(30,count+1,'ToLissHUDGlass.obj')]:
        prefix=f'P _obja/{source}/'
        fields=dict(l[len(prefix):].split(' ',1) for l in text.splitlines() if l.startswith(prefix))
        assert len(fields)==13
        fields['_v10_att_file_stl']=file
        # Use the tested A320 HUD glass attachment flags, not the A330 windshield's.
        if file=='ToLissHUDGlass.obj': fields['_obj_flags']='32771'
        for axis,val in zip('xyz',A332_MOUNT):
            fields[f'_v10_att_{axis}_acf_prt_ref']=f'{val:.9f}'
        blocks.extend(f'P _obja/{index}/{key} {val}' for key,val in fields.items())
    return text.replace(f'P _obja/count {count}\n','\n'.join(blocks)+f'\nP _obja/count {count+2}\n').encode('latin1')
