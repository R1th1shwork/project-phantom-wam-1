import numpy as np, trimesh, manifold3d as m3, itertools
from scipy.spatial import cKDTree
f32=np.float32; H=-917.0
PH={'UR':45,'UL':135,'LL':225,'LR':315}
def MM(V,F): return m3.Manifold(m3.Mesh(vert_properties=np.array(V,dtype=f32,order="C"),tri_verts=np.array(F,dtype=np.uint32,order="C")))
def toM(m): return MM(m.vertices,m.faces)
def Rm(K):
    a=-np.radians(90-PH[K]); c,s=np.cos(a),np.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def to_world(man,K):
    mesh=man.to_mesh(); V=np.asarray(mesh.vert_properties,float)[:,:3]; F=np.asarray(mesh.tri_verts)
    W=(Rm(K).T@V.T).T+np.array([0,0,12.66]); return MM(W,F)
fixed={};flap={};fw={};
for K in PH:
    d=np.load(f'/tmp/fixed_{K}_ext24_man.npz'); fixed[K]=MM(d['V'],d['F'])
    f=trimesh.load(f'/tmp/flap_{K}_ext24.stl',force='mesh'); flap[K]=toM(f)
    print(K,'fixed vol %.0f flap vol %.0f (mm3)'%(fixed[K].volume(),flap[K].volume()))
def rot(m,deg): return m.translate([0,-H,0]).rotate([0,0,deg]).translate([0,H,0])
print('\nFLAP SWEEP vs OWN FIN (intersection volume, mm3) — flap angle = servo 30° -> 21° at flap')
for K in ('UR',):
    for deg in (-30,-25,-21,-15,-10,0,10,15,21,25,30):
        I=(rot(flap[K],deg)^fixed[K]).volume(); print('  %s flap %+3d deg: overlap with own fin %.2f mm3'%(K,deg,I))

print('\nFLAP SWEEP vs OTHER FINS / FLAPS / HUB (world frame), worst-case at +-30 deg')
hubm=MM(*[ (lambda m:(m.vertices,m.faces))(trimesh.load('/tmp/asm29/WAM1_hub_world_v29.stl',force='mesh')) ][0])
for K in PH:
    for deg in (-30,30):
        fl=to_world(rot(flap[K],deg),K); worst=0
        row=[]
        for J in PH:
            if J==K: continue
            I=(fl^to_world(fixed[J],J)).volume(); I2=(fl^to_world(flap[J],J)).volume(); row.append((J,I,I2))
        Ih=(fl^hubm).volume()
        print('  %s %+d: overlap other fins/flaps: %s ; hub %.2f'%(K,deg,', '.join('%s %.2f/%.2f'%r for r in row),Ih))
# min distance between each moving flap at +-30 and neighbours (sampled)
def surf(man,n=60000):
    me=man.to_mesh(); t=trimesh.Trimesh(np.asarray(me.vert_properties)[:,:3],np.asarray(me.tri_verts),process=False); return t.sample(n)
print('\nMIN DISTANCE of a flap swung to +-30 deg to every other fin/flap/hub:')
hs=surf(hubm)
worst=1e9
for K in PH:
    for deg in (-30,0,30):
        p=surf(to_world(rot(flap[K],deg),K),40000); dm=[]
        for J in PH:
            if J==K: continue
            for nm,mm in (('fin',fixed[J]),('flap',flap[J])):
                q=surf(to_world(mm,J),40000); d,_=cKDTree(q).query(p); dm.append(d.min())
        d,_=cKDTree(hs).query(p); dm.append(d.min()); worst=min(worst,min(dm))
        print('  %s %+3d deg: closest approach %.2f mm'%(K,deg,min(dm)))
print('overall minimum %.2f mm'%worst)
# radial extents near motor
print('\nROOT / TE RADIAL CLEARANCE vs motor bell (A2212 radius 13.75 mm) for y<-937:')
for K in PH:
    pts=[]
    for m in (to_world(fixed[K],K),to_world(flap[K],K)):
        me=m.to_mesh(); V=np.asarray(me.vert_properties)[:,:3]; pts.append(V[V[:,1]<-937])
    P=np.vstack(pts); r=np.hypot(P[:,0],P[:,2]-12.66)
    print('  %s: %d verts aft of hub end; min radius %.1f mm, y min %.1f'%(K,len(P),r.min() if len(r) else 0,P[:,1].min()))
