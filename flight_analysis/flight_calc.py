import numpy as np
np.set_printoptions(suppress=True)
g=9.81; rho=1.17; nu=1.57e-5      # UAE, ~30 C, sea level
# ---------------- wing geometry (measured from the Eclipson meshes, mm) -------------
X=np.array([5,20,35,50,65,80,95,110,125,140,155,170,185,200,215,230,245,260,275,290,305,320,335,350,365,380,395,410,425,440,455,470,485],float)
C=np.array([168.9,168.9,168.9,169.4,169.4,169.4,169.5,169.5,169.5,169.5,169.5,169.4,169.2,169.0,168.6,168.0,167.2,166.2,164.9,163.2,161.2,158.6,155.6,151.9,147.6,142.5,136.5,129.4,121.0,111.2,99.3,84.6,64.2])
LE=np.array([-408.7,-408.7,-408.7,-407.4,-407.4,-407.4,-407.3,-407.3,-407.2,-407.2,-407.2,-407.2,-407.3,-407.5,-407.8,-408.2,-408.7,-409.5,-410.5,-411.8,-413.5,-415.5,-417.9,-420.8,-424.2,-428.3,-433.1,-438.9,-445.8,-454.3,-464.9,-479.1,-499.4])
Xf=np.r_[0,X,498]; Cf=np.r_[C[0],C,35.0]; LEf=np.r_[LE[0],LE,-515.0]
S=2*np.trapezoid(Cf,Xf)*1e-6; b=0.996; AR=b*b/S
MAC=np.trapezoid(Cf**2,Xf)/np.trapezoid(Cf,Xf)*1e-3
y_mac_le=np.trapezoid(LEf*Cf,Xf)/np.trapezoid(Cf,Xf)   # approx LE y of MAC (area weighted)
y_ac_w=np.trapezoid((LEf-0.25*Cf)*Cf,Xf)/np.trapezoid(Cf,Xf)   # wing aerodynamic centre (mm, +y = nose)
y_le_mac=y_ac_w+0.25*MAC*1e3
print('WING   S=%.4f m2  b=%.3f m  AR=%.2f  MAC=%.3f m  AC at y=%.0f mm  (MAC LE y=%.0f)'%(S,b,AR,MAC,y_ac_w,y_le_mac))
e=0.82; k=1/(np.pi*AR*e)
a2d=5.9; a3d=a2d/(1+a2d/(np.pi*AR*0.95))
CLmax_2d=1.22   # NeuralFoil, Re~170k
CLmax=0.88*CLmax_2d    # 3D/flaperon-gap/tip-washout knock-down  (~1.07)
print('       a_wing(3D)=%.2f /rad ; CLmax(3D) = %.2f (2D %.2f x 0.88); e=%.2f k=%.4f'%(a3d,CLmax,CLmax_2d,e,k))
# ---------------- tail geometry ------------------
Sfin=0.01336; a2f=6.25; ARf=1.80; a3f=2*np.pi*ARf/(2+np.sqrt(4+ARf**2)); y_ac_t=-878.0
Sh_eff=4*Sfin*0.5; Sv_eff=Sh_eff
x_t=(y_ac_w-y_ac_t)*1e-3
VH=Sh_eff*x_t/(S*MAC); VV=Sv_eff*x_t/(S*b)
print('TAIL   4 x %.1f cm2 fins @45deg -> effective S_h = S_v = %.0f cm2 ; fin AR 1.8, a=%.2f/rad ; arm=%.3f m ; V_H=%.2f ; V_V=%.3f'%(Sfin*1e4,Sh_eff*1e4,a3f,x_t,VH,VV))
eps_a=2*a3d/(np.pi*AR); eta=0.9
At=a3f*Sh_eff*eta*(1-eps_a); Aw=a3d*S
dx=At*x_t/(Aw+At)              # NP shift aft of wing AC (m)
fus=-0.04*MAC                  # fuselage destabilising shift (typical long nose)
y_np=y_ac_w-(dx+fus)*1e3
print('       downwash slope %.2f ; NP is %.0f mm behind wing AC from tail, %.0f mm ahead from fuselage -> NP at y=%.0f mm = %.0f%% MAC'%(eps_a,dx*1e3,-fus*1e3,y_np,100*(y_le_mac-y_np)/(MAC*1e3)))
# ---------------- masses ------------------
parts=[ # name, grams, y (mm, nose=+)
 ('Wings (Wing_C,1,2,3 L+R) printed',387,-490),('Flaperons x6 printed',48,-556),
 ('Fus1 nose',32,-286),('Fus2',74,-432),('Fus3',27,-591),('Fus4',39,-736),('Fus5',16,-872),('Canopy',7,-300),
 ('Tail hub',17,-880),('4 fins+flaps (53 g each, 2 walls/5% infill)',212,-885),('Motor pod',6,-910),
 ('Motor A2212',52,-961),('Prop 10x4.5 + spinner',14,-973),('ESC 30A',25,-700),
 ('4 SG90 in fins',36,-880),('2 SG90 ailerons',18,-490),('RX',6,-450),('FPV cam+VTX+ant',45,-255),('Wire/connectors',25,-600),('Pushrods/horns/glue/tape',25,-780)]
Wnb=sum(p[1] for p in parts); cgnb=sum(p[1]*p[2] for p in parts)/Wnb
print('\nMASS without battery: %.0f g, CG y=%.0f mm'%(Wnb,cgnb))
bat=260
for yb in (-255,-300,-350,-430):
    W=Wnb+bat; cg=(Wnb*cgnb+bat*yb)/W
    sm=(cg-y_np)/(MAC*1e3)
    cgpct=100*(y_le_mac-cg)/(MAC*1e3)
    print('  battery %d g at y=%d: AUW %.0f g, CG=%.0f mm (%.0f%% MAC), static margin = %+.1f%% MAC -> %s'%(bat,yb,W,cg,cgpct,100*sm,'STABLE' if sm>0.05 else ('marginal' if sm>0 else 'UNSTABLE (tail heavy)')))
# battery position needed for SM=10%
cg_t=y_np+0.10*MAC*1e3
yb_need=(cg_t*(Wnb+bat)-Wnb*cgnb)/bat
print('  for 10%% static margin the 260 g battery would have to sit at y=%.0f mm (nose tip is y=-189/-223 -> %s)'%(yb_need,'beyond the nose' if yb_need>-225 else 'inside nose'))
# ballast alternative
for yb in (-300,-350,-430):
    # extra lead ballast in nose at y=-240 to get SM 10%
    W0=Wnb+bat; cg0=(Wnb*cgnb+bat*yb)/W0
    mb=(W0*(cg0-cg_t))/(cg_t-(-240))
    print('  battery at y=%d -> add %.0f g ballast at nose tip (y=-240) for SM 10%% (AUW %.0f g)'%(yb,max(mb,0),W0+max(mb,0)))
np.save('/tmp/flight_consts.npy',np.array([S,b,AR,MAC,y_ac_w,y_np,Wnb,cgnb]))
