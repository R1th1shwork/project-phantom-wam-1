import numpy as np
src=open('/tmp/flight_calc.py').read().split("# ---------------- masses")[0].replace("print(","(lambda *a,**k:None)(")
exec(src)
g=9.81; rho=1.17
CD0=0.046
def D(V,W):
    q=0.5*rho*V*V; CL=W*g/(q*S); return q*S*(CD0+k*CL*CL),CL
T0=9.3; V0=22.0
T=lambda V: T0*max(0,1-(V/V0)**1.5)
print('Thrust model: static %.1f N (%.0f g), zero-thrust speed ~%.0f m/s  (typical A2212/1000KV 4S 10x4.5, +-25%%)'%(T0,T0/g*1000,V0))
for Wkg in (1.25,1.37,1.60):
    W=Wkg
    Vs=np.sqrt(2*W*g/(rho*S*CLmax))
    print('\n=== AUW %.2f kg : wing loading %.0f g/dm2, T/W static %.2f ==='%(W,W*1000/(S*100),T0/(W*g)))
    print(' stall (level) %.1f m/s = %.0f km/h ; safe approach/launch speed (1.3Vs) %.1f m/s = %.0f km/h'%(Vs,Vs*3.6,1.3*Vs,1.3*Vs*3.6))
    # max speed
    Vm=max(v for v in np.arange(8,30,0.1) if T(v)>=D(v,W)[0])
    # best climb
    best=max(((T(v)-D(v,W)[0])*v/(W*g),v) for v in np.arange(Vs*1.1,Vm,0.2))
    print(' max level speed %.1f m/s = %.0f km/h ; best climb %.1f m/s at %.1f m/s (angle %.0f deg)'%(Vm,Vm*3.6,best[0],best[1],np.degrees(np.arcsin(best[0]/best[1]))))
    # glide L/D
    LD=max(((rho*0.5*v*v*S*(0)+1)*0+ (W*g/D(v,W)[0]),v) for v in np.arange(Vs*1.05,25,0.2)); print(' best glide L/D %.1f at %.1f m/s'%LD)
    # level-flight power
    for v in (13,15,17):
        d,cl=D(v,W); print('   V=%2d m/s: CL %.2f, drag %.2f N, thrust avail %.2f N -> %s, prop shaft power approx %.0f W'%(v,cl,d,T(v),'OK' if T(v)>d else 'CANNOT HOLD',d*v/0.55))
    # turns at 16 m/s
    print(' turns:')
    for V in (14,16,18):
        row=[]
        for bank in (30,45,60):
            n=1/np.cos(np.radians(bank)); q=0.5*rho*V*V; CL=n*W*g/(q*S)
            ok=CL<CLmax*0.9
            d=q*S*(CD0+k*CL*CL); R=V*V/(g*np.tan(np.radians(bank)))
            row.append('%d deg: n=%.2f R=%.0f m CL=%.2f %s T-D=%+.1fN'%(bank,n,R,CL,'ok' if ok else 'STALL',T(V)-d))
        print('   V=%d m/s | '%V+' | '.join(row))
    nmax=0.5*rho*16**2*S*CLmax/(W*g); print('   max g at 16 m/s (aero limit) %.1f g -> max bank %.0f deg ; stall speed in 45 deg bank %.1f m/s, 60 deg %.1f m/s'%(nmax,np.degrees(np.arccos(1/nmax)),Vs*2**0.25,Vs*2**0.5))
# control power
a3f_=a3f; Sf=Sfin
flap_eff=2.97/6.25  # NeuralFoil viscous effectiveness at Re 90k
for span_frac in (0.75,):
    dcl=a3f_*flap_eff*span_frac   # per rad on a fin
    d_rad=np.radians(21)
    ml=0.421
    dCm=4*Sf*np.cos(np.radians(45))*dcl*d_rad*ml/(S*MAC)
    dCn=4*Sf*np.cos(np.radians(45))*dcl*d_rad*ml/(S*b)
    print('\nCONTROL (all four flaps +-21 deg, flap effectiveness %.2f from NeuralFoil, span factor %.2f): pitch dCm = +-%.2f ; yaw dCn = +-%.3f'%(flap_eff,span_frac,dCm,dCn))
    for sm in (0.10,):
        need=sm*(CLmax-0.35)
        print('  pitch needed to reach CLmax from CL0.35 at 10%% SM: dCm %.2f  -> %.0f%% of full travel; trim at CL 0.5 needs dCm %.3f (%.0f%% of travel)'%(need,100*need/dCm,0.055,100*0.055/dCm))
Cnb=a3f*Sv_eff*0.9*0.421/(S*b)
print('  weathercock Cn_beta (fins only) %.2f /rad = %.4f /deg ; with fuselage destabilising ~ -0.05 -> net %.2f /rad'%(Cnb,Cnb/57.3,Cnb-0.05))
# roll authority (assumes flaperon ~ 25-30% chord, ~ 60% semispan outboard)
for Cld in (0.15,0.25):
  for V in (14,18):
    Cl=Cld*np.radians(20); p=Cl/0.45*2*V/b
    print('  roll: Cl_da=%.2f/rad, +-20 deg, V=%d: roll rate ~ %.0f deg/s'%(Cld,V,np.degrees(p)))
# corrected wing-aft analysis with shrinking tail arm
print('\nCORRECTED CG FIX - move wing (and its mass) aft by d mm, tail fixed, tail arm shrinks:')
parts_nb=[('Wings',387,-490),('Flaperons',48,-556),('Fus1',32,-286),('Fus2',74,-432),('Fus3',27,-591),('Fus4',39,-736),('Fus5',16,-872),('Canopy',7,-300),('hub',17,-880),('fins',212,-885),('pod',6,-910),('motor',52,-961),('prop',14,-973),('ESC',25,-300),('4 servos',36,-880),('2 servos',18,-490),('RX',6,-330),('FPV',45,-255),('wires',25,-450),('misc',25,-600),('batt',260,-255)]
def run(d,fins_g=212,bat=260):
    Wt=0;M=0
    for n,gm,y in parts_nb:
        if n=='fins': gm=fins_g
        if n=='batt': gm=bat
        yy=y-d if n in('Wings','Flaperons','2 servos') else y
        Wt+=gm;M+=gm*yy
    cg=M/Wt
    xt=(y_ac_w-d-y_ac_t)*1e-3
    At_=a3f*Sh_eff*0.9*(1-eps_a); dx=At_*xt/(a3d*S+At_)
    np_=y_ac_w-d-(dx+fus)*1e3
    return Wt,cg,np_,(cg-np_)/(MAC*1e3)
fus=-0.04*MAC
for fg in (212,108):
    for d in (0,60,100,140,180,220):
        Wt,cg,np_,sm=run(d,fg)
        print('  fins %3d g total, wing aft %3d mm: AUW %4.0f g  CG %.0f  NP %.0f  SM %+.1f %%MAC %s'%(fg,d,Wt,cg,np_,100*sm,'<-- OK' if 0.05<=sm<=0.2 else ''))
