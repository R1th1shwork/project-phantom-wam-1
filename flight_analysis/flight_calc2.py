import numpy as np
exec(open('/tmp/flight_calc.py').read().split("# ---------------- masses")[0].replace("print(","(lambda *a,**k:None)("))
S,b,AR,MAC=S,b,AR,MAC
def NPfor(d_wing=0.0): return y_np-d_wing
def config(name,parts,bat_g,bat_y,d_wing=0.0,ballast=0.0,by=-240):
    # d_wing: wing (+wing mass) moved aft by d_wing mm
    W=0;M=0
    for n,gm,y in parts:
        yy=y-d_wing if n.startswith(('Wings','Flaperons')) else y
        W+=gm; M+=gm*yy
    W+=bat_g; M+=bat_g*bat_y; W+=ballast; M+=ballast*by
    cg=M/W; npp=y_np-d_wing; sm=(cg-npp)/(MAC*1e3)
    return W,cg,sm
def P(name,gm,y): return (name,gm,y)
base=[P('Wings',387,-490),P('Flaperons',48,-556),P('Fus1',32,-286),P('Fus2',74,-432),P('Fus3',27,-591),P('Fus4',39,-736),P('Fus5',16,-872),P('Canopy',7,-300),
 P('hub',17,-880),P('fins',212,-885),P('pod',6,-910),P('motor',52,-961),P('prop',14,-973),P('ESC',25,-700),P('4 servos fins',36,-880),P('2 servos ail',18,-490),P('RX',6,-450),P('FPV',45,-255),P('wires',25,-600),P('misc',25,-780)]
def mod(parts,**kw):
    out=[]
    for n,gm,y in parts:
        if n in kw:
            v=kw[n]; 
            if isinstance(v,tuple): gm,y=v
            else: gm=v
        out.append((n,gm,y))
    return out
A=base
B=mod(base,ESC=(25,-300),RX=(6,-330),wires=(25,-450),misc=(25,-600))                       # electronics forward
C=mod(B,fins=(4*27,-885))                                                                  # fins in LW-PLA-like 27 g
D=mod(C,Fus3=(20,-591),Fus4=(28,-736),Fus5=(12,-872),hub=(14,-880))                       # lighter aft fuselage/hub
print('CONFIGURATIONS (static margin target +8..15 %MAC, battery 4S2500 260 g)')
for nm,pp in (('A as modelled (fins 53 g, ESC aft)',A),('B  A + ESC/RX/wires moved to nose',B),('C  B + fins ~27 g (LW-PLA / 0.6 mm walls)',C),('D  C + lighter aft fuselage & hub',D)):
    for by in (-255,):
        W,cg,sm=config(nm,pp,260,by)
        print('  %-45s AUW %4.0f g  CG %.0f mm  SM %+6.1f %%MAC'%(nm,W,cg,100*sm))
# 3S 2200 option
for nm,pp in (('D with 3S 2200 mAh (190 g) in nose',D),):
    W,cg,sm=config(nm,pp,190,-255); print('  %-45s AUW %4.0f g  CG %.0f mm  SM %+6.1f %%MAC'%(nm,W,cg,100*sm))
print('\nHow far must the wing move AFT (and tail stay) for SM = 10%?  (wing moves with its mass)')
for nm,pp in (('A',A),('B',B),('C',C),('D',D)):
    for d in np.arange(0,400,1.0):
        W,cg,sm=config(nm,pp,260,-255,d_wing=d)
        if sm>=0.10: break
    print('  config %s: wing aft by %3.0f mm  -> AUW %.0f g, SM %.1f %%'%(nm,d,W,100*sm))
print('\nNose ballast needed instead (lead at y=-240) for SM 10%:')
for nm,pp in (('A',A),('B',B),('C',C),('D',D)):
    for mb in np.arange(0,1500,5):
        W,cg,sm=config(nm,pp,260,-255,ballast=mb)
        if sm>=0.10: break
    print('  config %s: %4.0f g ballast  -> AUW %.0f g'%(nm,mb,W))
