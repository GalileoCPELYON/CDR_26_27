import subprocess,numpy as np,os
def run(tpl,params,out):
    d=open(tpl).read()
    for k,v in params.items(): d=d.replace('{'+k+'}',str(v))
    d=d.replace('{OUT}',out)
    open(out+'.cir','w').write(d)
    r=subprocess.run(['ngspice','-b',out+'.cir'],capture_output=True,text=True)
    if not os.path.exists(out+'.dat'): raise RuntimeError(r.stdout[-2000:]+r.stderr[-2000:])
    D=np.loadtxt(out+'.dat'); t=D[:,0]; Y=D[:,1::2]
    os.remove(out+'.dat')
    return t,Y,r.stdout
def integ(t,y): return float(np.trapezoid(y,t))
