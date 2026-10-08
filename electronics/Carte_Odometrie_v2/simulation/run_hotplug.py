import json,itertools,numpy as np,os
from common import run,integ
os.makedirs('raw',exist_ok=True)
MKS={'0':'','2x100u':'Cm1 bp nm1 100u IC=0\nRm1 nm1 0 0.3\nCm2 bp nm2 100u IC=0\nRm2 nm2 0 0.3',
     '2x470u':'Cm1 bp nm1 470u IC=0\nRm1 nm1 0 0.15\nCm2 bp nm2 470u IC=0\nRm2 nm2 0 0.15'}
def one(vbat,lcab,esr,rsrc=0.02,mks='0',tstop='600u',keep=False,name=None):
    p=dict(CASE=f'V={vbat} L={lcab} ESR={esr} R={rsrc} MKS={mks}',VBAT=vbat,LCAB=lcab,ESR1=esr,RSRC=rsrc,MKS=MKS[mks],TSTOP=tstop)
    out='raw/'+(name or 'hp')
    t,Y,_=run('hotplug.cir.tpl',p,out)
    vb,vv,iin,id6,itv,vgs,ptv=Y.T
    m=t>20e-6
    r=dict(vbat=vbat,lcab=lcab,esr=esr,rsrc=rsrc,mks=mks,
        Vmax_batt=float(vb[m].max()),Vmax_buckvin=float(vv[m].max()),Ipk_in=float(iin[m].max()),
        Ipk_D6=float(id6[m].max()),I2t_D6=integ(t[m],id6[m]**2),Ipk_TVS=float(abs(itv[m]).max()),
        E_TVS_mJ=1e3*integ(t[m],abs(ptv[m])),Vgs_min=float(vgs[m].min()))
    if keep: np.save(out+'.npy',np.column_stack([t,Y]))
    return r
if __name__=='__main__':
    res=[]
    for vbat,lcab,esr in itertools.product([12,18,24,28,32],['0.3u','1u','2u','4u'],[0.05,0.1,0.25,0.5,1e6]):
        r=one(vbat,lcab,esr); res.append(r)
    json.dump(res,open('res_hotplug_grid.json','w'),indent=1)
    ex=[]
    for rsrc in [0.02,0.1,0.3]: ex.append(one(24,'1.5u',0.25,rsrc=rsrc))
    for mks in ['0','2x100u','2x470u']: ex.append(one(24,'1.5u',0.25,mks=mks))
    json.dump(ex,open('res_hotplug_extra.json','w'),indent=1)
    for esr,n in [(0.25,'wf_nom'),(0.05,'wf_lowesr'),(1e6,'wf_noC1')]: one(24,'1.5u',esr,keep=True,name=n,tstop='150u')
    one(32,'4u',1e6,keep=True,name='wf_worst',tstop='150u')
    print('grid',len(res)); 
    for r in ex: print(r)
