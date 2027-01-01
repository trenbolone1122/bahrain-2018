"""S4 only. Scattering of the new upward wake, inside the original exposure."""
import numpy as np
from scipy.ndimage import uniform_filter
def airborne(film,op,ev,cov,model,*,layers=False):
    assert op.shape==(1080,1920,9)
    mist,fan,fine,glint,phase,contact,light,prox,thread=np.moveaxis(op,-1,0)
    mass=mist+fan
    mask=cov[:,:,1]
    def footprint(q,w):
        return uniform_filter(uniform_filter(q,(w,int(1.4*w))),w)
    def preserve(q,soft):
        return q*mask+soft*(1.-mask)
    # Bottom sheets have a narrower support, low source radiance and
    # contribute extinction, not an additive white strip across the road.
    lobe=footprint(mist,17)
    broad=footprint(mist,42)
    local=preserve(mist,.05*mist+.58*lobe+.37*broad)
    low=preserve(fan,.09*fan+.91*footprint(fan,9))
    incident=footprint(light,28)/(.045+footprint(mass,28))
    threadiness=np.clip((phase-mist)/(.35+mist),-.33,.33)
    young=np.clip(footprint(contact,12)/(.055+footprint(mass,12)),0,1)
    body=local/(.025+local)
    # Grey water in a floodlit night scene. Use solid visibility from the
    # depth pass, including for wake crossing a different car in the field.
    scale={'trail':1.15,'veil':1.72,'billow':2.45,'rainwake':2.12}[model]
    tau=scale*(local*body+.29*low)*(1.-.48*young)
    source=(.305+.165*incident.clip(0,1.08)+.062*threadiness)*(1.-.36*young)
    source*=.89+.11/(1.+.27*broad)
    if model=='rainwake':
        source*=.71+.052*incident.clip(.0,1.)
        tau*=1.-.33*young
    trans=np.exp(-tau)
    if layers:
        assert np.isfinite(trans).all() and trans.min()>=0. and trans.max()<=1.
        return trans,((1.-trans)*source/ev)[:,:,None]*np.array([.967,.995,1.057],dtype='f4')
    rgb=film*trans[:,:,None]+((1.-trans)*source/ev)[:,:,None]*np.array([.967,.995,1.057],dtype='f4')
    assert np.isfinite(rgb).all() and trans.min()>=0. and trans.max()<=1.
    return np.ascontiguousarray(rgb,'f4')
