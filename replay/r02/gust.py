"""Radiance from the re-integrated droplet population. No new water.

The low pressure spray, sunken wake core, bright upper shoulders and
velocity-oriented streaks are optical responses to the same simulation.
"""
import numpy as np
from scipy.ndimage import uniform_filter

def sheets(film,op,ev,look,cov,shot):
    mist,fan,fine,glint,phase,young,src,aft,streak=np.moveaxis(op,-1,0)
    mass=mist+fan
    cover=cov[:,:,1]
    rr={'S1':7,'S2':24,'S3':12,'S4':13,'S5':16}[shot]
    k,lum,power,lines={'sheets':(.182,1.,.93,.115),'swell':(.227,1.15,.99,.085),'squall2':(.162,.94,1.23,.14),'breakers':(.243,1.09,2.72,.070)}[look]
    def spread(x,r):
        return uniform_filter(uniform_filter(x,r),r)
    def reconstruct(x,r,fraction):
        out=x+(spread(x,r)-x)*fraction*(1.-cover)
        assert np.isfinite(out).all() and out.min()>-1.e-5
        return np.maximum(0.,out)
    # Filter the line-integral moments before non-linear extinction. Avoid
    # treating a finite reconstruction support as a visible glowing ball.
    total=reconstruct(mass,rr,.966)
    fin=reconstruct(fan,(max(4,rr//2),rr),.985)
    mist0=(total-fin).clip(0.)
    back=spread(mass,2*rr)
    light=reconstruct(src,rr,.966)/(.018+total)
    young0=reconstruct(young,(max(4,rr//2),rr),.987)
    proximity=reconstruct(aft,rr,.966)/(.018+total)
    direct=reconstruct(phase,rr,.96)/(.035+mist0)
    # Use the parcel covariance and velocity-oriented support for filament
    # texture; do not scatter energy into empty pixels.
    thread=(streak-mass)/(.52+mass)
    thread=np.clip(thread,-1.,3.)*(total/(.15+total))
    medium=np.clip((fine+glint-mass)/(.53+mass),-.75,1.4)
    strand=(.067*medium+lines*thread)
    # An isolated low-density parcel is not a white emitter. Taper out
    # unsupported tails and retain the depth test at solid silhouettes.
    edge=total/(.122+total)
    lit=light.clip(0.,1.18)
    body=np.maximum(.05,.165+.80*lit+.24*(direct.clip(.5,1.55)-1.))
    shade=.39+.61/(1.+.072*back)
    exposure=lum*(.081+body**1.52)*shade
    a=k*({'S1':2.8,'S2':1.,'S3':1.43,'S4':1.43,'S5':1.24}[shot])
    tau=(a*mist0+(.24+1.36*a)*fin)*(1.+strand)*edge
    trans=np.exp(-tau)
    # Fresh sheets carry reflected source light near the tyre, distinct
    # from the diffuse high plume. Smooth saturation prevents a hard disc.
    jet=(young0+.69*fin)/(.81+.42*total)
    jet*=((.41+.69*proximity)*edge**1.35)/(1.+.28*mist0)
    scatter=exposure*(1.-trans)*(1.+.61*strand)
    direct=power*(1.-np.exp(-1.14*jet))*(1.+.43*strand)
    water=scatter+direct
    if look=='breakers':
        # Multiple forward scatter in the lifted part of the wake. Integrate
        # a second footprint in the projected volume, not the finished plate.
        # Do not let the broad back layer leak across the foreground cars.
        broad=spread(mass,(2*rr,3*rr))
        t=total+(.30+.22/(1.+total))*(broad-total)*(1.-cover)
        t=np.maximum(t,0.)
        film_edge=t/(.11+t)
        cloud_light=np.clip((spread(src,(rr*2,rr*3))+.04)/(broad+.09),.16,1.16)
        lit=.40*lit+.60*cloud_light
        tex=1.+.27*np.clip((phase-mist)/(.51+mist),-.55,.55)
        crosslight=(.83+.38*lit)*tex
        incident=(.205+.69*lit**1.32)*(.53+.47/(1.+.08*back))
        if shot in ('S4','S1','S5'):incident*=1.14
        tau=(a*t+.25*fin)*film_edge*(1.+.62*strand)
        trans=np.exp(-tau)
        # The filtered contact fan is dominated by young, low-altitude
        # parcels. Use a narrower lobe than the hanging mist.
        near=(young0+.39*fin)/(.63+.37*t)
        close=near**1.47*film_edge**1.6/(1.+.21*mist0)
        close*=.39+.61*np.minimum(1.,proximity)
        lit_sheet=power*(1.-np.exp(-1.19*close))*(1.+.58*strand)
        scatter=incident*crosslight*lum*(1.-trans)*(1.+.66*strand)
        water=scatter+lit_sheet
    assert np.isfinite(water).all() and np.isfinite(trans).all() and trans.min()>=0 and trans.max()<=1.
    return np.ascontiguousarray(film*trans[:,:,None]+(water/ev)[:,:,None]*np.array([.995,1.,1.01],dtype='f4'),dtype='f4')

def develop(film,op,ev,look,cov,shot):
    if look in ('sheets','swell','squall2','breakers'):return sheets(film,op,ev,look,cov,shot)
    mist,fan,fine,glint,phase,young,src,aft,streak=np.moveaxis(op,-1,0)
    m,f,fill,sheet,detail={'fold':(.153,.39,1.,1.,.18),'wash':(.225,.53,1.24,1.18,.21),'veil':(.097,.30,.87,1.24,.145)}[look]
    def spread(x,r):
        return uniform_filter(uniform_filter(x,r),r)
    tele=shot=='S2'
    # Distant receivers compress many cars into the same view ray.
    # Retain angular variation between lobes; don't apply a cloud silhouette.
    if not tele:
        m*=1.67;f*=1.46;sheet*=1.1
    r={'S1':4,'S2':9,'S3':5,'S4':5,'S5':6}[shot]
    mass=mist+fan
    support=spread(mass,r)
    guard=1.-cov[:,:,1]
    mt=mist+.32*(spread(mist,r)-mist)*guard
    ft=fan+.42*(spread(fan,r)-fan)*guard
    # Resolve a material source per layer, then apply self-shadow. The core
    # is darker where the two wakes meet instead of saturating to grey.
    illum=(src+.37*spread(src,r)+.001)/(.001+mass+.37*support)
    fuel=(aft+.32*spread(aft,r)+.0001)/(mass+.32*support+.0001)
    ripple=(phase-mist)/(.16+mist)
    ribbon=(fine+glint-mass)/(.42+mass)
    thread=np.clip((streak-mass)/(.48+mass),-.86,3.)
    shadow=1./(1.+.059*spread(mass,4*r+1))
    shell=np.clip(.55+.79*(illum-.46)+.39*ripple,.12,1.45)
    light=fill*(.08+.97*shell**2)*(.27+.73*shadow)
    light*=np.clip(1.+.15*ribbon+.12*thread,.71,1.65)
    # Two angular sampling scales and a short motion-aligned line integral.
    # Recombine within the extinction budget, rather than adding white dots.
    profile=np.clip(1.+.12*ribbon+detail*thread,.68,1.91)
    tau=(m*mt+f*ft)*profile
    trans=np.exp(-tau)
    # Recover intensity in the near-ground fan without using the density of
    # old, elevated mist for backlighting. Young is age AND height weighted.
    low=.76*young+.24*spread(young,r)*guard
    contact=low/(.58+mass*.32)
    edge=1./(1.+.39*mt)
    lit=sheet*(.89*contact+.74*ft/(.78+mass))*(.37+.63*edge)
    lit*=np.clip(1.+.17*thread+.16*ribbon,.65,1.77)
    # Fresher sheets retain specular highlights at wheel height.
    water=(1.-trans)*light+lit*(.55+.7*fuel)
    tint=np.array([.986,.999,1.021],dtype='f4')
    return np.ascontiguousarray(film*trans[:,:,None]+(water/ev)[:,:,None]*tint,dtype='f4')
