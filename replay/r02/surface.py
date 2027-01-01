"""Long-lens water response, before the native camera and mist.

This is a separate image-based shading pass, not a new path trace or
hydrodynamic solve. Linear dry HDR supplies the substrate including paint.
The wet trace supplies the incident field, light visibility and car colour.
"""
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.ndimage import map_coordinates,uniform_filter,gaussian_filter
from replay.r01.track.water import depth_mm

def smooth(x):
    x=x.clip(0.,1.)
    return x*x*(3.-2.*x)
def lum(x):
    return x[:,:,0]*.2126+x[:,:,1]*.7152+x[:,:,2]*.0722

@lru_cache(2)
def camera(jobs,start):
    with np.load(jobs/'bhvscene03'/f'pose{start:04d}.npz',allow_pickle=False) as z:
        return z['views'].reshape(-1,8,5,3).mean(1),z['anchor'],z['vis']

@lru_cache(1)
def setup(jobs):
    a=np.load(jobs/'bhvlight01/return/lamps.npy',allow_pickle=False)
    # The distant bank viewed down the straight. Keep each lamp footprint.
    a=a[(a[:,0]<-520)&(a[:,7]>200.)]
    assert len(a)==22
    p=np.load('/src/setup/targets/road.npz',allow_pickle=False)['points'][6::13]
    p=p[:np.flatnonzero(p[:,0]>=710.)[0]+1]
    t=p[:,0];z=p[:,2]
    assert (np.diff(t)>0).all()
    # Spatial water slope bases. Sample only by the intersection of a
    # camera ray with the road, never by frame number or sensor address.
    cells=np.random.default_rng(27493).standard_normal((1024,1024),dtype='f4')
    return a,t,z,cells

def pavement(view,tx,tz,cells):
    eye,right,down,forward,fl=view;f=fl[0]
    du=(np.arange(1920,dtype='f4')[None,:]-959.5)/f
    dv=(np.arange(1080,dtype='f4')[:,None]-539.5)/f
    xdir=forward[0]+right[0]*du+down[0]*dv
    az=-(forward[1]+right[1]*du+down[1]*dv)/xdir
    pitch=(forward[2]+right[2]*du+down[2]*dv)/xdir
    grid=(eye[2]-tz)/(eye[0]-tx)
    start=np.searchsorted(tx,-155.)
    assert np.min(np.diff(grid[start:]))>0
    x=np.interp(pitch,grid[start:],tx[start:]).astype('f4')
    y=eye[1]+(eye[0]-x)*az
    depth=depth_mm(x,y)
    coat=1.-np.exp(-6.*depth)
    def field(a,b,offset):
        return 1.44*map_coordinates(cells,[a+offset,b+2.456*offset],order=1,mode='grid-wrap',prefilter=False)
    # Locally horizontal, warped wave fronts. Reference coordinates are
    # constant for the entire pan and zoom, including the smallest ripples.
    macro=field(x*.057,y*1.53,15.)
    bend=field(x*.126,y*1.08,40.)
    along=45000.*pitch+.89*macro+.56*bend
    lateral=y+.029*macro+.044*bend
    cross=field(along/11.2,lateral*1.25,30.)
    swell=field(along/4.8,lateral*2.27,75.)
    wave=field(along/2.15,lateral*5.1,437.)
    detail=field(along/1.46,lateral*14.3,652.)
    slope=.46*cross+.57*swell+.56*wave+.29*detail
    side=.43*bend+.41*swell-.49*wave+.25*detail
    sheet=field(along/20.2,lateral*.71,328.)
    ribbon=field((along+1.35*wave+.59*side)/7.8,lateral*1.3,423.)
    return az,pitch,coat,depth,macro,cross,wave,detail,slope,side,sheet,ribbon,x,y

def pit_bands(x,y,view,c,wet,body,alpha,cov,mod,variant):
    """Re-evaluate the bh_surface.cpp::surface pit-wall paint in metres.

    Use the authored lane offsets, not the display saturation of the HDR:
    the latter becomes almost neutral at this grazing angle. Preserve the
    wet wall bounce but separate the paint from the dark road binder.
    """
    # Limit the calculation to rays looking at the pit-wall side.
    region=(x>-97.)&(x<500.)&(y<-7.14)&(y>-10.69)&(cov[:,:,0]>0.)
    if not region.any():return
    sel=np.s_[region]
    xx=x[sel];yy=y[sel];wall=xx<405.9
    # H_PAINT=.003 m. Pixel footprint at the exact focal length of this gate.
    px=(view[0,0]-xx)/view[4,0]
    w=np.clip(2.1*px,.024,.14)
    d=-7.501-yy
    # Narrow inner red, white separator and the outer red to the wall.
    diag=-7.5-(-.579+.0945*(xx-560.))-.135
    width=np.minimum(np.interp(xx,[405.9,411.7,417.6,423.4,429.3],[4.44,4.85,5.16,5.26,5.26]),diag).astype('f4')
    width=np.where(wall,np.where(xx<395.,2.146,1.80),width)
    def inside(a,b):
        return smooth(.5+(d-a)/w)*smooth(.5+(b-d)/w)*smooth((b-a)/w)
    red=inside(0.,np.minimum(width,.59))
    red+=inside(1.22,np.minimum(np.maximum(width-1.22,1.22),1.8))*(~wall)
    red+=inside(1.22,width)*wall
    red+=inside(np.maximum(width-1.81,1.8),np.maximum(width-1.22,1.8))*(~wall)
    red+=inside(np.maximum(width-.59,.59),width)*(~wall)
    red=np.clip(red,0.,1.)
    # Camera-visible side of the old edge line and the actual end of paint.
    v=inside(-.205,width)*smooth((xx+89.)/2.)*smooth((width+.015)/.05)
    dim=c[sel];orig=wet[sel]
    grey=dim@np.array([.2126,.7152,.0722],dtype='f4')
    sat=(dim.max(1)-dim.min(1))/(grey+.001)
    # Depth protects each car. Retain objects with strong colour, emitters
    # and board faces in front of the road, including the striped bollard.
    v*=smooth((.51-grey)/.17)*smooth((.95-sat)/.47)*smooth((grey-.011)/.029)
    neutral=uniform_filter(np.minimum(lum(c),.235),(13,13))[sel]
    lighting=(.68*grey+.32*neutral).clip(.042,.33)
    paint=np.array([.300,.034,.043],dtype='f4')
    white=np.array([.420,.418,.432],dtype='f4')
    # Keep shadow falloff, and return some filtered wet radiance from the
    # pit-board reflections above the diffuse coat. No emissive stripes.
    diffuse=red[:,None]*paint*8.0+(1.-red[:,None])*white*5.10
    reflect=np.minimum(orig,.85)*.090+.42*np.maximum(np.minimum(orig,1.1)-dim,0.)
    edited=lighting[:,None]*diffuse*(.88+.12*mod[sel,None])+reflect
    body[sel]=body[sel]*(1.-v[:,None])+edited*v[:,None]
    alpha[sel]=np.maximum(alpha[sel],v*cov[:,:,0][sel])

def reflect_cars(view,anchors,vis,src,mask,coat,slope,side):
    # Project front contacts from the same moving USD transforms as the
    # optical pass. Reflect visible radiance only, masked by the 8 samples.
    eye,right,down,forward,fl=view
    v=anchors-eye;d=v@forward;ppm=fl[0]/np.maximum(1.,d)
    cx=959.5+(v@right)*ppm;cy=539.5+(v@down)*ppm
    dst=np.zeros((1080,1920,4),dtype='f4')
    for j in np.argsort(-d):
        u=cx[j];b=cy[j];s=ppm[j]
        if not vis[j] or d[j]<1 or u<-2*s or u>1920+2*s or b<-1.7*s or b>1080:continue
        xl=max(0,int(u-1.83*s));xr=min(1920,int(u+1.83*s+1))
        yl=max(0,int(b-1.45*s));yr=min(1080,int(b+.22*s+1))
        if xr<=xl or yr<=yl:continue
        area=np.s_[yl:yr,xl:xr]
        xx=(np.arange(xl,xr,dtype='f4')[None,:]-u)
        yy=np.arange(yl,yr,dtype='f4')[:,None]-b
        # Fence adjacent projected cars, preserving actual coverage within.
        own=mask[area]*smooth((1.37-np.abs(xx)/s)/.17)*smooth((.15-yy/s)/.09)
        for m in range(len(d)):
            if m==j or not vis[m] or d[m]>=d[j] or abs(u-cx[m])>1.4*(s+ppm[m]):continue
            dx=(xx+u-cx[m])/ppm[m];dy=(yy+b-cy[m])/ppm[m]
            own*=1.-smooth((1.078-abs(dx))/.12)*smooth((dy+1.11)/.25)*smooth((.08-dy)/.08)
        if own.max()<.02:continue
        rgb=src[area]
        rgba=np.concatenate((np.minimum(rgb,2.8),np.ones_like(own[:,:,None])),axis=2)*own[:,:,None]
        # Angular broadening of a glossy image with increasing lens distance.
        small=gaussian_filter(rgba,(s*.035,s*.021,0),mode='constant',truncate=2.5)
        large=gaussian_filter(rgba,(s*.108,s*.053,0),mode='constant',truncate=2.5)
        yt=max(0,int(b-.08*s));yb=min(1080,int(b+1.7*s))
        if yb<=yt:continue
        q=np.s_[yt:yb,xl:xr]
        contact=b-xx*right[2]+.03*s
        dh=(np.arange(yt,yb,dtype='f4')[:,None]-contact)/s
        h=dh.clip(0.,1.7)
        ix=xx+u-xl+side[q]*s*(.012+.07*h)
        iy=contact-yl-s*(h*.92+slope[q]*(.02+.16*h))
        def sample(a):
            return np.stack([map_coordinates(a[:,:,k],(iy,ix),order=1,mode='constant',prefilter=False) for k in range(4)],axis=2)
        blur=smooth(h/.56)[:,:,None]
        mir=sample(small)*(1.-blur)+sample(large)*blur
        mir*=((.54+.39*coat[q])*np.exp(-1.86*h)*smooth((dh+.05)/.06))[:,:,None]
        dst[q]=dst[q]*(1.-mir[:,:,3:])+mir
    return dst

def shade(jobs,i,original,wet,dry,cov,ev,variant):
    lights,tx,tz,cells=setup(jobs)
    start=i//48*48
    views,anchors,vis=camera(jobs,start)
    view=views[i-start]
    eye=view[0]
    az,pitch,coat,depth,macro,cross,wave,detail,slope,side,sheet,ribbon,x,y=pavement(view,tx,tz,cells)
    bands=variant.startswith('bands')
    if bands:variant='prism3'
    c=dry*ev;d=lum(c)
    raw=np.maximum(lum(wet)*ev,0.)
    # Where both passes agree on colour, retain the original road material.
    # Subpixel white paint is read from the matched substrate, never inferred
    # from the width or position of a hand-drawn stripe.
    base=uniform_filter(np.minimum(d,.205),size=(31,13))
    paint=smooth((d-np.minimum(base,.19)*1.12-.027)/.135)
    pigment=smooth(((c.max(2)-c.min(2))/(d+.015)-.185)/.31)
    marks=np.maximum(paint,pigment)
    incident=uniform_filter(np.log1p(raw/(d+.006)),(21,41))
    ambient=uniform_filter(np.minimum(incident,1.15),(49,61))
    water=coat*(.90+.24*smooth((depth-.25)/.27))
    mod=np.clip(1.+(.048*macro+.053*cross+.084*wave+.065*detail)*water,.57,1.52)
    assert variant in ('prism1','prism2','prism3')
    if variant in ('prism2','prism3'):
        pool=smooth((depth-.24+.027*macro+.036*sheet+.023*ribbon)/.185)
        mod=np.clip(1.+(.059*macro+.09*sheet+.066*cross+.059*wave+.037*detail)*water,.55,1.58)
        if variant=='prism3':
            pool=.53*pool+.47*smooth((depth+.018*cross+.012*ribbon+.006*wave-.32)/.072)
            mod+=water*(.011*detail+.017*wave-.029*sheet)
    binder=c*np.array([.982,.983,1.005],dtype='f4')
    body=binder*((.60-.145*water+.105*(ambient-.7))*mod)[:,:,None]
    body+=((.0025+.013*ambient)*water*mod)[:,:,None]*np.array([.904,.973,1.018],dtype='f4')
    if variant in ('prism2','prism3'):
        # Nonuniform environmental reflection in the smooth, deeper patches.
        relief=uniform_filter(np.minimum(raw,.38),(9,39))
        glaze=(.015+.22*np.minimum(.26,relief))*pool*water
        if variant=='prism3':glaze*=.69
        body+=glaze[:,:,None]*np.array([1.024,1.,.989],dtype='f4')
    # Integrate the distant light bank in reflected azimuth. The irradiance
    # and shadow support come from the wet trace, not a painted light strip.
    relative=lights[:,:3]-eye
    ax=-relative[:,1]/relative[:,0]
    power=lights[:,6]*lights[:,8]*np.maximum(.0,-np.sum(lights[:,3:6]*relative,axis=1))/np.linalg.norm(relative,axis=1)**3
    table=np.linspace(-.09,.09,18001)
    def kernel(sigma):
        return ((np.exp(-.5*((table[:,None]-ax)/sigma)**2)*power).sum(1)/power.sum())
    core=kernel(.00037)
    halo=kernel(.00113)
    ua=az+(.00021+.00018*(1.-coat))*side
    response=np.interp(ua,table,core).astype('f4')
    skirt=np.interp(ua,table,halo).astype('f4')
    occlusion=smooth((uniform_filter(incident,(41,41))-.64)/1.26)
    roll=np.exp(np.clip(1.21*slope+.34*macro-.59,-3.6,1.47))
    energy=water**2*(.12+.88*occlusion)
    sheen=energy*(.090*skirt*mod+1.38*response*roll)
    if variant in ('prism2','prism3'):
        shape=.34*sheet+.64*ribbon+.39*cross+.21*slope+.09*wave
        roll=np.exp(np.clip(1.48*shape-.84,-4.1,1.93))
        ua=az+.000145*side+.000068*cross
        response=np.interp(ua,table,kernel(.000292)).astype('f4')
        energy=(.63+.37*pool)*water**1.55*(.04+.96*occlusion)
        sheen=energy*(.095*skirt*mod+1.95*response*roll)
        if variant=='prism3':
            r=.39*sheet+.66*ribbon+.35*cross+.31*slope+.085*wave+.04*detail
            lobe=np.interp(az+.000128*side+.000065*cross,table,kernel(.000235)).astype('f4')
            interrupted=.025+.25*np.exp(np.clip(r-.41,-3.,1.25))+4.35*smooth((r-.42)/.87)
            sheen=energy*(.070*skirt*mod+1.88*lobe*interrupted)
    sheen=2.7*(1.-np.exp(-sheen/2.7))
    tint=np.average(lights[:,7:]/lights[:,8:9],weights=power,axis=0).astype('f4')
    body+=sheen[:,:,None]*tint
    car=reflect_cars(view,anchors[i-start],vis[i-start],original*ev,cov[:,:,1],coat,slope,side)
    if variant in ('prism2','prism3'):
        car[:,:,:3]=.82*car[:,:,:3]+.18*lum(car)[:,:,None]
    body=body*(1.-car[:,:,3:])+car[:,:,:3]*.67
    body+=((.0028+.0025*wave)*car[:,:,3])[:,:,None]
    paint_rgb=c*(.88+.068*mod)[:,:,None]+(.036*sheen)[:,:,None]*tint
    body=body*(1.-marks[:,:,None])+paint_rgb*marks[:,:,None]
    # The road depth test also sees through static trackside objects. Keep
    # high-chroma signage and low unlit objects in the original wet scene.
    alpha=cov[:,:,0]*smooth((pitch-.008)/.004)*smooth((d-.009)/.017)
    alpha*=1.-smooth((pigment-.68)/.3)
    if bands:pit_bands(x,y,view,c,original*ev,body,alpha,cov,mod,variant)
    assert np.isfinite(body).all()
    return np.ascontiguousarray(original*(1.-alpha[:,:,None])+np.maximum(0.,body)*(alpha/ev)[:,:,None],dtype='f4')
