"""Use world-hit coverage for the pavement exposure. Do not add any water pixels."""
import numpy as np
from scipy.ndimage import uniform_filter
from wet_response import expose
from plume_image import resolve_film
class Deck:
    def __init__(self,path):
        with np.load(path,allow_pickle=False) as a:
            self.h=a['field'];self.origin=a['origin'].astype('f4');self.scale=float(a['scale'])
    def hit(self,world):
        x,y,z=np.moveaxis(world[:,:,:3],-1,0)
        h=self.h;ox,oy=self.origin;s=self.scale
        valid=(np.abs(x)>.00001)&(x>=ox)&(y>=oy)&(x<ox+(len(h)-1)/s)&(y<oy+(h.shape[1]-1)/s)&(z>-.85)&(z<20.)
        with np.errstate(invalid='ignore',over='ignore'):
            i=np.rint((x-ox)*s).astype('i4').clip(0,len(h)-1)
            j=np.rint((y-oy)*s).astype('i4').clip(0,h.shape[1]-1)
        return valid&(np.abs(z-h[i,j])<.065)
def finish(linear,dry,mask,drive,ev,shot):
    # A tiny foreground droplet can change the auxiliary first-hit location
    # without changing the background of the other 255 paths. Removing 1/8
    # of the wet response at each such hit creates a spurious dotted trace.
    # Stabilize only the ground confidence in a pavement neighbourhood, never
    # filter the specular water radiance itself or replace it with dry RGB.
    support=uniform_filter(mask,5)
    edge=uniform_filter(mask,3)
    matte=np.where((mask>=.50)&(support>=.916),1.,np.minimum(1.,mask*4.)*(edge*.16+mask*.84))
    matte=matte.clip(0.,1.)
    graded=expose(linear,dry,ev,'rain')
    # The original pavement response integrates highlights on racing asphalt.
    # The run-off outside the contact mesh retains its native road texture.
    stripe=np.minimum(mask,drive)
    film=resolve_film(graded,linear,dry,stripe,np.zeros_like(stripe),ev,shot)
    developed=np.ascontiguousarray(linear+(film-linear)*matte[:,:,None],dtype='f4')
    assert np.array_equal(linear[mask==0],developed[mask==0])
    return developed
