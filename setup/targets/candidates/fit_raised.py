"""Optional CPU refit to S4 calibration clicks only. Does not write files."""
from hashlib import sha256

import numpy as np
from scipy.optimize import least_squares

import assess as a
import candidate as c
import edition_check as e
import raised as r


# Extra left/right title readings on calibration frames, measured manually
# from the supplied 1920 x 1080 copy. Last two are noticeably motion-blurred.
TITLE = {
    741: ((633,271),(958,269)), 760: ((549,292),(845,291)),
    779: ((558,309),(882,307)), 800: ((639,238),(1053,235)),
    820: ((668,145),(1122,142)), 838: ((477,171),(850,169)),
    850: ((285,212),(608,211)), 855: ((141,230),(450,228)),
}


def extra_paint():
    """Supplementary readings on training frames only, pixel uncertainty ~4."""
    left = {741: [(1210,511),(1300,591),(1400,667),(1500,727),(1600,781)],
            760: [(1060,494),(1110,543),(1160,586)],
            779: [(1110,523),(1200,605),(1300,683),(1380,734)],
            850: [(820,420),(910,507),(1000,579),(1100,643)],
            865: [(260,469),(340,539)]}
    right = {760: [(1060,889),(1110,892),(1160,895)],
             850: [(380,821),(820,843),(1100,859)],
             865: [(260,785),(1100,820),(1800,848)]}
    for edge, rows in (("edgeL",left), ("edgeR",right)):
        for n, uv in rows.items():
            for point in uv:
                yield n, 0, edge, np.array(point)
    late = [(870,697,811,None,None), (880,685,794,680,778),
            (890,665,776,678,779), (900,633,755,663,778),
            (910,598,731,642,775), (920,578,724,630,785),
            (930,580,731,632,804), (940,572,718,620,803),
            (950,575,716,617,807), (959,584,720,620,809)]
    for n, a0, b0, a1, b1 in late:
        for x, yl, yr in ((1100,a0,b0), (200,a1,b1)):
            if yl is not None:
                yield n, 0, "edgeL", np.array([x,yl])
                yield n, 0, "edgeR", np.array([x,yr])


class Fit:
    def __init__(self):
        assert sha256(a.CACHE.read_bytes()).hexdigest() == a.CACHE_SHA
        view = a.v.View(c.HERE.parent, a.CACHE)
        zoom = c.build(c.source(),"zoom")
        assert sha256(c.as_bytes(zoom)).hexdigest() == a.FROZEN["zoom"]
        self.eye = c.vec(zoom, "eye")[r.START]
        data = a.read(c.HERE/"training.csv")
        paint = [row for row in data if not row[1]] + list(extra_paint())
        cars = [row for row in data if row[1]]
        title = [(n,0,j,np.array(p)) for n, uv in e.FIT.items() if n<960
                 for j,p in enumerate(uv) if p is not None]
        title += [(n,0,j+3,np.array(p)) for n,uv in TITLE.items() for j,p in enumerate(uv)]
        frames = np.array(sorted({row[0] for row in data+title}))
        assert set(row[0] for row in paint) <= set(frames)
        self.x, self.y, self.z = [x[frames] for x in c.basis(zoom)]
        self.f = np.array([float(zoom[n]["focal_px"]) for n in frames])
        self.guide = r.weights(frames,10,len(r.GUIDE)) @ r.GUIDE
        self.basis = r.weights(frames,r.STEP,len(r.CONTROLS))
        self.rows = cars+title
        self.nc = len(cars)
        self.n = frames.searchsorted([row[0] for row in self.rows])
        board = e.points(e.FIXED)
        self.obj = np.array([view.points[name][n,view.index[car]] if car else board[name]
                             for n,car,name,_ in self.rows])
        self.ref = np.array([uv for _,_,_,uv in self.rows])
        wheels = {(n,k,s):i for i,(n,k,s,_) in enumerate(cars)}
        self.rear, self.front = np.array([(i,wheels[n,k,"capFR"]) for (n,k,s),i in wheels.items()
                                          if s=="capRR" and (n,k,"capFR") in wheels]).T
        self.wb = self.width(self.ref)
        self.pn = frames.searchsorted([row[0] for row in paint])
        self.paint = paint
        self.paintref = np.array([p for _,_,_,p in paint])
        # All visible S4 edges lie within this range of the road grid.
        self.road = np.stack([view.edge[s][1020:1510] for _,_,s,_ in paint])
        # Do not let the poorly mapped inside kerb drive the entire lens.
        self.paintweight = np.array([1/55. if n<870 and name=="edgeL" else 1/27.
                                     for n,_,name,_ in paint])
        self.carweight = np.where((frames[self.n[:self.nc]]>=770) &
                                  (frames[self.n[:self.nc]]<=840),1/18.,1/28.)
        self.signweight = np.tile([1.20/45., 1.35/30.], (len(title),1))
        self.signweight[np.array([n>=850 for n,_,_,_ in title]),0] *= 1.3
        self.carweight[np.array([n>=850 for n,_,_,_ in cars])] *= 1.25
        self.paintweight[np.array([name=="edgeR" and n<=890 for n,_,name,_ in paint])] *= 2.1
        self.reg = np.array([26., 21., 3.5])
        self.smooth = np.array([19., 12., 2.5])
        self.prior = np.array([1.3,1.8,.95])
        self.base = self.residuals(np.zeros(3+r.CONTROLS.size))

    def width(self, uv):
        return np.linalg.norm(uv[self.front]-uv[self.rear],axis=1)

    def residuals(self, par):
        offset, ctrl = par[:3], par[3:].reshape(-1,3)
        shift,f = r.correction(self.x,self.y,self.z,self.f,offset,self.guide,self.basis @ ctrl)
        z = c.unit(self.z+(-shift[:,:1]*self.x+shift[:,1:]*self.y)/f[:,None])
        right = c.unit(np.cross(z, [0.,0.,1.]))
        norm = np.hypot(self.x[:,2],self.y[:,2])[:,None]
        x = (self.y[:,2:]*right+self.x[:,2:]*np.cross(right,z))/norm
        y = np.cross(x,z)
        camera = np.stack([x*f[:,None],-y*f[:,None],z],axis=1)
        eye = self.eye+offset
        pred = np.einsum("ijk,ik->ij", camera[self.n], self.obj-eye)
        pred = np.array([960,540])+pred[:,:2]/pred[:,2:]
        delta = pred-self.ref
        p = (self.road-eye)@camera[self.pn].transpose(0,2,1)
        v = np.array([960,540])+p[:,:,:2]/p[:,:,2:]-self.paintref[:,None]
        a0, step = v[:,:-1],np.diff(v,axis=1)
        dot = lambda a,b: np.einsum("ijk,ijk->ij",a,b)
        t = np.clip(-dot(a0,step)/dot(step,step),0.,1.)
        foot = a0+t[:,:,None]*step
        dist2 = np.where((p[:,:-1,2]>1)&(p[:,1:,2]>1),dot(foot,foot),np.inf)
        paint = np.sqrt(np.min(dist2,axis=1))
        wb = (self.width(pred)-self.wb)/self.wb
        return delta[:self.nc], delta[self.nc:], paint, wb

    def cost(self, par):
        car, sign, paint, wb = self.residuals(par)
        ctrl = par[3:].reshape(-1,3)
        bc, _, bp, bw = self.base
        # Additional one-sided penalties discourage local regressions.
        def excess(old, new, free):
            return np.maximum(new-old-free,0.)
        norm = lambda q: np.linalg.norm(q,axis=1)
        return np.hstack([(car*self.carweight[:,None]).ravel(),
                          (sign*self.signweight).ravel(), paint*self.paintweight, wb/.10,
                          par[:3]/self.prior, (ctrl/self.reg).ravel(),
                          (np.diff(ctrl,2,axis=0)/self.smooth).ravel(),
                          excess(norm(bc),norm(car),5)/30, excess(bp,paint,3)/28,
                          excess(abs(bw),abs(wb),.01)/.06])

    def solve(self):
        # The mount was selected separately using the same calibration split.
        bounds = [np.tile(q,len(r.CONTROLS)) for q in ([-50,-24,-4.],[50,40,5.])]
        return least_squares(lambda a:self.cost(np.r_[r.OFFSET,a]), np.zeros(r.CONTROLS.size),
                             bounds=bounds,ftol=1e-7, xtol=1e-7, max_nfev=50, x_scale="jac")

    def report(self, par):
        car, sign, paint, wb = self.residuals(par)
        print("offset",par[:3].round(4),"cost",round(self.cost(par)@self.cost(par),2))
        for label, err in (("cars",np.linalg.norm(car,axis=1)),
                           ("sign",np.linalg.norm(sign,axis=1)), ("paint",paint),
                           ("wheelbase %",np.abs(100*wb))):
            print(label,len(err),np.percentile(err,[50,90,100]).round(1))
        for n in sorted(set(row[0] for row in self.rows[self.nc:])):
            keep = [row[0]==n for row in self.rows[self.nc:]]
            print("sign",n,"du dv",*sign[keep].mean(axis=0).round(1))
        print("controls",par[3:].reshape(-1,3).round(3))


if __name__=="__main__":
    fit = Fit()
    result = fit.solve()
    print(result.message, "evaluations", result.nfev)
    fit.report(np.r_[r.OFFSET, result.x])
    assert np.max(abs(result.x-r.CONTROLS.ravel())) < .01
