"""CPU projection of two physical displays. No camera, animation or USD writes."""
import argparse
from hashlib import sha256

import numpy as np

import candidate

ZOOM_SHA = "27bae6e5479f0def1013922a6658cdf32fd970bba718d4ef346cc23b13cea432"
# XYZ at face centre, +right tangent in degrees from +X, width, height (m).
RAIL = np.array([738.9185181, 16.85857391, 4.775, -2.34694, 22.25, 1.58])
FIXED = np.array([761.10, 51.46, 4.62, -23.21, 24.74, 1.88])

# Visible source clicks, zero-based frame, 1920 x 1080 from upper left.
# First 3 are tyre centres, then left and right extents of the title and
# the black housing at mid-height. Occluded/clipped or unlit = None.
NAMES = ("blue", "red1", "red2", "titleL", "titleR", "faceL", "faceR")
FIT = {
    720: ((354,282),(482,281),(605,280),(721,279),(1077,277),(232,283),(1122,277)),
    787: ((204,296),(332,294),(455,293),(571,292),(928,289),(84,294),(973,291)),
    844: ((48,196),(171,195),(288,194),(399,193),(742,191),None,(783,191)),
    985: ((1242,340),None,(1572,333),(1733,325),None,None,None),
   1045: ((1064,290),None,(1381,282),(1534,275),None,None,None),
}
# Additional frames read after selecting FIXED. No refit or thresholding.
CHECK = {
    742: ((292,273),(408,273),(519,272),(624,272),(948,270),(177,275),(989,271)),
    818: ((219,157),(382,155),(537,154),(685,152),(1139,150),(63,157),(1198,151)),
    846: (None,None,None,(367,200),(703,199),None,(745,198)),
    960: ((1245,335),None,(1576,328),(1738,320),None,None,None),
   1000: (None,None,None,(1696,324),None,None,None),
   1060: ((1044,277),None,(1357,269),(1508,262),None,None,None),
}
# Measured on paritytest01-1 JPEGs, not from OG images. Horizontal bounding
# box of bright title pixels: R>=120, G>=150, B>=156, B-R>10 in title ROI.
PARITY = {720:(723,1060), 787:(659,997), 844:(428,768),
          985:(873,1365), 1045:(707,1181)}
PIT60 = np.array([(520,358),(592,360),(592,383),(520,382)])


def points(p):
    """Projected art anchors live on the face, ignoring its <9 mm relief."""
    x,y,z,yaw,w,h = p
    a = np.deg2rad(yaw)
    right = np.array([np.cos(a),np.sin(a),0.])
    up = np.array([0.,0.,1.])
    dt = 18.20571 * .60 * .85 / 2
    coords = [(-8.24,.08),(-5.22,.08),(-2.19,.08),(5.335-dt,0),(5.335+dt,0),
              (-11.125,0),(11.125,0),(-11.125,.79),(11.125,.79),
              (11.125,-.79),(-11.125,-.79), (5.335-dt,.310284),(5.335-dt,-.310284)]
    return np.array([p[:3]+right*u*w/22.25+up*v*h/1.58 for u,v in coords])


class Lens:
    def __init__(self, original):
        rows = candidate.source()
        if not original:
            rows = candidate.build(rows, "zoom")
            assert sha256(candidate.as_bytes(rows)).hexdigest() == ZOOM_SHA
        self.x,self.y,self.z = candidate.basis(rows)
        self.eye = candidate.vec(rows,"eye")
        self.f = np.array([float(r["focal_px"]) for r in rows])

    def px(self,n,world):
        d = world-self.eye[n]
        z = d @ self.z[n]
        assert (z > 0).all()
        return np.stack([960+self.f[n]*(d @ self.x[n])/z,
                         540-self.f[n]*(d @ self.y[n])/z],axis=-1)

    def ray(self,n,uv):
        u,v = uv
        return self.z[n] + ((u-960)*self.x[n]-(v-540)*self.y[n])/self.f[n]


def triangulate(lens):
    """Intersect sightlines in XY only; compare separate Z estimates."""
    for i in (0,2,3):
        pts = []
        for n in (720,787,844):
            for m in (985,1045):
                a,b = lens.ray(n,FIT[n][i]),lens.ray(m,FIT[m][i])
                dn,dm = np.linalg.solve(np.stack([a,-b],1)[:2],
                                        (lens.eye[m]-lens.eye[n])[:2])
                p,q = lens.eye[n]+dn*a,lens.eye[m]+dm*b
                assert np.max(np.abs(p[:2]-q[:2])) < 1e-7
                pts.append((*p,q[2]))
        print(f"{NAMES[i]} sightlines XYZ4 Z5 (m): median {np.median(pts,0).round(2)};"
              f" min {np.min(pts,0).round(2)}; max {np.max(pts,0).round(2)}")
    a = np.deg2rad(RAIL[3])
    normal = np.array([np.sin(a), -np.cos(a), 0.])
    for n in (720,985):
        ray = lens.ray(n,FIT[n][3])
        t = ((RAIL[:3]-lens.eye[n]) @ normal)/(ray @ normal)
        hit = lens.eye[n]+t*ray
        print(f"f{n} left title ray on existing rail (m): {hit.round(2)}")


def residual(lens,p,n,refs):
    uv = lens.px(n,points(p))
    return np.array([uv[i]-r for i,r in enumerate(refs) if r is not None])


def solve_horizontal(lens):
    """Unweighted Gauss-Newton, positions in metres and yaw in degrees."""
    def cost(v):
        p = FIXED.copy()
        p[[0,1,3,4]] = v
        return np.concatenate([residual(lens,p,n,row)[:,0] for n,row in FIT.items()])
    v = RAIL[[0,1,3,4]]
    h = 1.e-4
    for _ in range(25):
        j = np.stack([(cost(v+b)-cost(v-b))/(2*h) for b in h*np.eye(4)],axis=1)
        dv = np.linalg.lstsq(j, -cost(v),rcond=None)[0]
        v += dv
        if np.max(np.abs(dv)) < 1e-7:
            break
    print("Re-solved horizontal [X Y yaw width] (Z and height fixed):",v.round(4))
    return v


def report(lens,data,details):
    errors = {"S4":[], "S5":[]}
    print("frame N   old RMS    new RMS     new mean du,dv     title L, projected vs source")
    for n,refs in data.items():
        d = np.stack([residual(lens,p,n,refs) for p in (RAIL,FIXED)],axis=1)
        err = np.linalg.norm(d,axis=2)
        errors["S4" if n<960 else "S5"].extend(err)
        rms0,rms1 = np.sqrt(np.mean(err**2,axis=0))
        du,dv = d[:,1,:].mean(axis=0)
        uv = lens.px(n,points(FIXED))
        print(f"{n:4}  {len(d)}   {rms0:8.1f}   {rms1:8.1f}   {du:+7.1f} {dv:+7.1f}"
              f"       ({uv[3,0]:.1f}, {uv[3,1]:.1f}) vs {refs[3]}")
        if details:
            print("  corners TL TR BR BL",uv[7:11].round(1).tolist())
            print("  title L vertical span",uv[11:,1].round(1))
            for label,p,q in zip(NAMES,uv,refs):
                if q is not None:
                    print(f"    {label:<7} OG {str(q):12} proposed {p.round(1)}"
                          f"  delta {(p-q).round(1)}")
    for k,d in errors.items():
        a = np.array(d)
        print(f"{k}, {len(a)} points, [old,new] median {np.median(a,0).round(1)},"
              f" max {a.max(0).round(1)}, improved {np.sum(a[:,1]<a[:,0])}")


def title_scan(lens,clip):
    """Optional read-only reference scan. Never selects by reprojection error."""
    import cv2
    import subprocess
    cv2.setNumThreads(1)
    with open(clip,"rb") as f:
        digest = sha256()
        for chunk in iter(lambda: f.read(1<<20), b""):
            digest.update(chunk)
    if digest.hexdigest() != "05b2245a7a96882042c54d95d857d08ed4e3c09c7e12cc167abe00eb85098946":
        raise ValueError("expected the original supplied clip")
    for start,stop in ((720,858),(960,1070)):
        samples = []
        missing = []
        cmd = ["ffmpeg","-v","error","-threads","1","-ss",str(start/50),"-i",str(clip),
               "-an","-frames:v",str(stop-start+1),"-vf","crop=1920:410:0:0",
               "-f","rawvideo","-pix_fmt","rgb24","-threads","1","-"]
        with subprocess.Popen(cmd,stdout=subprocess.PIPE) as p:
            for n in range(start,stop+1):
                rgb = np.frombuffer(p.stdout.read(1920*410*3),np.uint8).reshape(410,1920,3)
                r,g,b = rgb.transpose(2,0,1)
                bright = cv2.inRange(rgb,(125,158,180),(255,255,255))
                bright &= cv2.compare(cv2.subtract(b,r),12,cv2.CMP_GT)
                bright &= cv2.compare(b,g,cv2.CMP_GE)
                joined = cv2.morphologyEx(bright,cv2.MORPH_CLOSE,np.ones((7,25),np.uint8))
                stats = cv2.connectedComponentsWithStats(joined)[2]
                groups = [(x,y,w,h) for x,y,w,h,_ in stats if x>0 and w>=150 and
                          18<=h<=48 and w>=4*h and bool(x+w>=1896)==bool(n>=960)]
                if len(groups)!=1:
                    missing.append(n)
                    continue
                x,y,w,h = groups[0]
                glyph = np.where(bright[y:y+h,x:x+20])[0]
                uv = [x, y+(glyph.min()+glyph.max())*.5]
                errors = np.stack([lens.px(n,points(board))[3]-uv for board in (RAIL,FIXED)])
                samples.append((n,errors))
            if p.wait()!=0:
                raise RuntimeError("reference decoder failed")
        print(f"Title scan {start}-{stop}, rejected frames: {missing}")
        frames,delta = map(np.asarray,zip(*samples))
        for label,keep in (("all",np.ones(len(frames),bool)),
                           ("no manual frames",~np.isin(frames,list(FIT)+list(CHECK)))):
            d = delta[keep]
            err = np.linalg.norm(d,axis=2)
            print(f"  {label} N={len(d)} [old,new] median {np.median(err,0).round(1)},"
                  f" max {err.max(0).round(1)}, improved {np.sum(err[:,1]<err[:,0])},"
                  f" worst new f{frames[keep][err[:,1].argmax()]}")
            print(f"    new du,dv range {d[:,1].min(0).round(1)} .. {d[:,1].max(0).round(1)}")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--original",action="store_true",help="test original cameras, not parity zoom")
    cli.add_argument("--details",action="store_true")
    cli.add_argument("--scan",metavar="CLIP",help="measure visible title starts (needs FFmpeg and OpenCV)")
    args = cli.parse_args()
    lens = Lens(args.original)
    print("Camera:", "original" if args.original else "zoom S4; otherwise original")
    pit = np.array([[-106.,-23.4+u*4.25,4.27+v*1.425]
                    for u,v in ((-1,1),(1,1),(1,-1),(-1,-1))])
    uv60 = lens.px(60,pit)
    print("Pit f60 corners TL TR BR BL:",uv60.round(2).tolist())
    assert np.linalg.norm(uv60-PIT60,axis=1).max() < 3.5
    print("Fixed panel corners TL TR BR BL (m):",points(FIXED)[7:11].round(5).tolist())
    if not args.original:
        old = np.array([lens.px(n,points(RAIL))[3:5,0]-meas for n,meas in PARITY.items()])
        print("Old predicted vs parity title ends, largest horizontal difference:",
              round(float(np.abs(old).max()),2),"px")
        assert np.abs(old).max() < 4.
        fit = solve_horizontal(lens)
        assert np.max(np.abs(fit-FIXED[[0,1,3,4]])) < .04
    triangulate(lens)
    print("Placement frames:")
    report(lens,FIT,args.details)
    print("After-selection checks:")
    report(lens,CHECK,args.details)
    if args.scan:
        title_scan(lens,args.scan)


if __name__ == "__main__":
    main()
