"""Component rig; only the enclosing race layer animates the chassis.

Angles passed to drive() are radians. The USD spin op is explicitly unwrapped
degrees so that motion is well-defined even above a half turn per frame.
Newton samples, when provided, replace the complete studio linkage solution.
"""
from __future__ import annotations

from functools import lru_cache
import math
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

if __package__:
    from .spec import ORDER, COLUMN, COLUMN_AXIS, DRS, EYE, JACK, FLAP_OPEN_RAD, read_manifest
else:
    from spec import ORDER, COLUMN, COLUMN_AXIS, DRS, EYE, JACK, FLAP_OPEN_RAD, read_manifest

DEG = 180.0 / math.pi
I3 = np.eye(3)
Y = I3[1]
HOME = np.array([0.,0.,0.,1.])
M = lru_cache(maxsize=1)(read_manifest)


def values(obj, shape, key):
    a = np.asarray(obj, dtype=np.float64)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"{key}: expected finite {shape}, got {a.shape}")
    return a


def unit(v):
    d = np.linalg.norm(v)
    if d < 1.e-12:
        raise ValueError("Zero direction or quaternion")
    return v/d


def quat(axis, angle):
    x,y,z = np.asarray(axis)*math.sin(.5*angle)
    return np.array([x,y,z,math.cos(.5*angle)])


def rot(q):
    x,y,z,w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def qmul(a,b):
    x,y,z,w = a
    i,j,k,l = b
    return np.array([w*i+x*l+y*k-z*j,w*j+y*l+z*i-x*k,
                     w*k+z*l+x*j-y*i,w*l-x*i-y*j-z*k])


def between(a,b):
    """Shortest arc over the small operating range of a rod or flexible lead."""
    v = np.cross(a,b)
    w = np.linalg.norm(a)*np.linalg.norm(b)+a@b
    return unit(np.array([v[0],v[1],v[2],w]))


def _pose(translation, orientation, a, q, t):
    x,y,z,w = map(float,q)
    translation.Set(Gf.Vec3d(*map(float,a)), t)
    orientation.Set(Gf.Quatd(w,x,y,z), t)


def _flex(op,a,rest,current,t):
    # Stretch only along the lead, not in its cross section. No structural
    # member uses this op. Matrices use USD's row-vector convention.
    direction = unit(rest)
    ratio = np.linalg.norm(current)/np.linalg.norm(rest)
    linear = rot(between(rest,current)) @ (I3 + (ratio-1)*np.outer(direction,direction))
    m = np.eye(4)
    m[:3,:3] = linear.T
    m[3,:3] = a
    op.Set(Gf.Matrix4d(m.tolist()), t)


def _prim(stage,path):
    p = stage.GetPrimAtPath(path)
    if not p:
        raise KeyError(f"Required rig assembly missing: {path}")
    return p


def _metadata(prim,key,kind,val):
    prim.CreateAttribute("rig:"+key,kind,custom=True).Set(val)


def _guide(obj):
    obj.CreatePurposeAttr(UsdGeom.Tokens.guide)
    obj.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    return obj.GetPrim()


def _proxies(stage,root,info):
    """A scale-free chassis collision box and four non-colliding query shells."""
    center = np.array(info["body_offset_m"])
    half = np.array([2.04,.575,.244])
    box = UsdGeom.Mesh.Define(stage,root+"/"+info["chassis_proxy"])
    p = [[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]]
    box.CreatePointsAttr((center + half*np.asarray(p)).tolist())
    box.CreateFaceVertexCountsAttr([4]*6)
    box.CreateFaceVertexIndicesAttr([0,3,2,1, 4,5,6,7, 0,1,5,4, 1,2,6,5, 2,3,7,6, 3,0,4,7])
    box.CreateExtentAttr([(center-half).tolist(),(center+half).tolist()])
    box.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    proxy = _guide(box)
    UsdPhysics.CollisionAPI.Apply(proxy).CreateCollisionEnabledAttr(True)
    UsdPhysics.MeshCollisionAPI.Apply(proxy).CreateApproximationAttr("boundingCube")
    for w in info["wheels"].values():
        tire = UsdGeom.Cylinder.Define(stage,root+"/"+w["wheel_query"])
        tire.CreateAxisAttr(UsdGeom.Tokens.y)
        tire.CreateRadiusAttr(w["loaded_radius_m"])
        tire.CreateHeightAttr(w["tread_width_m"])
        proxy = _guide(tire)
        UsdPhysics.CollisionAPI.Apply(proxy).CreateCollisionEnabledAttr(False)
        _metadata(proxy,"queryOnly",Sdf.ValueTypeNames.Bool,True)


def prepare(stage, root, asset_id, info, sleeves):
    """Author the small reference/controls layer at rest, once per asset."""
    car = _prim(stage,root)
    names = Sdf.ValueTypeNames
    precision = UsdGeom.XformOp.PrecisionDouble
    _metadata(car,"assetId",names.Token,asset_id)
    _metadata(car,"bodyOffset",names.Double3,Gf.Vec3d(*info["body_offset_m"]))
    _metadata(car,"wheelOrder",names.TokenArray,list(ORDER))
    _metadata(car,"wheelbase",names.Double,info["wheelbase_m"])
    _metadata(car,"origin",names.String,info["origin"])
    _metadata(car,"solver",names.String,"Drive with Newton cache in local SI coordinates; see cars/rig.py")

    def component(path):
        return UsdGeom.Xformable(_prim(stage,root+"/"+path))

    def rigid(path):
        node = component(path)
        node.AddTranslateOp(precision)
        node.AddOrientOp(precision)
        return node.GetPrim()

    def flex(path,a,b):
        node = component(path)
        node.AddTransformOp(precision)
        _metadata(node.GetPrim(),"inboard",names.Double3,Gf.Vec3d(*a))
        _metadata(node.GetPrim(),"outboard",names.Double3,Gf.Vec3d(*b))

    for w in info["wheels"].values():
        corner = _prim(stage,root+"/"+w["path"])
        _metadata(corner,"hubCenter",names.Double3,Gf.Vec3d(*w["center_m"]))
        _metadata(corner,"contact",names.Double3,Gf.Vec3d(*w["contact_m"]))
        _metadata(corner,"kingpinAxis",names.Double3,Gf.Vec3d(*w["steering_axis"]["unit"]))
        _metadata(corner,"kingpinPoint",names.Double3,Gf.Vec3d(*w["steering_axis"]["point_m"]))
        rigid(w["upright"])
        component(w["axle"]).AddRotateXOp(precision).Set(w["camber_x_deg"])
        component(w["spin"]).AddRotateYOp(precision)
        for r in w["links"]:
            p = rigid(r["path"])
            _metadata(p,"length",names.Double,r["length_m"])
            _metadata(p,"inboard",names.Double3,Gf.Vec3d(*r["in_m"]))
            _metadata(p,"outboard",names.Double3,Gf.Vec3d(*r["out_m"]))
            _metadata(p,"joint",names.Token,r["inboard_joint"])
        for r in w["services"]:
            flex(r["path"],r["in_m"],r["out_m"])
    rigid(info["cockpit"]["path"])
    for sleeve,(a,b) in sleeves.items():
        flex("Cockpit/"+sleeve,a,b)
    flap = component(info["drs"]["path"])
    flap.AddTranslateOp(precision).Set(Gf.Vec3d(*DRS))
    flap.AddRotateYOp(precision)
    flex(info["drs"]["actuator"],JACK,EYE)
    _proxies(stage,root,info)
    CarRig(stage, root, asset_id).drive(None,[0]*4,[0]*4,[0]*4)


class Preview:
    """Rigid geometric closure for inspection only, not a race dynamics solver.

    Hub height + four wishbone lengths + either front heading or rear toe
    length determine the upright. Solve the five free increments about the hub;
    intersect the inboard bellcrank circle and rack line with their rod spheres.
    """
    def __init__(self, wheel):
        self.center = np.asarray(wheel["center_m"])
        self.front = wheel["steered"]
        self.a = np.array([r["in_m"] for r in wheel["links"]])
        self.b = np.array([r["out_m"] for r in wheel["links"]])
        self.v = self.b-self.a
        self.length = np.linalg.norm(self.v,axis=-1)
        self.pick = [0,1,2,3] if self.front else [0,1,2,3,5]
        self.offsets = self.b-self.center
        self.axis = np.asarray(wheel["steering_axis"]["unit"])
        # The same 75 mm nominal rocker radius and X hinge as newton_link.
        _,y,z = self.v[4]
        perpendicular = unit(np.array([0.,-z,y]))
        if perpendicular[1]*self.a[4,1] > 0:
            perpendicular *= -1
        self.pivot = self.a[4]+.075*perpendicular

    def solve(self, steer, compression):
        a = self.a.copy()
        p = self.center.copy()
        p[2] += compression
        q = quat(self.axis,steer if self.front else 0.)
        n = np.array([-math.sin(steer),math.cos(steer),0.])
        for _ in range(10):
            rotation = rot(q)
            r = self.offsets @ rotation.T
            b = p+r
            difference = (b-a)[self.pick]
            length = np.linalg.norm(difference,axis=1)
            direction = difference/length[:,None]
            errors = length-self.length[self.pick]
            jac = np.column_stack((direction[:,:2],np.cross(r[self.pick],direction)))
            if self.front:
                heading = rotation[:,0]
                errors = np.append(errors,heading@n)
                jac = np.vstack((jac, np.r_[0.,0.,np.cross(heading,n)]))
            if max(abs(errors)) < 2e-11:
                break
            delta = np.linalg.solve(jac,-errors)
            p[:2] += delta[:2]
            theta = np.linalg.norm(delta[2:])
            if theta > 1e-14:
                q = unit(qmul(quat(delta[2:]/theta,theta),q))
        else:
            raise RuntimeError(f"Preview cannot close: steer={steer}, bump={compression}")
        if self.front:
            v = b[5]-a[5]
            s = self.length[5]**2-v[0]**2-v[2]**2
            a[5,1] = b[5,1]-math.copysign(math.sqrt(s),self.v[5,1])
        # Circle-sphere intersection with continuous branch through the rest pose.
        arm = a[4]-self.pivot
        v = b[4]-self.pivot
        c = (v@v+arm@arm-self.length[4]**2)/(2*np.linalg.norm(v[1:])*.075)
        if abs(c) > 1.+1.e-9:
            raise RuntimeError("Rocker beyond range")
        alpha = math.acos(float(np.clip(c,-1.,1.)))
        phi = math.atan2(v[2],v[1])
        options = [self.pivot + np.array([0.,.075*math.cos(t),.075*math.sin(t)])
                   for t in (phi-alpha,phi+alpha)]
        a[4] = min(options,key=lambda x: np.linalg.norm(x-self.a[4]))
        qlinks = np.empty((6,4))
        for i in (0,2):
            hinge = unit(self.a[i]-self.a[i+1])
            old = np.cross(hinge,self.v[i])
            new = np.cross(hinge,b[i]-a[i])
            angle = math.atan2(hinge@np.cross(old,new),old@new)
            qlinks[i] = qlinks[i+1] = quat(hinge,angle)
        for i in (4,5):
            qlinks[i] = between(self.v[i],b[i]-a[i])
        return p,q,a,b,qlinks


class CarRig:
    """Bind once per non-instanceable /Car reference. Never touches chassis ops."""
    def __init__(self, stage, path, asset_id):
        self.stage = stage
        self.path = str(path).rstrip("/")
        self.asset_id = asset_id
        self.info = M()[asset_id]
        self.root = _prim(stage,self.path)
        if self.root.GetAttribute("rig:assetId").Get() != asset_id:
            raise ValueError(f"{self.path} does not reference a prepared {asset_id}")
        if self.root.IsInstance():
            raise ValueError("Car references need per-car animation; do not instance the root")

        def attr(rel,name):
            p = _prim(stage,self.path+"/"+rel)
            result = p.GetAttribute(name)
            if not result:
                raise KeyError(f"{p.GetPath()}.{name} not found")
            return result

        def op(rel,name):
            return attr(rel,"xformOp:"+name)

        def pose(rel):
            return op(rel,"translate"),op(rel,"orient")

        def flex(rel):
            a,b = (np.asarray(attr(rel,"rig:"+k).Get(),dtype=float) for k in ("inboard","outboard"))
            return op(rel,"transform"),a,b

        self.previews = []
        self.wheels = []
        for name in ORDER:
            w = self.info["wheels"][name]
            self.previews.append(Preview(w))
            self.wheels.append((pose(w["upright"]),op(w["spin"],"rotateY"),
                                [pose(r["path"]) for r in w["links"]],
                                [flex(r["path"]) for r in w["services"]]))
        self.flap = op(self.info["drs"]["path"],"rotateY")
        self.jack = flex(self.info["drs"]["actuator"])
        self.column = pose(self.info["cockpit"]["path"])
        self.sleeves = [flex("Cockpit/Sleeve"+s) for s in ("L","R")]

    def tires(self, name):
        selector = self.root.GetVariantSet("tires")
        if name not in ("dry","wet") or name not in selector.GetVariantNames():
            raise ValueError(f"Expected dry or wet, not {name!r}")
        if not selector.SetVariantSelection(name):
            raise RuntimeError(f"Unable to select {name} at {self.path}")
        return self

    def drive(self, timecode, spin, steer, compression, cockpit=0, drs=0, links=None):
        """FL FR RL RR arrays in rad, rad and m. None uses the studio fixture.

        A Newton sample supplies authoritative local body poses in xyzw order;
        no second steering or jounce transforms are applied to those poses.
        """
        t = Usd.TimeCode.Default() if timecode is None else timecode
        spins = values(spin,(4,),"spin")
        steering = values(steer,(4,),"steer")
        bump = values(compression,(4,),"compression")
        if not math.isfinite(cockpit) or not math.isfinite(drs):
            raise ValueError("Non-finite cockpit or DRS control")
        if links is not None:
            position = values(links["upright_pos"],(4,3),"upright_pos")
            orientation = values(links["upright_quat"],(4,4),"upright_quat")
            bounds_a = values(links["in_m"],(4,6,3),"in_m")
            bounds_b = values(links["out_m"],(4,6,3),"out_m")
            rotation = values(links["quat"],(4,6,4),"quat") if "quat" in links else None
        for k, (upright,spin_op,rods,lines) in enumerate(self.wheels):
            rest = self.previews[k]
            if links is None:
                p,q,a,b,qlinks = rest.solve(steering[k],bump[k])
            else:
                p,q,a,b = position[k],unit(orientation[k]),bounds_a[k],bounds_b[k]
                qlinks = (rotation[k] if rotation is not None else
                          [between(rest.v[i],b[i]-a[i]) for i in range(6)])
            _pose(*upright,p,q,t)
            spin_op.Set(float(DEG*spins[k]),t)
            for i,pair in enumerate(rods):
                _pose(*pair,a[i],unit(qlinks[i]),t)
            delta = rot(q)
            for matrix,origin,end in lines:
                tip = p + delta @ (end-rest.center)
                _flex(matrix,origin,end-origin,tip-origin,t)
        handle = quat(COLUMN_AXIS,float(cockpit))
        _pose(*self.column,COLUMN,handle,t)
        for matrix,shoulder,wrist in self.sleeves:
            current = COLUMN + rot(handle)@(wrist-COLUMN)
            _flex(matrix,shoulder,wrist-shoulder,current-shoulder,t)
        angle = FLAP_OPEN_RAD*min(1.,max(0.,float(drs)))
        self.flap.Set(angle*DEG,t)
        matrix,base,eye = self.jack
        pin = DRS + rot(quat(Y,angle))@(eye-DRS)
        _flex(matrix,base,eye-base,pin-base,t)
        return self


def studio_drive(rig):
    """50 fps control exercise. 0 and 50 are neutral; 25 is full DRS."""
    for f in range(51):
        theta = math.tau*f/50
        steer = math.sin(theta)
        lift = .5-.5*math.cos(theta)
        spin = 2*theta
        if f in (0,50):
            steer = lift = 0.
        rig.drive(f,[spin]*4,[.205*steer,.19*steer,0.,0.],
                  [.018*lift,.011*lift,.009*lift,.015*lift],1.15*steer,lift)
