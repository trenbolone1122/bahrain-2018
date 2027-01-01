"""Translate the unshifted 3x4 C++ placements; never expand the geometry."""
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

from bridge import add_instances


DTYPE = np.dtype([("model", "<i4"), ("m", "<f8", (3, 4))])
GROUPS = ("Grandstands", "Foliage", "Spectators")


def _xyzw(r):
    """Stable rotations at 180 degrees: divide by the largest q component."""
    x, y, z = (r[:, i, i] for i in range(3))
    signs = ((0, 1, 2), (1, 2, 0), (2, 0, 1))
    q4 = np.zeros((len(r), 4, 4))
    trace = x + y + z
    q4[:, 3, 3] = 1. + trace
    for i, j, k in signs:
        q4[:, i, i] = 1 + 2*r[:, i, i] - trace
        q4[:, i, j] = q4[:, j, i] = r[:, i, j] + r[:, j, i]
        q4[:, i, 3] = q4[:, 3, i] = r[:, k, j] - r[:, j, k]
    q = q4[np.arange(len(r)), np.argmax(q4.diagonal(axis1=1, axis2=2), axis=1)]
    return q / np.linalg.norm(q, axis=1, keepdims=True)


def _usd_matrix(m):
    dst = np.eye(4)
    dst[:, :3] = m.T
    return Gf.Matrix4d(dst.tolist())


class Placements:
    def __init__(self, stage, root, file, models):
        self.stage = stage
        self.root = root
        self.table = np.fromfile(file, dtype=DTYPE)
        self.ids = ids = self.table["model"]
        self.m = m = self.table["m"]
        if (not len(ids) or file.stat().st_size != len(ids)*DTYPE.itemsize
                or ids.min() < 0 or ids.max() >= models or not np.isfinite(m).all()):
            raise ValueError(f"Invalid placement archive: {file}")
        self.counts = np.bincount(ids, minlength=models)
        # Source native matrices map column vectors, with scale on each axis.
        # A lawn patch on a grade or a rising grandstand bay has true shear.
        # Keep every occurrence of these models as an exact native matrix.
        linear = m[:, :, :3]
        self.scales = np.linalg.norm(linear, axis=1)
        if min(self.scales.flat) <= 0 or (np.abs(np.linalg.det(linear)) < 1e-16).any():
            raise ValueError(f"Singular placement: {file}")
        self.rotations = r = linear / self.scales[:, None, :]
        err = np.max(np.abs(r.swapaxes(1, 2) @ r - np.eye(3)), axis=(1, 2))
        self.native = self.counts == 0
        self.native[ids[(err > 2e-10) | (np.linalg.det(r) < 0)]] = True
        self.points = np.flatnonzero(~self.native[ids])
        self.affines = np.flatnonzero(self.native[ids])
        if self.native.any():
            UsdGeom.Scope.Define(stage, root+"/Library").MakeInvisible()
        if len(self.points):
            UsdGeom.PointInstancer.Define(stage, root+"/Copies")

    def model_path(self, i):
        parent = "/Library" if self.native[i] else "/Copies"
        return self.root + parent + f"/Model_{i:04d}"

    def _native(self):
        # Populate via Sdf in a change block. Recomposition once, not once
        # per blade patch; each model retains its own Looks under its root.
        root = self.root+"/Affine"
        UsdGeom.Scope.Define(self.stage, root)
        layer = self.stage.GetRootLayer()
        parent = layer.GetPrimAtPath(root)
        refs = {i: Sdf.Reference("", Sdf.Path(self.model_path(i)))
                for i in np.flatnonzero(self.native)}
        order = Vt.TokenArray(["xformOp:transform"])
        with Sdf.ChangeBlock():
            for j, i in enumerate(self.affines):
                if j % 1024 == 0:
                    group = Sdf.PrimSpec(parent, f"G{j//1024:04d}", Sdf.SpecifierDef, "Scope")
                p = Sdf.PrimSpec(group, f"I{i:07d}", Sdf.SpecifierDef, "Xform")
                p.referenceList.prependedItems = [refs[self.ids[i]]]
                p.instanceable = True
                op = Sdf.AttributeSpec(p, "xformOp:transform", Sdf.ValueTypeNames.Matrix4d)
                op.default = _usd_matrix(self.m[i])
                seq = Sdf.AttributeSpec(p, "xformOpOrder", Sdf.ValueTypeNames.TokenArray,
                                        Sdf.VariabilityUniform)
                seq.default = order

    def _points(self):
        ids = np.flatnonzero(~self.native)
        table = np.full(len(self.native), -1, np.int32)
        table[ids] = np.arange(len(ids))
        p = self.points
        q = _xyzw(self.rotations[p])
        inst = add_instances(self.stage, self.root+"/Copies",
                             [self.model_path(i) for i in ids],
                             table[self.ids[p]], self.m[p, :, 3],
                             orientations=q[:, [3, 0, 1, 2]], scales=self.scales[p])
        # Keep both, since older runtime clients ignore orientationsf.
        precise = hasattr(inst, "CreateOrientationsfAttr")
        if precise:
            inst.CreateOrientationsfAttr(
                Vt.QuatfArray.FromNumpy(np.ascontiguousarray(q, np.float32)))
        tc = Usd.TimeCode.Default()
        actual = np.asarray(inst.ComputeInstanceTransformsAtTime(tc, tc))
        if actual.shape != (len(p), 4, 4):
            raise ValueError(f"{self.root}: incomplete point placements")
        err = np.max(np.abs(actual[:, :, :3].transpose(0, 2, 1) - self.m[p]))
        if not np.isfinite(err) or err > (1.e-4 if precise else 5.e-3):
            raise ValueError(f"{self.root}: point transform roundtrip error {err}")
        extent = inst.ComputeExtentAtTime(tc, tc)
        if len(extent) == 2:
            inst.CreateExtentAttr(extent)
        return {"orientationsf": precise, "point_matrix_max_abs_error": float(err)}

    def write(self):
        data = {"instances": len(self.ids), "point_instances": len(self.points),
                "native_instances": len(self.affines)}
        if len(self.points):
            data.update(self._points())
        if len(self.affines):
            self._native()
        return data
