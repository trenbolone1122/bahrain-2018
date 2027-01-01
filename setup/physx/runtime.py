"""Small OVPhysX session adapter. All arrays crossing its boundary are owned copies.

API reference: https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/read_write/vehicles.html
The wheel's attachment helper registers PhysX schemas without importing a second USD.
"""
from contextlib import contextmanager
from importlib.metadata import version
from pathlib import Path
import platform
import numpy as np


def configure(device):
    import ovphysx
    from ovphysx.types import GlobalConfigKey
    ovphysx.set_global_config(GlobalConfigKey.CPU_ONLY, device == "cpu")
    if bool(ovphysx.PhysX.get_cpu_mode()) != (device == "cpu"):
        raise RuntimeError("OVPhysX CPU_ONLY setting was not applied")
    report = dict(python=platform.python_version(), system=platform.system(),
                  arch=platform.machine(), libc=platform.libc_ver(),
                  cpu_only=bool(ovphysx.PhysX.get_cpu_mode()),
                  versions={p: version(p) for p in (
                      "ovphysx", "ovstage", "physx-usd-schemas", "warp-lang", "numpy", "packaging")})
    print("RUNTIME", report, flush=True)
    return report


@contextmanager
def simulation(path, *, direct_gpu=False):
    from ovphysx import PhysX, PhysXConfig
    from ovphysx.samples.python_samples.session_write import attach_scene
    if direct_gpu:
        # OVPhysX 0.8 explicitly documents this override. Enabling GPU dynamics
        # alone still returns *host* position/velocity in default readback mode.
        # https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/simulation_data/gpu_data.html
        px = PhysX(config=PhysXConfig(carbonite_overrides={"/physics/suppressReadback": True}),
                   active_cuda_gpus="0")
    else:
        px = PhysX()
    stage = None
    try:
        stage = attach_scene(px, Path(path).resolve())
        px.wait_all()
        yield px
    finally:
        try:
            px.wait_all()
        finally:
            try:
                if stage is not None:
                    px.wait_task(px.detach_ovstage())
                    stage.destroy()
            finally:
                px.destroy()


class Rows:
    """A stable, path-keyed channel in a single topology.

    OVStage can choose a different group/order for any attribute. Resolve tokens
    and prim lists, never trust row number as a car or wheel ID. Reject omitted
    columns, repeated rows, or sparse buffers rather than retaining stale data.
    """
    def __init__(self, stack, px, kind, pattern, paths, device="cpu"):
        from ovphysx.types import SimObjectType
        self.px, self.device = px, device
        self.q = stack.enter_context(
            px.query(getattr(SimObjectType, kind), pattern=pattern, metadata=True).wait())
        self.index = {p:i for i,p in enumerate(paths)}
        count = self.q.metadata.total_prim_count
        if len(paths) != len(self.index) or len(paths) != count:
            raise RuntimeError(f"{kind} {pattern}: expected {paths}, got {count} rows")
        self.tokens, self.order = {}, {}
        self.devices = set()
        self.devices_by_column = {}

    def indices(self, group):
        key = group.prim_list.raw_id, group.prim_offset, group.prim_count
        if key not in self.order:
            paths = self.q.dictionary.get_path_strings(group.prim_list)
            paths = paths[group.prim_offset:group.prim_offset+group.prim_count]
            self.order[key] = np.asarray([self.index[p] for p in paths], dtype=np.intp)
        return self.order[key]

    def read(self, names):
        names = tuple(names)
        if names not in self.tokens:
            self.tokens[names] = {self.q.dictionary.intern_token(n).raw_id:n for n in names}
        by_token = self.tokens[names]
        result, used = {}, {n:np.zeros(len(self.index), dtype=np.int8) for n in names}
        mismatches = []
        with self.px.read(self.q, names).wait() as session:
            while (g := session.fetch_next().wait()) is not None:
                try:
                    if (g.is_array or g.is_delete or g.prim_index_map is not None
                            or g.index_map is not None or len(g.tensors) != 1):
                        raise RuntimeError(f"Expected a single dense tensor for {names}")
                    name = by_token[g.attribute.raw_id]
                    rows = self.indices(g)
                    actual = str(g.tensors[0].device)
                    self.devices.add(actual)
                    self.devices_by_column.setdefault(name,set()).add(actual)
                    if actual != self.device:
                        mismatches.append(f"{name}: {actual} tensor, expected {self.device} memory")
                    # Copy in-session. Warp's zero-copy CPU NumPy view dies on
                    # close. A device array's .numpy() waits for its host copy.
                    values = g.tensors[0].numpy().copy().reshape(len(rows), -1)
                    if name not in result:
                        result[name] = np.empty((len(self.index), values.shape[1]), dtype=values.dtype)
                    result[name][rows] = values
                    used[name][rows] += 1
                finally:
                    del g
        if mismatches:
            raise RuntimeError("; ".join(mismatches))
        missing = {k:v.tolist() for k,v in used.items() if (v != 1).any()}
        if missing:
            raise RuntimeError(f"Missing or repeated OVPhysX rows: {missing}")
        return {k:v[:,0] if v.shape[1] == 1 else v for k,v in result.items()}

    def write(self, *, mapped_copy=False, **cols):
        names = list(cols)
        data = {k:np.asarray(v).reshape(len(self.index), -1) for k,v in cols.items()}
        if not all(np.isfinite(v).all() for v in data.values()):
            raise ValueError("Non-finite PhysX input")
        used = np.zeros((len(names),len(self.index)), dtype=np.int8)
        mapped = {k:np.empty_like(v,dtype=np.float32) for k,v in data.items()} if mapped_copy else {}
        with self.px.write(self.q, names).wait() as session:
            while (g := session.fetch_next().wait()) is not None:
                rows = self.indices(g)
                field = names[g.attribute_index]
                if len(g.tensors) != 1 or str(g.tensors[0].device) != "cpu":
                    raise RuntimeError(f"{field}: expected mapped CPU tensor")
                target = g.tensors[0].numpy()
                target[...] = data[field][rows].reshape(target.shape)
                if mapped_copy:
                    mapped[field][rows] = target.reshape(len(rows),-1)
                del target
                session.commit(g).wait()
                used[g.attribute_index,rows] += 1
        if (used != 1).any():
            raise RuntimeError(f"No unique write row for {names}: {used}")
        return mapped
