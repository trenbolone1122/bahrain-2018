"""Build a local verification stage from crop.cpp's actual bridge archives.

Only the material shells are synthetic; no original texture is copied.
Sections are real references so that strong overrides have to compose
through the same asset boundary as the production layers.
"""
import argparse
from pathlib import Path
import sys

from pxr import Sdf, Usd, UsdGeom, UsdShade

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[2]/"setup"/"bridge"), str(HERE.parent/"track")]
import bridge
import surfaces


def stage_at(path, root):
    if path.exists():
        raise FileExistsError(path)
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, "Z")
    stage.SetFramesPerSecond(50.)
    stage.SetTimeCodesPerSecond(50.)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
    return stage


def section(folder, name):
    stage = stage_at(folder/(name+".usdc"), "/Part")
    hook = surfaces.pavement_hook(stage, {})
    for k, chunk in enumerate(bridge.iter_meshes(folder/(name+".bhs"))):
        index = f"{chunk.material.name}_{k:04d}"
        mat = UsdShade.Material.Define(stage, "/Part/Looks/"+index)
        mat.GetPrim().SetCustomDataByKey("bridge:finish", chunk.material.name)
        node = UsdShade.Shader.Define(stage, str(mat.GetPath())+"/Surface")
        node.CreateIdAttr("UsdPreviewSurface")
        node.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(chunk.material.color)
        st = UsdShade.Shader.Define(stage, str(mat.GetPath())+"/ST")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        mesh = bridge._author_mesh(stage, "/Part/Geometry/"+index, chunk, mat)
        hook(mesh, mat, chunk)
    if not stage.GetRootLayer().Save():
        raise RuntimeError("Section save failed")


def create(folder):
    for name in ("Circuit", "Pavement"):
        section(folder, name)
    source = folder/"Native.usda"
    stage = stage_at(source, "/World")
    track = UsdGeom.Xform.Define(stage, "/World/Track").GetPrim()
    for name in ("Circuit", "Pavement"):
        stage.DefinePrim("/World/Track/"+name, "Xform").GetReferences().AddReference("./"+name+".usdc")
    v = track.GetVariantSets().AddVariantSet("weather")
    for weather in ("wet", "dry"):
        v.AddVariant(weather)
        v.SetVariantSelection(weather)
        with v.GetVariantEditContext():
            track.CreateAttribute("test:mode", Sdf.ValueTypeNames.Token).Set(weather)
    if not stage.GetRootLayer().Save():
        raise RuntimeError("Root save failed")
    return source


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(create(parser.parse_args().folder.resolve()))
