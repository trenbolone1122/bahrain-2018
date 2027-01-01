"""Small hardware admission probe. No driver installation or package-license prompts."""
from pathlib import Path
import os
import modal
app = modal.App("job-bahrain-rtx-hardware")
vol = modal.Volume.from_name("bahrain-ovrtx-work", create_if_missing=True)
img = (modal.Image.from_registry(os.environ["BH_RUN_IMAGE"],
           setup_dockerfile_commands=["ENTRYPOINT []","CMD []"])
       .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({"NVIDIA_DRIVER_CAPABILITIES":"all","NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED":"1"})
       .add_local_file(Path(__file__).with_name("camera_math.cu"),"/src/camera_math.cu"))

@app.function(image=img, gpu="RTX-PRO-6000", cpu=2, memory=8192, timeout=480,
              scaledown_window=2,retries=0,volumes={"/work":vol},allow_pickle=False)
def check():
    import subprocess as sp, json, os, platform, sys
    from pathlib import Path
    result={}
    def run(key,cmd):
        p=sp.run(["bash","-lc",cmd],capture_output=True,text=True)
        result[key]={"code":p.returncode,"out":(p.stdout+p.stderr).strip()[-2600:]}
        print(key,p.returncode,result[key]["out"],flush=True)
        return p.returncode==0
    root=Path("/work/setup/hardware01")
    root.mkdir(exist_ok=True,parents=True)
    run("host","uname -m; head -3 /etc/os-release; ldd --version | head -1; python -V; which python3; which pip; which uv; df -h /tmp; grep -cw avx /proc/cpuinfo; g++ --version | head -1; ffmpeg -version|head -1")
    smi=run("device","nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader")
    run("driver","ldconfig -p | grep -E 'lib(nvidia-(glvkspirv|rtcore|gpucomp)|cuda\\.|vulkan|GLX_nvidia|nvoptix|cublas\\.)'; ls -l /usr/share/vulkan/icd.d /etc/vulkan/icd.d; which vulkaninfo")
    run("vulkan","if command -v vulkaninfo; then XDG_RUNTIME_DIR=/tmp vulkaninfo --summary; else echo 'vulkaninfo unavailable in base'; exit 2; fi")
    ok=smi and "RTX PRO 6000" in result["device"]["out"]
    if ok:
        ok=run("cuBLAS","nvcc -std=c++17 -arch=sm_120 /src/camera_math.cu -lcublas -o /tmp/cam && /tmp/cam")
    result["cuda_verified"]=ok
    result["graphics_verified"]=False
    (root/"result.json").write_text(json.dumps(result,indent=2))
    vol.commit()
    return {"name":"hardware01","assets":{"result.json":(root/"result.json").read_bytes()},"ok":ok}

@app.local_entrypoint()
def main():
    tag="hardware01"
    call=check.spawn()
    print("Call",call.object_id,flush=True)
