"""Collect named artifacts from a detached job; no volume permissions needed on the client."""
from pathlib import Path
import modal
app=modal.App("wait-bahrain-rtx")
@app.local_entrypoint()
def main(call_id:str,timeout:int=480):
    import os,re
    try: record=modal.FunctionCall.from_id(call_id).get(timeout=timeout)
    except TimeoutError:
        print("Running",call_id,flush=True)
        return
    assert re.fullmatch("[a-zA-Z0-9_-]+",record["name"])
    base=Path(os.environ.get("BH_RETURNS",str(Path(__file__).resolve().parent/"records")))
    loc=base/record["name"]
    loc.mkdir(parents=True,exist_ok=True)
    for name,content in record.pop("assets",{}).items():
        assert Path(name).name==name and name not in ("",".","..")
        dest=loc/name
        if dest.exists():
            if dest.read_bytes()!=content:raise ValueError("would overwrite "+name)
        else:dest.write_bytes(content)
        print("Received",dest.name,len(content),flush=True)
    print("Result",str(record)[:2000],flush=True)
