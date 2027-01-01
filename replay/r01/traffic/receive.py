"""Collect only the small JSON receipt of the previously submitted call."""
import modal

app = modal.App("wait-bahrain-traffic")


@app.local_entrypoint()
def main(call_id:str,timeout:int=600):
    import json
    from pathlib import Path
    here = Path(__file__).resolve().parent
    if (here/"traffic01.call").read_text().strip()!=call_id:
        raise ValueError("Not the submitted traffic call")
    try:
        record = modal.FunctionCall.from_id(call_id).get(timeout=timeout)
    except TimeoutError:
        print("Still running",call_id,flush=True)
        return
    raw = json.dumps(record,indent=2,allow_nan=False)+"\n"
    if len(raw)>16384 or record["name"]!="traffic01":
        raise ValueError("Unexpected receipt")
    dst = here/"traffic01.json"
    if dst.exists():
        if dst.read_text()!=raw:
            raise ValueError("Receipt conflict")
    else:
        dst.write_text(raw)
    print(raw,flush=True)
