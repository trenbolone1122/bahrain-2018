"""Collect only the JSON records from the one authorized warpwake01 spawn."""

from pathlib import Path
import modal

app = modal.App("wait-bahrain-warpeject")


@app.local_entrypoint()
def main(call_id: str, timeout: int = 560):
    here = Path(__file__).resolve().parent
    if (here/"warpwake01.call").read_text().strip() != call_id:
        raise ValueError("Not the recorded wake call")
    try:
        rec = modal.FunctionCall.from_id(call_id).get(timeout=timeout)
    except TimeoutError:
        print("Running", call_id, flush=True)
        return
    if rec["name"] != "warpwake01":
        raise ValueError("Unexpected job name")
    dst = here/rec["name"]
    dst.mkdir(exist_ok=True)
    allowed = {"receipt.json", "warp.json", "contacts.json", "wake_probe.json",
               "spray.json", "spray.film.json"}
    for name, data in rec.pop("assets").items():
        if name not in allowed or len(data) > 150_000:
            raise ValueError("Unexpected returned asset")
        file = dst/name
        if file.exists():
            if file.read_bytes() != data:
                raise RuntimeError("Would replace different evidence: "+name)
        else:
            with file.open("xb") as stream:
                stream.write(data)
        print(name, len(data), flush=True)
    print("Result", rec, flush=True)
