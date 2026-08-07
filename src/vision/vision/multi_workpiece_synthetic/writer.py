"""Independent atomic writer for single-target multi-workpiece samples."""

from dataclasses import dataclass
import json
import os
from pathlib import Path
import re

from vision.mcb_synthetic.labels import parse_yolo_obb_line

ID_RE=re.compile(r"^mwv1_[0-9]{6}$")


@dataclass(frozen=True)
class PilotSamplePayload:
    sample_id:str; split:str; seed:int; scene_group_id:str
    rgb_png:bytes; depth_npy:bytes; label_line:str; metadata:dict; preview_png:bytes


class MultiWorkpieceDatasetWriter:
    def __init__(self,root):
        self.root=Path(root).expanduser().resolve()
        for category in ("images","labels","depth","metadata"):
            for split in ("train","val","test"):(self.root/category/split).mkdir(parents=True,exist_ok=True)
        for directory in ("previews","manifests","rejected"):(self.root/directory).mkdir(parents=True,exist_ok=True)
        self.manifest_path=self.root/"manifests/samples.jsonl"
        self._atomic(self.root/"data.yaml",(
            f"path: {self.root.as_posix()}\ntrain: images/train\nval: images/val\ntest: images/test\n"
            "names:\n  0: mcb\n  1: contactor\n  2: terminal\n").encode())

    @staticmethod
    def _atomic(path,data):
        temp=path.with_name("."+path.name+".tmp")
        with temp.open("wb") as stream: stream.write(data); stream.flush(); os.fsync(stream.fileno())
        os.replace(temp,path)

    def paths_for(self,sample_id,split):
        return {"image":self.root/"images"/split/f"{sample_id}.png",
                "label":self.root/"labels"/split/f"{sample_id}.txt",
                "depth":self.root/"depth"/split/f"{sample_id}.npy",
                "metadata":self.root/"metadata"/split/f"{sample_id}.json",
                "preview":self.root/"previews"/f"{sample_id}.png"}

    def _validate(self,p):
        if not ID_RE.fullmatch(p.sample_id): raise ValueError(f"invalid sample_id: {p.sample_id}")
        if p.split not in ("train","val","test"): raise ValueError("invalid split")
        lines=[line for line in p.label_line.splitlines() if line.strip()]
        if len(lines)!=1: raise ValueError("positive sample requires exactly one label")
        class_id,_=parse_yolo_obb_line(lines[0])
        if class_id not in (0,1,2): raise ValueError("LABEL_CLASS_INVALID")
        if class_id!=p.metadata.get("class_id"): raise ValueError("LABEL_CLASS_MISMATCH")
        if p.metadata.get("sample_id")!=p.sample_id: raise ValueError("METADATA_SAMPLE_MISMATCH")
        for value in (p.rgb_png,p.depth_npy,p.preview_png):
            if not isinstance(value,bytes) or not value: raise ValueError("artifact bytes required")
        json.dumps(p.metadata,allow_nan=False)

    def write_sample(self,payload):
        self._validate(payload); paths=self.paths_for(payload.sample_id,payload.split)
        if any(path.exists() for path in paths.values()): raise FileExistsError(payload.sample_id)
        content={"image":payload.rgb_png,"label":payload.label_line.strip().encode()+b"\n",
                 "depth":payload.depth_npy,"metadata":(json.dumps(payload.metadata,sort_keys=True,indent=2)+"\n").encode(),
                 "preview":payload.preview_png}
        written=[]
        try:
            for name,path in paths.items(): self._atomic(path,content[name]); written.append(path)
            records=[] if not self.manifest_path.exists() else [json.loads(x) for x in self.manifest_path.read_text().splitlines() if x]
            if any(r["sample_id"]==payload.sample_id for r in records): raise FileExistsError(payload.sample_id)
            records.append({"sample_id":payload.sample_id,"split":payload.split,"seed":int(payload.seed),
              "scene_group_id":payload.scene_group_id,"workpiece_id":payload.metadata["workpiece_id"],
              "class_id":payload.metadata["class_id"],"files":{n:str(p.relative_to(self.root)) for n,p in paths.items()}})
            self._atomic(self.manifest_path,"".join(json.dumps(r,sort_keys=True)+"\n" for r in records).encode())
        except Exception:
            for path in written:
                if path.exists(): path.unlink()
            raise
        return paths
