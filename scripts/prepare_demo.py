"""Dựng tài nguyên theo vị trí hiện tại của bản clone (chạy lại sau khi di chuyển)."""
import json
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import unquote, urlparse

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "artifacts/scenes"
WORK = ROOT / ".runtime"
VALID = ROOT / "runs/validation/policy_selection"
ROBOT = "aubo_i10_sim.urdf"
META = "robot_metadata.json"
WORLD = "pick_place_world.sdf"


def read(path):
    return json.loads(path.read_text())


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".pending")
    tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2))
    tmp.replace(path)


def local_mesh(uri):
    text = unquote(urlparse(uri).path) if uri.startswith("file://") else uri
    if "meshes/" not in text:
        raise ValueError(f"Đường dẫn mesh chưa được hỗ trợ: {uri}")
    rel = Path("meshes") / text.split("meshes/", 1)[1]
    if ".." in rel.parts:
        raise ValueError(f"Mesh không hợp lệ: {uri}")
    return ROOT/"external/aubo_description"/rel


def materialize(src, dest):
    desc = ROOT / "external/aubo_description"
    source = desc / "urdf/aubo_i10.urdf"
    if not source.is_file():
        raise FileNotFoundError(f"Thiếu {source}. Chạy scripts/fetch_description.py trước.")
    dest.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(src/ROBOT)
    for mesh in tree.iter("mesh"):
        local = local_mesh(mesh.attrib["filename"])
        if not local.is_file():
            raise FileNotFoundError(local)
        mesh.set("filename", local.as_uri())
    for param in tree.findall(".//plugin/parameters"):
        if not param.text:
            raise ValueError("Trường parameters trống")
        config = ROOT / "config" / Path(param.text.strip()).name
        if not config.is_file():
            raise FileNotFoundError(config)
        param.text = str(config)
    tree.write(dest/ROBOT, encoding="utf-8", xml_declaration=True)
    meta = read(src/META)
    meta["source_urdf"] = str(source)
    write(dest/META, meta)
    shutil.copy2(src/WORLD,dest/WORLD)
    if (src/"case.json").is_file():
        shutil.copy2(src/"case.json",dest/"case.json")


def main():
    if not (ROOT/"artifacts/delivery.sha256").is_file():
        raise SystemExit("Hãy chạy trong bản bàn giao đã được tạo.")
    materialize(INPUT/"source", WORK/"source")
    write(VALID/"manifest.json", read(INPUT/"manifest.json"))
    for path in sorted(INPUT.glob("ppo_dr_*.json")):
        record = read(path)
        run = WORK/path.stem
        materialize(INPUT/path.stem,run/"assets")
        record["run_dir"] = str(run)
        write(VALID/path.name,record)
        print("SCENE_READY",record["seed"])
    print("SOURCE_READY", WORK/"source")


if __name__=="__main__":
    main()
