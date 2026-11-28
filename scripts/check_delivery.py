"""Kiểm tĩnh theo manifest. --runtime kiểm thêm môi trường và suy luận CPU ngoại tuyến."""
from pathlib import Path
import sys
import argparse
import ast
import hashlib
import json
import xml.etree.ElementTree as ET
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from prepare_demo import INPUT, VALID, WORK, WORLD, META, ROBOT, local_mesh, read

MODES = {"ppo_dr":"ppo_dr_256_a", "ppo_nominal":"pilot_256_a"}


def check(ok, message):
    if not ok:
        raise ValueError(message)


def verify_files():
    for line in (ROOT/"artifacts/delivery.sha256").read_text().splitlines():
        digest, name = line.split("  ",1)
        path=ROOT/name
        check(hashlib.sha256(path.read_bytes()).hexdigest()==digest, f"Nội dung đã đổi: {name}")
    for folder in ("aubo_course","launch","scripts"):
        for p in (ROOT/folder).glob("*.py"):
            ast.parse(p.read_text(),filename=p.name)
    check(ET.parse(ROOT/"package.xml").findtext("name")=="aubo_student","Sai tên package")
    print("PASS • SHA-256 của file trong manifest, cú pháp Python và tên ROS package")


def verify_models():
    hashes=read(INPUT/"manifest.json")["models"]
    for name, run in MODES.items():
        path=ROOT/"runs"/run/"policy.zip"
        check(hashlib.sha256(path.read_bytes()).hexdigest()==hashes[name],f"Sai checkpoint {name}")
        with ZipFile(path) as model:
            check(model.testzip() is None and "policy.pth" in model.namelist(),f"ZIP hỏng: {name}")
    print("PASS • Hai checkpoint đúng mã SHA-256 của validation")


def verify_scene(folder, expected=None):
    world = ET.parse(folder/WORLD)
    check(abs(float(world.findtext("./world/physics/real_time_factor"))-.5)<1e-9,"Sai RTF")
    table=world.find(".//model[@name='table']")
    size=list(map(float,table.findtext("link/collision/geometry/box/size").split()))
    check(size==[.4,.7,.3],f"Sai kích thước bàn: {size}")
    robot=ET.parse(folder/ROBOT)
    meshes=robot.findall(".//mesh")
    check(bool(meshes), "URDF thiếu mesh")
    if expected is not None:
        case=read(folder/"case.json")
        check(case["domain"]==expected["domain"],"Domain của scene khác validation")
    if folder.is_relative_to(WORK):
        source=Path(read(folder/META)["source_urdf"])
        check(source.is_file() and source.is_relative_to(ROOT),"Sai đường dẫn URDF nguồn")
        for mesh in meshes:
            path=local_mesh(mesh.attrib["filename"])
            check(path.is_file() and path.as_uri()==mesh.attrib["filename"],f"Mesh ngoài clone: {path}")
        for item in robot.findall(".//plugin/parameters"):
            path=Path(item.text.strip())
            check(path.is_file() and path.is_relative_to(ROOT),"Sai đường dẫn controller YAML")


def replay(rows):
    import numpy as np
    from aubo_course.policy_node import load_policy, choose_action
    for name,run in MODES.items():
        model=load_policy(ROOT/"runs"/run/"policy.zip")
        if name=="ppo_dr":
            for row in rows:
                phases=row["phases"]
                check(bool(phases), "Thiếu observation đã ghi")
                for p in phases:
                    a=choose_action(model,p["obs_in"])
                    check(np.allclose(a,p["action"],rtol=0,atol=1e-5),
                          f"Sai action khi phát lại seed {row['seed']}, pha {p['phase']}")
    print("PASS • Nạp hai model, phát lại hành động PPO DR trên observation đã ghi")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime",action="store_true")
    args=parser.parse_args()
    verify_files()
    verify_models()
    verify_scene(INPUT/"source")
    rows=[]
    for path in sorted(INPUT.glob("ppo_dr_*.json")):
        row=read(path)
        verify_scene(INPUT/path.stem,row)
        rows.append(row)
        if args.runtime:
            prepared=read(VALID/path.name)
            dest=WORK/path.stem
            check(Path(prepared["run_dir"])==dest,"Đường dẫn run_dir chưa cập nhật")
            verify_scene(dest/"assets",row)
    check(bool(rows),"Thiếu kịch bản demo")
    print("PASS • Cấu hình bàn, RTF, dữ liệu kịch bản", [r["seed"] for r in rows])
    if args.runtime:
        verify_scene(WORK/"source")
        replay(rows)
        print("RUNTIME_CHECK_OK")
    else:
        print("STATIC_CHECK_OK")


if __name__=="__main__":
    try:
        main()
    except (OSError,ValueError,KeyError,ImportError) as exc:
        raise SystemExit(f"CHECK_FAILED: {exc}") from exc
