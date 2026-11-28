from pathlib import Path
import hashlib
import json
import urllib.request


COMMIT = "47fa5e02fa873f27f7e812d31f31e3f4cf5e56b1"

project = Path(__file__).resolve().parents[1]
destination = project / "external" / "aubo_description"

files = ["urdf/aubo_i10.urdf"]

for i in range(7):
    files.append(f"meshes/aubo_i10/visual/link{i}.DAE")
    files.append(f"meshes/aubo_i10/collision/link{i}.STL")

checksums = {}

for relative in files:
    url = (
        "https://raw.githubusercontent.com/"
        f"AuboRobot/aubo_description/{COMMIT}/{relative}"
    )

    print("Dang kiem tra:", relative)

    with urllib.request.urlopen(url, timeout=60) as response:
        data = response.read()

    target = destination / relative

    if target.exists():
        if target.read_bytes() != data:
            raise RuntimeError(
                f"File hien co khac phien ban: {target}\n"
                "Da dung de giu file cu. "
                "Can doi chieu nguon URDF ngay 7."
            )
    else:
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)

    checksums[relative] = hashlib.sha256(data).hexdigest()

metadata = {
    "repository": "https://github.com/AuboRobot/aubo_description",
    "commit": COMMIT,
    "sha256": checksums,
}

(destination / "MODEL_SOURCE.json").write_text(
    json.dumps(metadata, indent=2),
    encoding="utf-8",
)

print("PASS: du URDF va 14 mesh.")