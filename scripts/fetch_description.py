from pathlib import Path
import hashlib
import json
import urllib.request


COMMIT = "47fa5e02fa873f27f7e812d31f31e3f4cf5e56b1"

project = Path(__file__).resolve().parents[1]
destination = project / "external" / "aubo_description"

expected = json.loads(Path(__file__).with_name("robot_description_checksums.json").read_text())
checksums = {}

for relative, digest in expected.items():
    target = destination / relative
    if target.is_file():
        data = target.read_bytes()
    else:
        url = f"https://raw.githubusercontent.com/AuboRobot/aubo_description/{COMMIT}/{relative}"
        print("Tải:", relative, flush=True)
        with urllib.request.urlopen(url, timeout=60) as response:
            data = response.read()

    if hashlib.sha256(data).hexdigest() != digest:
        raise SystemExit(f"SHA-256 không khớp: {relative}. Kiểm tra tệp và phiên bản nguồn.")
    if not target.exists():
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    checksums[relative] = digest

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