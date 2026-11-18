"""Download the six named YCB meshes from the official public dataset.

Only model OBJ/MTL/texture files are extracted, with explicit relative-path
checks. Raw files remain unchanged; annotations are stored separately.
"""
import concurrent.futures
import hashlib
import io
import json
import re
import tarfile
import urllib.parse
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "data/contact_regions"
INDEX = "https://ycb-benchmarks.s3.amazonaws.com/index.html"
OBJECTS = ["025_mug", "043_phillips_screwdriver", "048_hammer",
           "033_spatula", "031_spoon", "006_mustard_bottle"]


def get(url):
    with urllib.request.urlopen(url, timeout=90) as response:
        return response.read()


def download(item):
    name, url = item
    target = DEST / "raw" / name
    target.mkdir(parents=True, exist_ok=True)
    archive = get(url)
    files = []
    with tarfile.open(fileobj=io.BytesIO(archive), mode="r:gz") as tf:
        for member in tf.getmembers():
            if not member.isfile() or not member.name.endswith((".obj", ".mtl", ".png", ".jpg")):
                continue
            relative = Path(member.name)
            if relative.is_absolute() or ".." in relative.parts:
                raise ValueError(member.name)
            path = target / relative.name
            content = tf.extractfile(member).read()
            path.write_bytes(content)
            files.append(dict(path=str(path.relative_to(ROOT)), bytes=len(content),
                              sha256=hashlib.sha256(content).hexdigest()))
    result = dict(id=name, archive_url=url,
                  archive_sha256=hashlib.sha256(archive).hexdigest(), files=files)
    print(name, "downloaded", len(files), "files", flush=True)
    return result


def main():
    html = get(INDEX).decode()
    items = []
    for name in OBJECTS:
        row = next(row for row in re.findall(r'<tr\b[^>]*>.*?</tr>', html, re.S) if name in row)
        hrefs = re.findall(r'href=["\x27]([^"\x27]+)', row)
        url = next(x for x in hrefs if "google_16k" in x)
        url = urllib.parse.urljoin(INDEX, url).replace("http://", "https://")
        # Old links use the website hostname; use the same bucket's HTTPS API.
        url = url.replace("ycb-benchmarks.s3-website-us-east-1.amazonaws.com",
                          "ycb-benchmarks.s3.amazonaws.com")
        items.append((name, url))
    DEST.mkdir(parents=True, exist_ok=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        results = list(pool.map(download, items))
    (DEST / "sources.json").write_text(json.dumps(dict(
        dataset="Yale-CMU-Berkeley Object and Model Set", index_url=INDEX,
        license="CC BY 4.0", license_url="https://creativecommons.org/licenses/by/4.0/",
        accessed_date="2026-11-17", objects=results), indent=2) + "\n")


if __name__ == "__main__":
    main()
