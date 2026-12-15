"""Downloads the public NOAA coral bleaching patches (public domain) into training/data/noaa/{train,val,test}/...
No account needed, nothing about you is sent. Safe to run again: files already there are skipped."""
import json
import os
import re
import sys
import time
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor

REPO = "NMFS-OSI/NOAA-PIFSC-ESD-CORAL-Bleaching-Dataset"
API = f"https://huggingface.co/api/datasets/{REPO}/tree/main"
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "training", "data", "noaa")
AGENT = {"User-Agent": "dataset-download/1.0"}


def fetch(url, tries=8):
    for i in range(tries):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers=AGENT), timeout=60) as r:
                return r.read(), r.headers
        except urllib.error.HTTPError as e:
            if e.code not in (429, 500, 502, 503, 504) or i == tries - 1:
                raise
            time.sleep(min(300, int(e.headers.get("Retry-After") or 0) or 15 * (i + 1)))
        except OSError:
            if i == tries - 1:
                raise
            time.sleep(3 * (i + 1))


def listing():
    url, files = API + "?recursive=true&limit=1000", []
    while url:
        body, headers = fetch(url)
        files += [e["path"] for e in json.loads(body) if e["type"] == "file"]
        nxt = re.search(r'<([^>]+)>;\s*rel="next"', headers.get("Link") or "")
        url = nxt.group(1) if nxt else None
    return files


def safe(path):
    return re.fullmatch(r"(train|val|test)/[A-Za-z0-9_]+/[A-Za-z0-9_.\-() ]+\.(jpg|jpeg|png)", path, re.I) is not None


def get(path):
    dest = os.path.join(OUT, path)
    if os.path.isfile(dest) and os.path.getsize(dest) > 0:
        return
    body, _ = fetch(f"https://huggingface.co/datasets/{REPO}/resolve/main/{urllib.parse.quote(path)}")
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    with open(dest + ".part", "wb") as f:
        f.write(body)
    os.replace(dest + ".part", dest)


def main():
    files = listing()
    images = [p for p in files if safe(p)]
    print(f"{len(images)} images listed ({len(files)} files)", flush=True)
    if not images:
        sys.exit("no images found: " + str(files[:5]))
    done, failed = 0, []
    with ThreadPoolExecutor(8) as pool:
        for path, job in [(p, pool.submit(get, p)) for p in images]:
            try:
                job.result()
                done += 1
            except Exception as e:
                failed.append((path, str(e)[:80]))
            if (done + len(failed)) % 1000 == 0:
                print(f"{done} downloaded, {len(failed)} failed", flush=True)
    print(f"finished: {done} downloaded, {len(failed)} failed", failed[:3], flush=True)


if __name__ == "__main__":
    main()
