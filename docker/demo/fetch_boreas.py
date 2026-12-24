"""Download the radar part of Boreas sequences from the public S3 bucket over HTTPS (no AWS account or aws-cli needed).

Takes the polar radar images, the calibration files and applanix/radar_poses.csv only: about 3.0 GB for the two default
sequences (boreas_sample_download.sh also takes the camera, lidar, IMU and GPS logs in applanix/). Files that are already
complete are skipped, so the script can be started again after an interruption. Standard library only.

Other sequences can be named. They need public ground truth (applanix/radar_poses.csv), so the test sequences of the
benchmark cannot be used. Sequences recorded after September 2021 have a finer range resolution and take 4.8 GB each.

    python3 docker/demo/fetch_boreas.py <data>/boreas [sequence ...]
"""
import argparse
import concurrent.futures
import http.client
import os
import re
import sys
import threading
import time
import urllib.parse

HOST = "boreas.s3.amazonaws.com"
DEFAULT_SEQUENCES = ["boreas-2020-11-26-13-58", "boreas-2020-12-01-13-26"]
ENTRY = re.compile(r"<Key>(.*?)</Key>.*?<Size>(\d+)</Size>", re.S)
TOKEN = re.compile(r"<NextContinuationToken>(.*?)</NextContinuationToken>")
local = threading.local()


def request(path, size=None, attempts=10):
    """GET with one persistent connection per thread and retries."""
    for attempt in range(attempts):
        try:
            if getattr(local, "connection", None) is None:
                local.connection = http.client.HTTPSConnection(HOST, timeout=30)
            local.connection.request("GET", path)
            response = local.connection.getresponse()
            body = response.read()
            if response.status == 200 and size in (None, len(body)):
                return body
            raise OSError(f"HTTP status {response.status}, {len(body)} bytes")
        except (OSError, http.client.HTTPException) as error:
            local.connection = None
            if attempt == attempts - 1:
                raise RuntimeError(f"{path}: {error}") from error
            time.sleep(min(2 ** attempt, 30))
    return None


def list_files(prefix):
    token = None
    while True:
        query = {"list-type": "2", "prefix": prefix}
        if token:
            query["continuation-token"] = token
        page = request("/?" + urllib.parse.urlencode(query)).decode()
        for key, size in ENTRY.findall(page):
            yield key, int(size)
        match = TOKEN.search(page)
        if match is None:
            return
        token = match.group(1)


def download(root, key, size):
    path = os.path.join(root, *key.split("/"))
    if os.path.exists(path) and os.path.getsize(path) == size:
        return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    body = request("/" + urllib.parse.quote(key), size)
    with open(path + ".part", "wb") as stream:
        stream.write(body)
    os.replace(path + ".part", path)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("root", help="folder that will hold the sequence folders")
    parser.add_argument("sequences", nargs="*", default=DEFAULT_SEQUENCES)
    parser.add_argument("--jobs", type=int, default=4, help="parallel connections")
    args = parser.parse_args()

    files = []
    for sequence in args.sequences:
        # "radar/1" keeps the images (named by their time stamp) and leaves out radar/cart and radar/mask
        for prefix in ("radar/1", "calib/", "applanix/radar_poses.csv"):
            files += [entry for entry in list_files(f"{sequence}/{prefix}") if not entry[0].endswith("/")]
    print(f"{len(files)} files, {sum(size for _, size in files) / 1e9:.2f} GB", flush=True)

    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        tasks = [pool.submit(download, args.root, key, size) for key, size in files]
        for count, task in enumerate(concurrent.futures.as_completed(tasks), 1):
            task.result()
            if count % 500 == 0:
                print(f"{count} files done", flush=True)
    print("complete")
    return 0


if __name__ == "__main__":
    sys.exit(main())
