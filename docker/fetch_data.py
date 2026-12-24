#!/usr/bin/env python3
"""Fetch NCLT 2012-01-08 (Table I of the paper) in the layout the KISS-ICP `nclt` loader reads.

usage: python3 docker/fetch_data.py <data>        (standard library only, can be resumed)

The LiDAR archive (18.3 GB .tar.gz) holds velodyne_hits.bin, the raw packets, followed by the
velodyne_sync/ scans. Only the scans are used, so this script downloads the last 7.5 GB and starts
decompressing in the middle of the stream:

* it searches for the first bit where a deflate block starts;
* the 32 KB of history that such a block may refer to are unknown, so the data is decoded twice,
  with a history of 0x00 and one of 0xFF. A byte is right when both agree. The script uses only what
  follows the last byte that differs, which is about 3 kB before the first scan;
* it checks every tar header checksum, the end marker and the size in the gzip trailer.

The scans are complete and unchanged. Result: <data>/2012-01-08/velodyne_sync/*.bin and
<data>/ground_truth/groundtruth_2012-01-08.csv
"""
import http.client
import os
import sys
import time
import zlib

HOST = "s3.us-east-2.amazonaws.com"
BUCKET = "/nclt.perl.engin.umich.edu/"
SEQ = "2012-01-08"
ARCHIVE = BUCKET + "velodyne_data/" + SEQ + "_vel.tar.gz"
ARCHIVE_SIZE = 18303340411
TRUTH = BUCKET + "ground_truth/groundtruth_" + SEQ + ".csv"
TRUTH_SIZE = 115860468
START = 10_800_000_000  # inside velodyne_hits.bin, less than 100 MB before the first scan
HITS_SIZE = 17507213472  # velodyne_hits.bin, from its tar header
WINDOW = 32768
CHUNK = 1 << 20


def download(url, first, size, path):
    """Append bytes first..size-1 of the url to path until it is complete."""
    total = size - first
    failures = 0
    last = 0.0
    while True:
        have = os.path.getsize(path) if os.path.exists(path) else 0
        if have == total:
            return
        if have > total:
            sys.exit(f"{path} is larger than expected, delete it and start again")
        try:
            conn = http.client.HTTPSConnection(HOST, timeout=60)
            conn.request("GET", url, headers={"Range": f"bytes={first + have}-{size - 1}"})
            resp = conn.getresponse()
            if resp.status != 206 or not resp.getheader("Content-Range", "").endswith(f"/{size}"):
                raise OSError(f"unexpected answer: HTTP {resp.status}")
            with open(path, "ab") as out:
                while data := resp.read(CHUNK):
                    out.write(data)
                    have += len(data)
                    if time.time() - last > 30:
                        last = time.time()
                        print(f"  {os.path.basename(path)}: {have / total:6.1%}", flush=True)
            failures = 0
        except (OSError, http.client.HTTPException) as err:
            failures += 1
            if failures > 20:
                sys.exit(f"download failed: {err}")
            print(f"  retry after: {err}", flush=True)
            time.sleep(min(60, 5 * failures))


def shifted(data, shift):
    """Drop the first `shift` bits; the last byte of the result is incomplete."""
    return (int.from_bytes(data, "little") >> shift).to_bytes(len(data), "little")


def find_block(path):
    """Position (byte, bit) of the first deflate block with dynamic codes."""
    probe = 100_000
    with open(path, "rb") as f:
        head = f.read(4 * probe)
    views = [shifted(head, s) for s in range(8)]
    for byte in range(3 * probe):
        for bit in range(8):
            if views[bit][byte] & 7 != 4:
                continue
            decoder = zlib.decompressobj(-15, zdict=bytes(WINDOW))
            try:
                if len(decoder.decompress(views[bit][byte : byte + probe])) > 60_000:
                    return byte, bit
            except zlib.error:
                continue
    sys.exit("no deflate block found")


def decoded(path):
    """Decompressed bytes, from the point where they no longer depend on the unknown history."""
    byte, bit = find_block(path)
    low = zlib.decompressobj(-15, zdict=bytes(WINDOW))
    high = zlib.decompressobj(-15, zdict=b"\xff" * WINDOW)
    skipped = 0
    same = False
    with open(path, "rb") as f:
        f.seek(byte)
        carry = f.read(1)
        while data := f.read(CHUNK):
            data = carry + data
            carry = data[-1:]
            bits = shifted(data, bit)[:-1]
            out = low.decompress(bits)
            if same:
                yield out
            else:
                twin = high.decompress(bits)
                same = len(out) >= WINDOW and out[-WINDOW:] == twin[-WINDOW:]
                if same:
                    pairs = zip(reversed(out), reversed(twin))
                    start = len(out) - next(
                        (i for i, (a, b) in enumerate(pairs) if a != b), len(out)
                    )
                    print(f"  history resolved after {(skipped + start) / 1e6:.1f} MB", flush=True)
                    yield out[start:]
                skipped += len(out)
        yield low.decompress(shifted(carry, bit)) + low.flush()
    if not low.eof:
        sys.exit("the compressed stream has no end")


def header_ok(block):
    if block[257:262] != b"ustar":
        return False
    text = block[148:156].strip(b"\0 ")
    return text.isdigit() and int(text, 8) == sum(block[:148]) + 8 * 32 + sum(block[156:])


def extract(path, target):
    """Write the scans; return their number."""
    stream = decoded(path)
    buf = b""
    marker = (SEQ + "/velodyne_sync/").encode()
    while True:  # find the first tar header after velodyne_hits.bin
        data = next(stream, None)
        if data is None:
            sys.exit("no scan found")
        buf = buf[-1024:] + data
        at = buf.find(marker)
        if 0 <= at and len(buf) >= at + 512 and header_ok(buf[at : at + 512]):
            buf = buf[at:]
            break
    count = 0
    size_in_tar = 0
    pos = 0

    def need(n):
        nonlocal buf, pos
        while len(buf) - pos < n:
            data = next(stream, None)
            if data is None:
                sys.exit("the archive ends too early")
            buf = buf[pos:] + data
            pos = 0

    while True:
        need(512)
        block = buf[pos : pos + 512]
        pos += 512
        size_in_tar += 512
        if block == bytes(512):
            break
        if not header_ok(block):
            sys.exit(f"damaged tar header after {count} scans")
        name = block[:100].rstrip(b"\0").decode()
        size = int(block[124:135], 8)
        padded = (size + 511) // 512 * 512
        need(padded)
        if block[156:157] == b"0":
            base = os.path.basename(name)
            if os.path.dirname(name) != SEQ + "/velodyne_sync" or not base[:-4].isdigit():
                sys.exit(f"unexpected file in the archive: {name}")
            with open(os.path.join(target, base), "wb") as out:
                out.write(buf[pos : pos + size])
            count += 1
        pos += padded
        size_in_tar += padded
    rest = len(buf) - pos + sum(len(data) for data in stream)
    # velodyne_hits.bin is the first entry of the archive: its header, then its data
    before = 512 + (HITS_SIZE + 511) // 512 * 512
    with open(path, "rb") as f:
        f.seek(-4, os.SEEK_END)
        expected = int.from_bytes(f.read(4), "little")
    found = (before + size_in_tar + rest) % 2**32
    print(f"  uncompressed size modulo 2^32: {found}, gzip trailer: {expected}")
    if found != expected:
        sys.exit("the size does not match the gzip trailer")
    return count


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    root = os.path.abspath(sys.argv[1])
    scans = os.path.join(root, SEQ, "velodyne_sync")
    truth = os.path.join(root, "ground_truth")
    done = os.path.join(root, "complete.txt")
    if os.path.exists(done):
        print("the data is already complete")
        return
    os.makedirs(scans, exist_ok=True)
    os.makedirs(truth, exist_ok=True)
    print("downloading 7.6 GB")
    download(TRUTH, 0, TRUTH_SIZE, os.path.join(truth, f"groundtruth_{SEQ}.csv"))
    tail = os.path.join(root, "tail.bin")
    download(ARCHIVE, START, ARCHIVE_SIZE, tail)
    print("unpacking")
    count = extract(tail, scans)
    with open(done, "w", encoding="utf-8") as f:
        f.write(f"{count} scans\n")
    os.remove(tail)
    print(f"{count} complete scans in {scans}")


if __name__ == "__main__":
    main()
