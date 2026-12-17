#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Complete backup and restore of an FM-1 running JIANT, over USB-MIDI, from the command line.

The same archive as JIANT Studio's editor and installer (web/fm1backup.js): the device's own object list
(BACKUP_LIST 65), read in 256-byte pieces (BACKUP_GET 66), written back with BACKUP_PUT 67 (begin, data,
commit), each object checked by its CRC-32. The file is the same JSON ("felucca-backup", version 1), so a
backup made here restores from Studio and the other way round.

  fm1_backup.py backup [-o FILE] [--port NAME]      read everything into FILE (default build/backups/...)
  fm1_backup.py verify FILE                          check a file offline (format, sizes, CRCs)
  fm1_backup.py restore FILE [--yes] [--port NAME]   write FILE back to the FM-1, then read it again and compare
  fm1_backup.py compare FILE [--port NAME]           compare the FM-1's contents with FILE (read only)

The FM-1 must be connected and no other program may hold its MIDI port (Studio, a DAW). The LIST stops
playback. A restore overwrites the projects, songs, user presets and settings on the device: back up first.
Needs mido with python-rtmidi (as fm1_install.py).
"""
import argparse
import base64
import datetime
import json
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fm1_install as fi  # noqa: E402  (port discovery, MIDI link, identity)

HDR = bytes([0xF0, 0x7D, 0x46, 0x4C])
INFO, LIST, GET, PUT = 1, 65, 66, 67
CHUNK = 256
RC = {1: "invalid archive object", 2: "archive data failed validation", 3: "stop playback first",
      4: "flash write failed", 5: "start a fresh backup"}

# the object ids of a complete JIANT archive, by count (web/fm1backup.js BACKUP_IDS*)
IDS_V3 = list(range(10))
IDS = IDS_V3 + [10] + list(range(40, 64))            # 6 songs (V10.6p on): 35 objects
IDS_8 = IDS + list(range(64, 72))                    # 8 songs: 43
IDS_V2 = [i for i in IDS_V3 if i != 9]
IDS_V1 = [i for i in IDS_V2 if i != 8]
RETIRED = range(32, 35)                              # Felucca's user samples: JIANT has none


def ids_of(n):
    return next((ids for ids in (IDS_8, IDS, IDS_V3, IDS_V2, IDS_V1) if len(ids) == n), None)


class BackupError(Exception):
    pass


# ------------------------------------------------------------ wire format ---

def u32(n):
    return [(n >> (7 * i)) & (15 if i == 4 else 127) for i in range(5)]


def r32(a, off=0):
    if len(a) < off + 5 or a[off + 4] > 15:
        raise BackupError("invalid archive number")
    return a[off] | a[off + 1] << 7 | a[off + 2] << 14 | a[off + 3] << 21 | a[off + 4] << 28


def pack7(data):
    out = []
    for off in range(0, len(data), 7):
        chunk = data[off:off + 7]
        out.append(sum(((b >> 7) & 1) << i for i, b in enumerate(chunk)))
        out += [b & 127 for b in chunk]
    return out


def unpack7(a, size):
    out, i = bytearray(), 0
    while len(out) < size:
        n = min(7, size - len(out))
        if i >= len(a) or a[i] >> n:
            raise BackupError("invalid archive bytes")
        mask = a[i]
        i += 1
        for k in range(n):
            if i >= len(a) or a[i] > 127:
                raise BackupError("short archive chunk")
            out.append(a[i] | ((mask >> k) & 1) << 7)
            i += 1
    if i != len(a):
        raise BackupError("trailing archive bytes")
    return bytes(out)


def crc32(data):
    c = 0xFFFFFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ (0xEDB88320 if c & 1 else 0)
    return ~c & 0xFFFFFFFF


def check_rc(rc):
    if rc:
        raise BackupError(RC.get(rc, f"archive error {rc}"))


# ----------------------------------------------------------------- device ---

class Session:
    """requests to the editor protocol: F0 7D 46 4C cmd args F7, one reply with the same cmd"""

    def __init__(self, link):
        self.link = link

    def once(self, cmd, args, timeout, match):
        self.link.drain()
        if not self.link.send(HDR + bytes([cmd, *args, 0xF7])):
            raise BackupError("cannot send to the FM-1 (port closed?)")
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            p = self.link.read(left)
            if p is None:
                break
            if len(p) < 6 or p[:4] != HDR or p[4] != cmd:
                continue
            body = list(p[5:-1])
            if match and not match(body):
                continue                             # a late reply to an earlier try
            return body
        return None

    def request(self, cmd, args, timeout=1.2, retries=0, match=None):
        for k in range(retries + 1):
            r = self.once(cmd, args, timeout, match)
            if r is not None:
                return r
            if self.link.lost:
                raise BackupError("the FM-1 was disconnected")
            time.sleep(0.15 * (k + 1))
        raise BackupError("no answer from the FM-1 (keep it connected and stopped)")

    def version(self):
        r = self.request(INFO, [], timeout=2.0, retries=1)
        return bytes(r[:r.index(0)] if 0 in r else r).decode("ascii", "replace")


def manifest(a):
    if not a or a[0] != 1:
        raise BackupError("unsupported archive protocol")
    check_rc(a[1])
    if len(a) != 3 + a[2] * 11:
        raise BackupError("incomplete archive manifest")
    objs = [{"id": a[p], "size": r32(a, p + 1), "crc": r32(a, p + 6)} for p in (3 + i * 11 for i in range(a[2]))]
    kept = [o for o in objs if o["id"] not in RETIRED]
    ids = ids_of(len(kept))
    if not ids or [o["id"] for o in kept] != ids:
        raise BackupError("unexpected archive objects (not a JIANT FM-1?)")
    for o in kept:
        if o["size"] > 3840 or (not o["size"] and o["crc"]):
            raise BackupError("archive object too large")
    return kept


def capture(s, progress):
    objs = manifest(s.request(LIST, [], timeout=8.0, retries=1))
    total, done, out = sum(o["size"] for o in objs), 0, []
    for o in objs:
        data = bytearray()
        for off in range(0, o["size"], CHUNK):
            size = min(CHUNK, o["size"] - off)

            def match(r, off=off, oid=o["id"]):
                try:
                    return r[0] == oid and len(r) >= 7 and r32(r, 2) == off
                except BackupError:
                    return False
            a = s.request(GET, [o["id"], *u32(off), size & 127, size >> 7], timeout=2.5, retries=2, match=match)
            check_rc(a[1])
            if a[0] != o["id"] or r32(a, 2) != off or (a[7] | a[8] << 7) != size:
                raise BackupError("unexpected backup reply")
            data += unpack7(a[9:], size)
            done += size
            progress(done, total)
        if crc32(data) != o["crc"]:
            raise BackupError("the FM-1 changed during the backup: stop it and try again")
        out.append({**o, "bytes": bytes(data)})
    return out


# ------------------------------------------------------------------- file ---

def to_file(objs, firmware, identity):
    return {"format": "felucca-backup", "version": 1, "firmware": firmware, "identity": identity,
            "created": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="milliseconds"),
            "tool": "tools/fm1_backup.py",
            "objects": [{"id": o["id"], "size": o["size"], "crc": o["crc"],
                         "data": base64.b64encode(o["bytes"]).decode("ascii")} for o in objs]}


def read_file(path):
    """the archive, every byte checked (web/fm1backup.js readBackup)"""
    try:
        f = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        raise BackupError(f"{path}: {e}")
    kept = [o for o in f.get("objects", []) if isinstance(o, dict) and o.get("id") not in RETIRED] \
        if isinstance(f, dict) and isinstance(f.get("objects"), list) else None
    ids = ids_of(len(kept)) if kept is not None else None
    if not ids or f.get("format") != "felucca-backup" or f.get("version") != 1:
        raise BackupError(f"{path}: not a complete Felucca/JIANT backup")
    objs = []
    for o, want in zip(kept, ids):
        size, crc = o.get("size"), o.get("crc")
        if o.get("id") != want or not isinstance(size, int) or not 0 <= size <= 3840 or \
                not isinstance(crc, int) or not 0 <= crc <= 0xFFFFFFFF or not isinstance(o.get("data"), str):
            raise BackupError(f"{path}: invalid object {o.get('id')}")
        try:
            data = base64.b64decode(o["data"], validate=True)
        except ValueError:
            raise BackupError(f"{path}: object {want}: bad base64")
        if len(data) != size or crc32(data) != crc:
            raise BackupError(f"{path}: object {want}: checksum mismatch")
        objs.append({"id": want, "size": size, "crc": crc, "bytes": data})
    if not objs[0]["size"] or not objs[1]["size"]:
        raise BackupError(f"{path}: the current music or the settings are missing")
    return f, objs


def restore(s, objs, progress):
    total, done, refused = sum(o["size"] for o in objs), 0, []

    def put(args):
        a = s.request(PUT, args, timeout=4.0)
        check_rc(a[2])
        return a
    for o in objs[2:] + [objs[1], objs[0]]:               # the live music last
        begin = [0, o["id"], *u32(o["size"]), *u32(o["crc"])]
        if o["id"] >= 9:                                  # an older firmware refuses these at begin (rc 1)
            a = s.request(PUT, begin, timeout=4.0)
            if a[2] == 1:
                if o["size"]:
                    refused.append(o["id"])
                done += o["size"]
                progress(done, total)
                continue
            check_rc(a[2])
        else:
            put(begin)
        try:
            for off in range(0, o["size"], CHUNK):
                piece = o["bytes"][off:off + CHUNK]
                put([1, o["id"], *u32(off), *pack7(piece)])
                done += len(piece)
                progress(done, total)
            put([2, o["id"]])
        except BackupError:
            try:
                put([3, o["id"]])
            except BackupError:
                pass
            raise
    return refused


# -------------------------------------------------------------------- CLI ---

def bar(done, total):
    n = 30 * done // total if total else 30
    if sys.stdout.isatty():
        print(f"\r  [{'#' * n}{'.' * (30 - n)}] {done}/{total} B", end="", flush=True)
    elif done == total:
        print(f"  {done}/{total} B", end="", flush=True)


def connect(port):
    up = fi.Updater(fi.MidoBackend(), port)
    dev = up.find(lambda i: not i.loader)
    if not dev:
        names = up.backend.input_names()
        raise BackupError("FM-1 not found (USB data cable? Studio or a DAW holding its port?)\n"
                          f"  MIDI inputs: {', '.join(names) or 'none'}")
    if dev.id.model != "FM-1":
        dev.link.close()
        raise BackupError(f"{dev.id.text}: not an FM-1")
    s = Session(dev.link)
    try:
        ver = s.version()
    except BackupError:
        ver = dev.id.text
    print(f"FM-1: {dev.id.text}, firmware {ver} (port {dev.name})")
    return dev, s, ver


def summary(objs):
    songs = sum(1 for o in objs if o["id"] >= 40 and o["size"])
    return f"{len(objs)} objects, {sum(o['size'] for o in objs)} B, {songs} song sections with data"


def differences(a, b):
    by = {o["id"]: o for o in b}
    return [o["id"] for o in a if o["id"] not in by or by[o["id"]]["crc"] != o["crc"] or by[o["id"]]["size"] != o["size"]]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("backup", help="read everything from the FM-1 into a file")
    b.add_argument("-o", "--out", type=Path)
    for name in ("restore", "compare", "verify"):
        p = sub.add_parser(name)
        p.add_argument("file", type=Path)
    for p in (b, sub.choices["restore"], sub.choices["compare"]):
        p.add_argument("--port", help="part of the FM-1's MIDI port name")
    sub.choices["restore"].add_argument("--yes", action="store_true", help="do not ask before writing")
    a = ap.parse_args(argv)
    dev = None
    try:
        if a.cmd == "verify":
            f, objs = read_file(a.file)
            print(f"{a.file}: ok, {summary(objs)}; firmware {f.get('firmware')}, made {f.get('created')}")
            return 0
        if a.cmd == "restore":
            f, objs = read_file(a.file)                   # every byte checked before the first write
            print(f"{a.file}: ok, {summary(objs)}; firmware {f.get('firmware')}, made {f.get('created')}")
        dev, s, ver = connect(a.port)
        if a.cmd == "backup":
            print("reading (playback stops)...")
            objs = capture(s, bar)
            print()
            tag = re.sub(r"[^A-Za-z0-9._-]+", "_", ver).strip("_") or "fm1"
            out = a.out or Path("build/backups") / f"fm1-{tag}-{time.strftime('%Y%m%d-%H%M%S')}.json"
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(to_file(objs, ver, dev.id.text), indent=1), encoding="utf-8")
            read_file(out)                                # what was written reads back whole
            print(f"saved {out}: {summary(objs)}")
            return 0
        if a.cmd == "compare":
            _, want = read_file(a.file)
            print("reading the FM-1...")
            have = capture(s, bar)
            print()
            diff = differences(want, have)
            print("same as the file" if not diff else f"different objects: {diff}")
            return 0 if not diff else 1
        # restore
        if not a.yes:
            ans = input(f"Overwrite the projects, songs, presets and settings on the FM-1 ({ver}) with {a.file.name}? "
                        "[y/N] ")
            if ans.strip().lower() not in ("y", "yes", "s", "si", "sì"):
                print("cancelled, nothing written")
                return 1
        print("writing...")
        refused = restore(s, objs, bar)
        print()
        if refused:
            print(f"refused by this firmware (left as they were): objects {refused}")
        print("checking: reading the FM-1 again...")
        have = capture(s, bar)
        print()
        diff = [i for i in differences(objs, have) if i not in refused]
        if diff:
            print(f"WARNING: these objects differ after the restore: {diff}")
            return 1
        print("restored and verified: the FM-1 holds the file's contents")
        return 0
    except BackupError as e:
        print(f"\nerror: {e}", file=sys.stderr)
        return 1
    finally:
        if dev:
            dev.link.close()


if __name__ == "__main__":
    sys.exit(main())
