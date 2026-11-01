#!/usr/bin/env python3
"""Extraction of metadata from DJI video (the `djmd` track) to CSV. Standard library only.

Verified on: DJI Neo 2 (dvtm_NEO2.proto) and DJI O4 Air Unit Pro (dvtm_O4P.proto), 01.11.2026.
The meaning of the fields was established by verification (see data/DJI_METADATA_FIELDS.md); there is no DJI schema.

Usage:
  python3 dji_meta_extract.py VIDEO.MP4 OUT.csv [--anonymize] [--all-quats OUT_quats.csv]

--anonymize: for the repository: latitude/longitude are replaced by an offset in meters from the first frame
(north_m, east_m), the absolute altitude is removed. The original coordinates do not end up in the file.

The fields were cross-checked against DJI's labeled telemetry (.SRT), see data/DJI_METADATA_FIELDS.md.
"""
import struct, sys, os, math, csv

# ---------- MP4 ----------
def _boxes(f, off, end):
    while off < end:
        f.seek(off); h = f.read(8)
        if len(h) < 8: return
        sz, typ = struct.unpack('>I4s', h); hdr = 8
        if sz == 1: sz = struct.unpack('>Q', f.read(8))[0]; hdr = 16
        elif sz == 0: sz = end - off
        yield off, sz, typ, hdr; off += sz

def _find(f, off, end, path):
    for o, sz, t, h in _boxes(f, off, end):
        if t == path[0]:
            if len(path) == 1: yield o, sz, h
            else: yield from _find(f, o + h, o + sz, path[1:])

def track_samples(path, codec=b'djmd'):
    """Generator of (index, bytes) samples of a track with the given codec."""
    f = open(path, 'rb'); size = os.path.getsize(path)
    moov = next(_find(f, 0, size, [b'moov']))
    for to, tsz, th in _find(f, moov[0] + moov[2], moov[0] + moov[1], [b'trak']):
        stsd = next(_find(f, to + th, to + tsz, [b'mdia', b'minf', b'stbl', b'stsd']))
        f.seek(stsd[0] + stsd[2] + 12)
        if f.read(4) != codec: continue
        stbl = next(_find(f, to + th, to + tsz, [b'mdia', b'minf', b'stbl']))
        def get(t):
            r = list(_find(f, stbl[0] + stbl[2], stbl[0] + stbl[1], [t]))
            if not r: return None
            o, sz, h = r[0]; f.seek(o + h); return f.read(sz - h)
        z = get(b'stsz'); ss, cnt = struct.unpack('>II', z[4:12])
        sizes = [ss] * cnt if ss else list(struct.unpack('>%dI' % cnt, z[12:12 + 4 * cnt]))
        c = get(b'stco')
        if c: n = struct.unpack('>I', c[4:8])[0]; offs = struct.unpack('>%dI' % n, c[8:8 + 4 * n])
        else:
            c = get(b'co64'); n = struct.unpack('>I', c[4:8])[0]; offs = struct.unpack('>%dQ' % n, c[8:8 + 8 * n])
        sc = get(b'stsc'); n = struct.unpack('>I', sc[4:8])[0]
        ent = [struct.unpack('>III', sc[8 + 12 * i:20 + 12 * i]) for i in range(n)]
        si = 0
        for ci, co in enumerate(offs):
            spc = [e[1] for e in ent if e[0] <= ci + 1][-1]; o = co
            for _ in range(spc):
                if si >= cnt: return
                f.seek(o); yield si, f.read(sizes[si]); o += sizes[si]; si += 1
        return
    raise ValueError('track %r not found' % codec)

# ---------- protobuf without a schema ----------
def _varint(b, i):
    r = s = 0
    while True:
        c = b[i]; i += 1; r |= (c & 0x7f) << s; s += 7
        if c < 0x80: return r, i

def parse(b):
    i = 0; out = []
    while i < len(b):
        key, i = _varint(b, i); fn, wt = key >> 3, key & 7
        if fn == 0: raise ValueError('field 0')
        if wt == 0: v, i = _varint(b, i); out.append((fn, 'v', v - (1 << 64) if v >= 1 << 63 else v))
        elif wt == 1: out.append((fn, 'd', struct.unpack('<d', b[i:i + 8])[0])); i += 8
        elif wt == 5: out.append((fn, 'f', struct.unpack('<f', b[i:i + 4])[0])); i += 4
        elif wt == 2:
            l, i = _varint(b, i); out.append((fn, 'b', b[i:i + l])); i += l
            if i > len(b): raise ValueError('overflow')
        else: raise ValueError('wire type %d' % wt)
    return out

def get(b, *path, default=None):
    """Value by a path of field numbers. proto3 does not write zeros: a missing field = 0 -> default."""
    try:
        for k, fn in enumerate(path):
            for f_, t, v in parse(b):
                if f_ == fn: b = v; break
            else: return default
        return b
    except Exception:
        return default

def quats(frame3):
    out = []
    blk = get(frame3, 3, 2)
    if not isinstance(blk, bytes): return out
    for fn, t, v in parse(blk):
        if fn == 3 and t == 'b':
            q = {f_: x for f_, _, x in parse(v)}
            out.append((q.get(1, 0.0), q.get(2, 0.0), q.get(3, 0.0), q.get(4, 0.0)))  # w,x,y,z (zero components omitted)
    return out

def euler_zyx(q):
    w, x, y, z = q
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw

COLS = ['t_s', 'frame', 'iso', 'shutter_den', 'wb_k', 'wb2_k', 'unk_3_2_2',
        'cam_qw', 'cam_qx', 'cam_qy', 'cam_qz', 'cam_roll_deg', 'cam_pitch_deg', 'cam_yaw_deg', 'n_quats',
        'lat', 'lon', 'alt_m', 'height_above_takeoff_m', 'gps_fix',
        'v_north_ms', 'v_east_ms', 'v_down_ms',
        'body_pitch_deg', 'body_roll_deg', 'body_yaw_deg',
        'camatt_pitch_deg', 'camatt_roll_deg', 'camatt_yaw_deg',
        'unk_3_2_12', 'unk_3_3_2_4', 'unk_3_4_9']

def _shutter(f3):
    """Exact shutter denominator: byte 0x01 + varint (cross-checked with the SRT: the SRT rounds to 1/3 stop)."""
    b = get(f3, 2, 4, 1)
    if not isinstance(b, bytes) or len(b) < 2: return None
    try: return _varint(b, 1)[0]
    except IndexError: return None

ANON_DROP = {'lat', 'lon', 'alt_m'}

def extract(video, out_csv, quats_csv=None, anonymize=False):
    cols = [c for c in COLS if not (anonymize and c in ANON_DROP)]
    if anonymize: cols[cols.index('height_above_takeoff_m'):cols.index('height_above_takeoff_m')] = ['north_m', 'east_m']
    w = csv.writer(open(out_csv, 'w', newline='')); w.writerow(cols)
    origin = None
    qw = csv.writer(open(quats_csv, 'w', newline='')) if quats_csv else None
    if qw: qw.writerow(['frame', 'k', 'qw', 'qx', 'qy', 'qz'])
    t0 = None; n = 0; has_state = False
    for idx, s in track_samples(video):
        f3 = get(s, 3)
        if not isinstance(f3, bytes): continue
        ts = get(f3, 1, 2)
        if ts is None: continue
        t0 = ts if t0 is None else t0
        Q = quats(f3); q0 = Q[0] if Q else None
        e = euler_zyx(q0) if q0 else (None, None, None)
        st = get(f3, 4, 2)  # drone state block: empty on the O4 Pro, filled on the Neo 2 (.3.5.2 = camera orientation, 0.1 degree)
        has = isinstance(st, bytes) and len(st) > 0 or isinstance(get(f3, 4, 4, 1, 2), float)
        has_state |= bool(has)
        def g(*p, scale=1.0, zero=None):
            v = get(f3, *p)
            if isinstance(v, bytes): v = None
            if v is None: v = zero
            return None if v is None else v * scale
        z = 0.0 if has else None   # for the Neo 2: a missing field = 0
        row = [round((ts - t0) / 1e6, 6), idx, g(2, 3, 1), _shutter(f3), g(2, 6, 1), g(2, 9, 1), g(2, 2, 1),
               *(q0 if q0 else (None,) * 4), *[None if x is None else round(x, 3) for x in e], len(Q),
               g(4, 4, 1, 2), g(4, 4, 1, 3), g(4, 4, 2, scale=1e-3), g(4, 5, 1, scale=1e-3), g(4, 4, 4),
               g(4, 2, 1, zero=z), g(4, 2, 2, zero=z), g(4, 2, 3, zero=z),
               g(4, 3, 1, scale=0.1, zero=z), g(4, 3, 2, scale=0.1, zero=z), g(4, 3, 3, scale=0.1, zero=z),
               g(5, 2, 1, scale=0.1, zero=z), g(5, 2, 2, scale=0.1, zero=z), g(5, 2, 3, scale=0.1, zero=z),
               g(2, 12, 1), g(3, 2, 4), g(4, 9, 1)]
        if anonymize:
            rec = dict(zip(COLS, row)); lat, lon = rec['lat'], rec['lon']
            if lat is not None and lon is not None:
                origin = origin or (lat, lon)
                rec['north_m'] = round(math.radians(lat - origin[0]) * 6371000.0, 2)
                rec['east_m'] = round(math.radians(lon - origin[1]) * 6371000.0 * math.cos(math.radians(origin[0])), 2)
            else:
                rec['north_m'] = rec['east_m'] = None
            row = [rec[c] for c in cols]
        w.writerow(row); n += 1
        if qw:
            for k, q in enumerate(Q): qw.writerow([idx, k, *q])
    return n, has_state

if __name__ == '__main__':
    if len(sys.argv) < 3: print(__doc__); sys.exit(1)
    qcsv = sys.argv[sys.argv.index('--all-quats') + 1] if '--all-quats' in sys.argv else None
    n, st = extract(sys.argv[1], sys.argv[2], qcsv, anonymize='--anonymize' in sys.argv)
    print('frames: %d, drone state (GPS/speed/angles): %s' % (n, 'yes' if st else 'no'))
