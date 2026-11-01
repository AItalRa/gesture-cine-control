#!/usr/bin/env python3
"""Telemetry from DJI subtitles (.SRT) to CSV. Standard library only.

Verified on the DJI Neo 2 (01.11.2026). The SRT fields are labeled by DJI itself: iso, shutter, fnum, ev, ct,
latitude, longitude, rel_alt, abs_alt, eis, pp_target / pp_current (electronic stabilization quaternions), etc.

Usage:  python3 dji_srt_extract.py CLIP.SRT OUT.csv [--anonymize]
--anonymize: latitude/longitude -> north_m/east_m from the first frame; abs_alt and the date/time of day are removed
(the time from the start of the clip remains).
"""
import re, sys, csv, math
from datetime import datetime

def parse_srt(path):
    txt = open(path, encoding='utf-8', errors='replace').read()
    out = []
    for blk in re.split(r'\n\s*\n', txt.strip()):
        m = re.search(r'FrameCnt:\s*(\d+),\s*DiffTime:\s*(\d+)ms', blk)
        if not m: continue
        d = {'frame_cnt': int(m.group(1)), 'diff_ms': int(m.group(2))}
        ts = re.search(r'\n(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)', blk)
        d['datetime'] = ts.group(1) if ts else None
        for k, v in re.findall(r'\[([a-z_ ]+?)\s*:\s*([^\]]+)\]', blk):
            k = k.strip()
            if k == 'rel_alt':
                nums = re.findall(r'[-\d.]+', v); d['rel_alt_m'] = float(nums[0])
                a = re.search(r'abs_alt:\s*([-\d.]+)', v); d['abs_alt_m'] = float(a.group(1)) if a else None
            elif k == 'shutter':
                d['shutter_den'] = float(v.split('/')[1])
            elif k == 'shift x':
                xy = re.findall(r'[-\d.]+', v); d['shift_x'], d['shift_y'] = map(float, xy[:2])
            elif ',' in v and len(re.findall(r'[-\d.]+', v)) > 1:
                for j, x in enumerate(re.findall(r'[-\d.]+', v)): d['%s_%d' % (k, j)] = float(x)
            elif re.fullmatch(r'\s*-?[\d.]+\s*', v):
                d[k] = float(v)
            else:
                d[k] = v.strip()
        out.append(d)
    return out

def main():
    if len(sys.argv) < 3: print(__doc__); sys.exit(1)
    anon = '--anonymize' in sys.argv
    rows = parse_srt(sys.argv[1])
    if not rows: sys.exit('no frames found')
    t0 = datetime.strptime(rows[0]['datetime'], '%Y-%m-%d %H:%M:%S.%f') if rows[0].get('datetime') else None
    origin = None
    for r in rows:
        if t0 and r.get('datetime'):
            r['t_s'] = round((datetime.strptime(r['datetime'], '%Y-%m-%d %H:%M:%S.%f') - t0).total_seconds(), 3)
        if anon:
            lat, lon = r.pop('latitude', None), r.pop('longitude', None)
            if lat is not None and lon is not None:
                origin = origin or (lat, lon)
                r['north_m'] = round(math.radians(lat - origin[0]) * 6371000.0, 2)
                r['east_m'] = round(math.radians(lon - origin[1]) * 6371000.0 * math.cos(math.radians(origin[0])), 2)
            r.pop('abs_alt_m', None); r.pop('datetime', None)
    cols = []
    for r in rows:
        for k in r:
            if k not in cols: cols.append(k)
    first = ['t_s', 'frame_cnt', 'diff_ms']
    cols = [c for c in first if c in cols] + [c for c in cols if c not in first]
    with open(sys.argv[2], 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols); w.writeheader(); w.writerows(rows)
    print('frames: %d, fields: %d%s' % (len(rows), len(cols), ' (anonymized)' if anon else ''))

if __name__ == '__main__':
    main()
