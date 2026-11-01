#!/usr/bin/env python3
"""Privacy check for CI and local runs.

Fails (exit code 1) if the added/changed files include:
  * DJI video and telemetry: *.mp4, *.mov, *.srt, *.lrf;
  * full telemetry CSVs by name: *_meta.csv, *_srt.csv, *_attitude.csv
    (only *_anon.csv produced with --anonymize go into the repo);
  * images in betaflight-dumps/ (photos and scans of documents); docs/*.jpg are allowed;
  * any CSV whose header contains coordinates, absolute altitude or date/time
    (lat, lon, latitude, longitude, alt_m, abs_alt, abs_alt_m, datetime, date, time).

Usage:
    python3 scripts/check_privacy.py --base origin/main   # changes against a branch
    python3 scripts/check_privacy.py --all                 # all tracked files
    python3 scripts/check_privacy.py file1 file2 ...       # specific files
"""