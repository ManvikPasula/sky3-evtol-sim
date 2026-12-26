#!/usr/bin/env python3
"""Regenerate src/sensors/wmmTables.js from a PX4-Autopilot checkout.

    python3 scripts/gen-wmm-tables.py /path/to/PX4-Autopilot

The magnetometer model uses PX4's own World Magnetic Model lookup tables so that the field the simulated sensor reports
is the field PX4's EKF2 and preflight checks expect at that latitude and longitude. Re-run this after moving to a newer
PX4 release (PX4 refreshes the tables from NOAA every few months).
"""
import os
import re
import sys


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = os.path.join(sys.argv[1], 'src/lib/world_magnetic_model/geo_magnetic_tables.hpp')
    src = open(path).read()

    def table(name):
        m = re.search(name + r'_table\[19\]\[37\]\s*\{(.*?)\n\};', src, re.S)
        rows = re.findall(r'\{([^{}]*)\}', m.group(1))
        out = [[int(v) for v in r.replace('\n', ' ').split(',') if v.strip()] for r in rows]
        assert len(out) == 19 and all(len(r) == 37 for r in out), name
        return out

    def const(n):
        return re.search(n + r'\s*=\s*([-0-9.e]+)f', src).group(1)

    header = src.split('#include')[0]
    lines = [
        '// GENERATED from PX4-Autopilot src/lib/world_magnetic_model/geo_magnetic_tables.hpp by',
        '// scripts/gen-wmm-tables.py. Do not edit by hand. The field values are NOAA World Magnetic Model output',
        "// (public domain); the table layout and scale factors are PX4's, reproduced under PX4's BSD-3-Clause licence:",
        '//',
    ] + ['// ' + l.strip(' *').rstrip() for l in header.strip().strip('/').split('\n') if l.strip(' */')] + [
        '',
        'export const WMM_SAMPLING_RES = 10;',
        'export const WMM_MIN_LAT = -90, WMM_MAX_LAT = 90, WMM_MIN_LON = -180, WMM_MAX_LON = 180;',
        f"export const WMM_DECLINATION_SCALE_TO_DEGREES = {const('WMM_DECLINATION_SCALE_TO_DEGREES')};",
        f"export const WMM_INCLINATION_SCALE_TO_DEGREES = {const('WMM_INCLINATION_SCALE_TO_DEGREES')};",
        f"export const WMM_TOTALINTENSITY_SCALE_TO_NANOTESLA = {const('WMM_TOTALINTENSITY_SCALE_TO_NANOTESLA')};",
    ]
    for name in ('declination', 'inclination', 'totalintensity'):
        lines.append(f'export const WMM_{name.upper()}_TABLE = [')
        lines += ['  [' + ','.join(map(str, r)) + '],' for r in table(name)]
        lines.append('];')
    out = os.path.join(os.path.dirname(__file__), '..', 'src', 'sensors', 'wmmTables.js')
    open(out, 'w').write('\n'.join(lines) + '\n')
    print('wrote', os.path.normpath(out))


if __name__ == '__main__':
    main()
