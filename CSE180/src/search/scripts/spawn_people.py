"""Spawn the extra people into the running warehouse simulation.

The world file ships in an installed ROS package, so people are added at run time
through Gazebo's /world/warehouse/create service instead of by editing the SDF.
Positions come from people.csv, which is the exact scenario the search is tested
against: name, x, y, yaw, model.

Usage (inside the container, with the simulation running):
    python3 spawn_people.py                 # spawn everything in people.csv
    python3 spawn_people.py --list          # just print the table
    python3 spawn_people.py --remove        # remove the people this script added
"""
import argparse
import csv
import math
import pathlib
import subprocess
import sys

WORLD = '/world/warehouse'
TABLE = pathlib.Path(__file__).with_name('people.csv')

# The two Fuel models already present in warehouse.sdf; both are cached locally.
MODELS = {
    'male': 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/MaleVisitorOnPhone',
    'female': 'https://fuel.gazebosim.org/1.0/plateau/models/Casual female',
}

SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <include>
    <uri>{uri}</uri>
    <name>{name}</name>
    <pose>{x} {y} 0 0 0 {yaw}</pose>
    <static>true</static>
  </include>
</sdf>"""


def call(reqtype, req, timeout=20):
    cmd = ['gz', 'service', '-s', '%s/%s' % (WORLD, reqtype),
           '--reqtype', 'gz.msgs.' + ('Entity' if reqtype == 'remove' else 'EntityFactory'),
           '--reptype', 'gz.msgs.Boolean', '--timeout', '8000', '--req', req]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return False, 'timeout'
    ok = 'true' in (out.stdout or '').lower()
    return ok, (out.stdout or out.stderr).strip().splitlines()[-1:] or ['']


def load():
    if not TABLE.exists():
        sys.exit('missing %s' % TABLE)
    with TABLE.open() as handle:
        rows = [r for r in csv.DictReader(handle) if r.get('name')]
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--remove', action='store_true')
    args = ap.parse_args()

    rows = load()
    for r in rows:
        print('%-22s (%7.2f, %7.2f) yaw %5.2f  %s' % (r['name'], float(r['x']), float(r['y']),
                                                      float(r['yaw']), r['model']))
    if args.list:
        return

    if args.remove:
        for r in rows:
            ok, msg = call('remove', 'name: "%s"' % r['name'])
            print('%-22s removed=%s %s' % (r['name'], ok, msg))
        return

    failures = 0
    for r in rows:
        uri = MODELS.get(r['model'].strip().lower(), r['model'].strip())
        sdf = SDF.format(uri=uri, name=r['name'], x=float(r['x']), y=float(r['y']),
                         yaw=float(r['yaw']))
        # Pass a file, not the SDF text: the text-format request parser chokes on
        # the quotes inside an inline "sdf" string (verified: every create failed
        # with "Unable to create request of type[gz.msgs.EntityFactory]").
        path = '/tmp/person_%s.sdf' % r['name']
        pathlib.Path(path).write_text(sdf)
        req = 'name: "%s", sdf_filename: "%s", pose: {position: {x: %.3f, y: %.3f, z: 0.01}}' % (
            r['name'], path, float(r['x']), float(r['y']))
        ok, msg = call('create', req)
        if not ok:
            failures += 1
        print('%-22s created=%s %s' % (r['name'], ok, msg))
    print('spawned %d/%d' % (len(rows) - failures, len(rows)))
    if failures:
        sys.exit(1)


if __name__ == '__main__':
    main()
