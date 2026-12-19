#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Fetch the rolling-mill URDF and its assets into the local simulation package."""

import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile

REPO = 'repos/UWMad-LabAutomation/lab-twin'
REVISION = '2ab0d5c2b5cf89a2654a287fc14be7c97a198efb'
PREFIX = 'scenes/rolling_mill/urdf/'
DEST = Path(__file__).resolve().parents[1] / 'worlds/lab_twin'


def github(endpoint):
    """Only read the pinned revision through the authenticated GitHub CLI."""
    return subprocess.check_output(['gh', 'api', '--method', 'GET', f'{REPO}/{endpoint}'])


def blob_id(data):
    """Return Git's content identifier for a file."""
    return hashlib.sha1(f'blob {len(data)}\0'.encode() + data).hexdigest()


def main():
    """Copy only verified scene data, without extracting or executing external scripts."""
    tree = json.loads(github(f'git/trees/{REVISION}?recursive=1'))
    files = {item['path']: item['sha'] for item in tree['tree']
             if item['type'] == 'blob' and item['path'].startswith(PREFIX)}
    if tree.get('truncated') or PREFIX + 'stanat_ta315_2hi.urdf' not in files:
        raise ValueError('Incomplete lab-twin tree')
    missing = {}
    for name, digest in files.items():
        target = DEST / name.removeprefix(PREFIX)
        if not target.resolve().is_relative_to(DEST.resolve()):
            raise ValueError(f'Unexpected asset path {name}')
        if target.exists():
            if blob_id(target.read_bytes()) != digest:
                raise ValueError(f'Local asset differs from pinned source: {target}')
        else:
            missing[name] = target
    if missing:
        archive = github(f'tarball/{REVISION}')
        with tarfile.open(fileobj=io.BytesIO(archive), mode='r:gz') as tar:
            for member in tar:
                name = member.name.partition('/')[2]
                if member.isfile() and name in missing:
                    data = tar.extractfile(member).read()
                    if blob_id(data) != files[name]:
                        raise ValueError(f'Unexpected content for {name}')
                    target = missing.pop(name)
                    target.parent.mkdir(parents=True, exist_ok=True)
                    with target.open('xb') as stream:
                        stream.write(data)
    if missing:
        raise ValueError(f'Missing {len(missing)} lab assets')
    print(f'Verified {len(files)} files from {REVISION} in {DEST}')


if __name__ == '__main__':
    main()
