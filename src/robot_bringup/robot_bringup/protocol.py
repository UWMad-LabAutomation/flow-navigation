# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Line protocol between flow_base_bridge (ROS) and i2rt_link (i2rt venv, no ROS).

Every message is one ASCII line of space-separated fields. Non-finite numbers are
never encoded and never accepted, so a bad value cannot reach the base.
"""

import math

KINDS = {'CMD': 4, 'ODOM': 6, 'RAIL': 4, 'HB': 0, 'FAULT': 1, 'ZERO': 0}


class ProtocolError(ValueError):
    """Raised for a malformed, non-finite or unknown line."""


def encode(kind, *values):
    """Return one newline-terminated line. FAULT carries a single token."""
    if kind not in KINDS or len(values) != KINDS[kind]:
        raise ProtocolError(f'bad {kind} message')
    if kind == 'FAULT':
        token = str(values[0])
        if not token or not token.isascii() or not token.isprintable() or ' ' in token:
            raise ProtocolError('fault reason must be one token')
        return f'FAULT {token}\n'
    for v in values:
        if not math.isfinite(v):
            raise ProtocolError('non-finite value')
    return ' '.join([kind] + [repr(float(v)) for v in values]) + '\n'


def decode(line):
    """Return (kind, values); FAULT returns its reason string as the only value."""
    line = line.removesuffix('\n')
    if not line.isascii() or not line.isprintable():
        raise ProtocolError('expected one ASCII line')
    parts = line.split(' ')
    if not parts or parts[0] not in KINDS or len(parts) - 1 != KINDS[parts[0]]:
        raise ProtocolError(f'bad line: {line[:40]!r}')
    kind = parts[0]
    if kind == 'FAULT':
        if not parts[1]:
            raise ProtocolError('missing fault reason')
        return kind, (parts[1],)
    try:
        values = tuple(float(p) for p in parts[1:])
    except ValueError as error:
        raise ProtocolError('not a number') from error
    if not all(math.isfinite(v) for v in values):
        raise ProtocolError('non-finite value')
    return kind, values
