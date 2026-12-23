# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Loopback-only FLOW RPC emulator, driven by ROS /clock or a wall-clock fixture."""

import argparse
from functools import lru_cache
import math
import os
from pathlib import Path
import signal
import socket
import struct
import threading
import time

import numpy as np
import portal
from robot_simulation.swerve import load_profile, Swerve, ZERO


def _pack(value):
    return b''.join(portal.pack(value))


EMPTY_REQUEST = _pack(({},))
ACK = _pack(None)


@lru_cache(maxsize=1)
def _rail_payload(position, velocity, top, bottom, homing):
    # During driving the rail usually stays still. Motor calibration is unknown.
    return _pack({
        'position': {'motor': None, 'linear': None if homing else position},
        'velocity': {'motor': None, 'linear': None if homing else velocity},
        'upper_limit_triggered': top, 'lower_limit_triggered': bottom,
        'initialized': not homing, 'brake_on': velocity == 0.,
        'meters_per_rad': None, 'eff': None})


class Server:
    """Serialize RPC snapshots and control ticks without holding a lock during delays."""

    def __init__(self, model, session):
        """Expose only the RPCs used by FlowBaseClient plus a simulation identity check."""
        self.model = model
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.faults = model.config['faults']
        # Block between requests on the single-sender simulation connection
        # and use the real client's Portal payload codec.
        self.listener = socket.create_server(('127.0.0.1', model.config['port']))
        self.listener.settimeout(.25)
        names = ('set_target_velocity', 'get_odometry', 'get_wheel_states',
                 'get_linear_rail_state', 'reset_odometry')
        self.methods = {name: getattr(self, '_' + name) for name in names}
        self.methods['simulation_session'] = lambda _: _pack(session)
        # Portal returns memoryviews for NumPy leaves. Keep the fixed schema
        # and fill its three vectors in place for each 50 Hz odometry reply.
        self.vectors = np.zeros((3, 4))

        def vector(row):
            return {'translation': row[:3], 'rotation': row[3:].reshape(())}

        odom = {'position': vector(self.vectors[0]), 'velocity': {
            'body': vector(self.vectors[1]), 'world': vector(self.vectors[2])}}
        if model.casters.stall >= 0:
            odom['fault'] = 'caster_stall'
        self.odom_buffers = portal.pack(odom)
        self.worker = threading.Thread(target=self._serve, daemon=True)
        self.worker.start()

    def _serve(self):
        try:
            while not self.stop.is_set():
                try:
                    peer, _ = self.listener.accept()
                except TimeoutError:
                    continue
                except OSError:
                    if self.stop.is_set():
                        return
                    raise
                with peer:
                    peer.settimeout(1.)
                    try:
                        self._session(peer)
                    except (OSError, ValueError, struct.error):
                        continue
        finally:
            self.stop.set()

    def _session(self, peer):
        # Portal frames have a uint64 length, request id and method-name length.
        # Keep TCP fragments between reads, including multiple requests in one read.
        buf = peer.makefile('rb')
        with buf:
            if buf.read(16) != b'portal_handshake':
                return
            while not self.stop.is_set():
                size, = struct.unpack('<Q', buf.read(8))
                if not 16 <= size <= 65536:
                    return
                data = memoryview(buf.read(size))
                if len(data) != size:
                    return
                request, length = struct.unpack_from('<QQ', data)
                name = bytes(data[16:16 + length]).decode('ascii')
                if name != 'simulation_session':
                    if self.faults['link_drop']:
                        continue
                    if self.faults['delay'] and self.stop.wait(self.faults['delay']):
                        return
                try:
                    method = self.methods[name]
                    params = data[16 + length:]
                    args = ({},) if params == EMPTY_REQUEST else portal.unpack(params)
                    with self.lock:
                        payload = method(*args)
                    status = 0
                except (AssertionError, IndexError, KeyError, NotImplementedError, TypeError,
                        ValueError, struct.error):
                    payload, status = b'invalid FLOW request', 4
                peer.sendall(struct.pack('<QQQ', 16 + len(payload), request, status) + payload)

    def close(self):
        """Wake the worker and release the loopback listener."""
        self.stop.set()
        self.listener.close()
        self.worker.join(timeout=1.)

    def _set_target_velocity(self, request):
        self.model.command(request['target_velocity'], request['frame'])
        return ACK

    def _reset_odometry(self, _):
        self.model.pose = self.model.body = self.model.world = ZERO
        return ACK

    def _get_odometry(self, _):
        m = self.model
        self.vectors[0] = m.pose[0], m.pose[1], m.rail.position, m.pose[2]
        self.vectors[1] = m.body[0], m.body[1], m.rail.velocity, m.body[2]
        self.vectors[2] = m.world[0], m.world[1], m.rail.velocity, m.world[2]
        return b''.join(self.odom_buffers)

    def _get_wheel_states(self, _):
        c = self.model.casters
        return _pack({name: {'pos': np.array(getattr(c, name)),
                             'vel': np.array(getattr(c, name + '_rate')), 'eff': np.zeros(4)}
                      for name in ('steer', 'drive')})

    def _get_linear_rail_state(self, _):
        rail = self.model.rail
        return _rail_payload(rail.position, rail.velocity, rail.position >= rail.stroke,
                             rail.position <= 0., rail.homing)


def main():
    """Select a private clock channel or a standalone wall-clock test fixture."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--profile', default='shipped_launch',
                        choices=['shipped_launch', 'class_defaults'])
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--wall', action='store_true')
    source.add_argument('--clock-fd', type=int)
    parser.add_argument('--home-clear-fixture', action='store_true')
    parser.add_argument('--stroke', type=float)
    parser.add_argument('--offset', type=float, default=0.)
    parser.add_argument('--noise', type=float)
    parser.add_argument('--scale-error', type=float)
    parser.add_argument('--delay', type=float)
    parser.add_argument('--caster-stall', type=int, choices=range(-1, 4))
    parser.add_argument('--link-drop', action='store_true', default=None)
    parser.add_argument('--server-exit', type=float)
    args = parser.parse_args()
    if args.config is None:
        from ament_index_python.packages import get_package_share_directory
        args.config = Path(get_package_share_directory('robot_simulation'))/'config/swerve.yaml'
    config = load_profile(args.config, args.profile)
    if args.stroke is not None:
        config['stroke'] = args.stroke
    faults = config['faults']
    for key in faults:
        value = getattr(args, key)
        if value is not None:
            faults[key] = value
        negative = key not in ('scale_error', 'caster_stall') and faults[key] < 0
        if not math.isfinite(faults[key]) or negative:
            parser.error(f'invalid {key}')
    model = Swerve(config, args.offset)
    if args.home_clear_fixture:
        if not args.wall:
            parser.error('homing is only available for an empty wall-clock fixture')
        model.rail.home(clear=True)
    server = Server(model, os.environ.get('FLOW_SIM_SESSION', 'fixture'))
    print(f"FLOW simulation RPC 127.0.0.1:{config['port']} {args.profile}", flush=True)
    if faults['server_exit']:
        timer = threading.Timer(faults['server_exit'], server.stop.set)
        timer.daemon = True
        timer.start()
    try:
        if args.wall:
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, lambda *_: server.stop.set())
            while not server.stop.is_set():
                with server.lock:
                    model.advance(time.monotonic_ns())
                server.stop.wait((model.step_ns - model.remainder) * 1e-9)
        else:
            from robot_simulation.swerve_io import run_clock
            run_clock(server, args.offset, args.clock_fd)
    except (KeyboardInterrupt, ConnectionResetError, BrokenPipeError):
        pass
    finally:
        server.close()


if __name__ == '__main__':
    main()
