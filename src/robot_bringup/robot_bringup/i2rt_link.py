# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Sole FlowBaseClient sender. Runs in the isolated client venv, on loopback only."""

import os
import select
import signal
import socket
import sys
import time

from i2rt.flow_base.flow_base_client import FlowBaseClient
from i2rt.flow_base.flow_base_controller import BASE_DEFAULT_PORT
import numpy as np
import portal
from robot_bringup.protocol import decode, encode
from robot_bringup.watchdog import LinkSilence

ZERO = (0., 0., 0., 0.)


def _connect(session):
    # Check the launch identity before constructing the automatically resending client.
    peer = portal.Client(f'127.0.0.1:{BASE_DEFAULT_PORT}', logging=False)
    try:
        if not peer.connect(timeout=12.) or peer.simulation_session({}).result(2.) != session:
            raise RuntimeError('expected this launch’s FLOW emulator on loopback')
    finally:
        peer.close(timeout=1.)
    return FlowBaseClient(host='127.0.0.1', with_linear_rail=True,
                          max_vel_x=.63, max_vel_y=.63, max_vel_theta=1.2, max_vel_z=.10)


def _feedback(client, sock, rail_enabled):
    odom = client.get_odometry()
    if odom.get('fault') or not client._thread.is_alive():
        raise RuntimeError(odom.get('fault', 'sender_stopped'))
    velocity = odom['velocity']['body']
    position = odom['position']
    packet = encode('ODOM', *position['translation'][:2], position['rotation'],
                    *velocity['translation'][:2], velocity['rotation'])
    if rail_enabled:
        rail = client.get_linear_rail_state()
        if not rail['initialized']:
            raise RuntimeError('rail_not_initialized')
        packet += encode('RAIL', rail['position']['linear'], rail['velocity']['linear'],
                         rail['upper_limit_triggered'], rail['lower_limit_triggered'])
    sock.send(packet.encode('ascii'))


def serve(sock, client, rail_enabled):
    """Receive one command per wall tick. Never keep resending a lost bridge's command."""
    silence = LinkSilence(.15)
    target = ZERO
    while True:
        readable, _, _ = select.select([sock], [], [], .02)
        if readable:
            data = sock.recv(512)
            if not data:
                return
            kind, values = decode(data.decode('ascii'))
            if kind not in ('CMD', 'ZERO'):
                raise ValueError('unexpected bridge request')
            target = values if kind == 'CMD' else ZERO
            silence.feed(time.monotonic())
        if silence.must_zero(time.monotonic()):
            target = ZERO
        # FlowBaseClient holds its lock across an unbounded RPC. A stuck process
        # must stop resending, even if it cannot acquire that lock to send zero.
        signal.setitimer(signal.ITIMER_REAL, .5)
        client.set_target_velocity(np.array(target), frame='local')
        if readable:
            _feedback(client, sock, rail_enabled)
        signal.setitimer(signal.ITIMER_REAL, 0.)


def main():
    """Serve the private SOCK_SEQPACKET socket inherited from flow_base_bridge."""
    with socket.socket(fileno=int(sys.argv[1])) as sock:
        client = _connect(os.environ['FLOW_SIM_SESSION'])
        try:
            serve(sock, client, sys.argv[2] == 'rail')
        except (KeyboardInterrupt, BrokenPipeError, ConnectionResetError):
            pass
        except Exception as error:
            reason = 'caster_stall' if str(error) == 'caster_stall' else 'rpc_failed'
            sock.send(encode('FAULT', reason).encode('ascii'))
            raise
        finally:
            signal.setitimer(signal.ITIMER_REAL, .5)
            client.set_target_velocity(np.zeros(4), frame='local')
            time.sleep(.05)  # give the 20 ms sender a chance to flush explicit zero
            client.close()
            client.client.close(timeout=.1)
            signal.setitimer(signal.ITIMER_REAL, 0.)


if __name__ == '__main__':
    main()
