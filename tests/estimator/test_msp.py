import struct
import pytest
from swarm_v4.state_layer.msp import (
    MSP_ALTITUDE,
    MSPError,
    request,
    decode_frame,
    decode_altitude,
    decode_attitude,
    decode_raw_imu,
)


def response(cmd, payload):
    core = bytes([len(payload), cmd]) + payload
    checksum = 0
    for v in core:
        checksum ^= v
    return b'$M>' + core + bytes([checksum])


def test_msp_request():
    assert request(MSP_ALTITUDE) == b'$M<\x00mm'


def test_msp_signed_altitude():
    msg = response(MSP_ALTITUDE, struct.pack('<ih', -123, -30))
    c, p = decode_frame(msg)
    assert c == MSP_ALTITUDE
    a = decode_altitude(p)
    assert a.z_m == -1.23
    assert a.vz_mps == -0.3


def test_msp_corrupt_checksum_rejected():
    broken = bytearray(response(109, struct.pack('<ih', 100, 0)))
    broken[-1] ^= 1
    with pytest.raises(MSPError):
        decode_frame(bytes(broken))


def test_msp_attitude_and_raw_imu():
    assert decode_attitude(struct.pack('<hhh', 123, -45, 90)) == (12.3, -4.5, 90.0)
    assert decode_raw_imu(struct.pack('<9h', *range(9))) == tuple(range(9))


def test_msp_client_discards_stale_reply_after_timeout():
    """Regression: a reply arriving after a timeout must not be returned for the next query."""
    import socket, threading, time, struct
    from swarm_v4.state_layer.msp import MSPClient

    srv = socket.socket()
    srv.bind(('127.0.0.1', 0))
    srv.listen(1)
    port = srv.getsockname()[1]

    def serve():
        c, _ = srv.accept()
        c.recv(64)
        time.sleep(0.15)
        c.sendall(response(MSP_ALTITUDE, struct.pack('<ih', 100, 0)))  # stale 1.00 m
        c.recv(64)
        c.sendall(response(MSP_ALTITUDE, struct.pack('<ih', 250, 0)))
        time.sleep(0.3)

    threading.Thread(target=serve, daemon=True).start()
    cl = MSPClient('127.0.0.1', port, timeout_s=0.1)
    cl.connect()
    with pytest.raises(MSPError):
        cl.query(MSP_ALTITUDE)
    time.sleep(0.2)
    payload, _ = cl.query(MSP_ALTITUDE)
    assert decode_altitude(payload).z_m == 2.5
    cl.close()
