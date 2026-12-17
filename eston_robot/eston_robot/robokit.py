"""SEER RoboKit TCP status requests for the detected SRC controller."""
import json
import socket
import struct

STATUS_PORT = 19204
HEADER = struct.Struct("!BBHLH6s")
REQUESTS = {"info": 1000, "speed": 1005, "alarms": 1050, "summary": 1100, "mode": 1003}
DEFAULT_QUERIES = ("info", "speed", "alarms", "summary")


def read_exact(connection, size):
    data = bytearray()
    while len(data) < size:
        block = connection.recv(size - len(data))
        if not block:
            raise ValueError("controller closed an incomplete response")
        data.extend(block)
    return data


def query_status(host, source=None, timeout=3., queries=DEFAULT_QUERIES):
    result = {}
    for sequence, name in enumerate(queries, start=1):
        request = REQUESTS[name]
        bind = (source, 0) if source else None
        stage = "connect"
        try:
            with socket.create_connection((host, STATUS_PORT), timeout, bind) as connection:
                stage = "receive status"
                connection.sendall(HEADER.pack(0x5A, 1, sequence, 0, request, bytes(6)))
                sync, version, reply_sequence, length, response, _ = HEADER.unpack(
                    read_exact(connection, HEADER.size)
                )
                if (sync, version, reply_sequence, response) != (0x5A, 1, sequence, request + 10000):
                    raise ValueError(f"{name}: unexpected RoboKit response header")
                if length > 1024 * 1024:
                    raise ValueError(f"{name}: oversized RoboKit response")
                body = json.loads(read_exact(connection, length))
                if not isinstance(body, dict):
                    raise ValueError(f"{name}: expected a JSON object")
                result[name] = body
        except OSError as error:
            raise OSError(f"{name} ({request}) {stage}: {error}") from error
    return result
