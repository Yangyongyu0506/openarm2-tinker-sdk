import json
import threading
import time
import pytest
import zmq
from openarm2_tinker_sdk.transport import IsaacBackend, TransportError


def launch_server(handler):
    ready = threading.Event()
    stop = threading.Event()
    address = []

    def serve():
        ctx = zmq.Context()
        socket = ctx.socket(zmq.REP)
        port = socket.bind_to_random_port("tcp://127.0.0.1")
        address.append(f"tcp://127.0.0.1:{port}")
        ready.set()
        while not stop.is_set():
            if not socket.poll(20):
                continue
            request = socket.recv_json()
            result = handler(request)
            if result is not None:
                socket.send_json(result)
            else:
                while not stop.wait(0.02):
                    pass
                break
        socket.close(0)
        ctx.term()

    thread = threading.Thread(target=serve)
    thread.start()
    assert ready.wait(2)
    return address[0], stop, thread


def reply(request, result=None, **extra):
    return dict(protocol=1, request_id=request["request_id"], ok=True, result=result, **extra)


def test_real_zmq_roundtrip_and_server_rejection():
    methods = []
    def handler(request):
        methods.append(request["method"])
        if request["method"] == "hello":
            return reply(request, {"protocol": 1, "model_id": "fixture"})
        if request["method"] == "bad":
            return dict(protocol=1, request_id=request["request_id"], ok=False, error="bad command")
        return reply(request, {"arms": {}})
    endpoint, stop, thread = launch_server(handler)
    try:
        backend = IsaacBackend(endpoint=endpoint, timeout=1)
        assert backend.state() == {"arms": {}}
        with pytest.raises(TransportError, match="bad command"):
            backend.call("bad")
        assert backend.state() == {"arms": {}}
        backend.close()
        assert methods == ["hello", "state", "bad", "state"]
    finally:
        stop.set()
        thread.join(2)
        assert not thread.is_alive()


def test_command_timeout_is_not_retried():
    commands = []
    def handler(request):
        if request["method"] == "hello":
            return reply(request, {"protocol": 1})
        commands.append(request)
        return None
    endpoint, stop, thread = launch_server(handler)
    try:
        backend = IsaacBackend(endpoint=endpoint, timeout=0.1)
        with pytest.raises(TransportError, match="delivery is unknown"):
            backend.call("send_position", side="left", positions=[0]*8)
        time.sleep(0.15)
        assert len(commands) == 1
        backend.close()
    finally:
        stop.set()
        thread.join(2)


def test_nonfinite_command_is_rejected_before_send():
    requests = []
    def handler(request):
        requests.append(request)
        return reply(request, {"protocol": 1})
    endpoint, stop, thread = launch_server(handler)
    try:
        backend = IsaacBackend(endpoint=endpoint, timeout=1)
        with pytest.raises(ValueError):
            backend.call("send_position", positions=[float("nan")])
        assert len(requests) == 1
        backend.close()
    finally:
        stop.set()
        thread.join(2)
