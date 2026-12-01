"""Versioned JSON commands and state over ZeroMQ."""
from __future__ import annotations
import json
import threading
import time
import uuid
import zmq

PROTOCOL_VERSION = 1


class TransportError(RuntimeError):
    pass


class IsaacBackend:
    def __init__(self, endpoint="tcp://127.0.0.1:5555", state_endpoint="tcp://127.0.0.1:5556",
                 timeout=5.0):
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        self.endpoint, self.state_endpoint, self.timeout = endpoint, state_endpoint, timeout
        self.context = zmq.Context()
        self.socket = None
        self._owner = threading.get_ident()
        self._closed = False
        self._connect()
        try:
            self.info = self.call("hello")
        except Exception:
            self.close()
            raise
        if self.info["protocol"] != PROTOCOL_VERSION:
            self.close()
            raise TransportError("Simulator protocol version mismatch")

    def _connect(self):
        if self.socket is not None:
            self.socket.close(linger=0)
        self.socket = self.context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.setsockopt(zmq.SNDTIMEO, int(self.timeout * 1000))
        self.socket.connect(self.endpoint)

    def call(self, method, **args):
        if self._closed:
            raise TransportError("Backend is closed")
        if threading.get_ident() != self._owner:
            raise TransportError("Use one SDK connection per calling thread")
        request_id = str(uuid.uuid4())
        request = {"protocol": PROTOCOL_VERSION, "request_id": request_id,
                   "method": method, "args": args}
        # Reject NaN/Infinity rather than silently sending nonstandard JSON.
        payload = json.dumps(request, allow_nan=False).encode()
        try:
            self.socket.send(payload)
            if not self.socket.poll(int(self.timeout * 1000), zmq.POLLIN):
                raise zmq.Again()
            response = self.socket.recv_json()
        except zmq.Again as exc:
            self._connect()
            raise TransportError(
                f"{method} timed out; command delivery is unknown. No automatic retry was performed."
            ) from exc
        if response.get("request_id") != request_id or response.get("protocol") != PROTOCOL_VERSION:
            self._connect()
            raise TransportError("Invalid simulator reply")
        if not response.get("ok"):
            raise TransportError(response.get("error", "Simulator rejected request"))
        return response.get("result")

    def state(self):
        return self.call("state")

    def states(self, timeout=2.0):
        """Yield published snapshots; create and consume this iterator on one thread."""
        subscriber = self.context.socket(zmq.SUB)
        subscriber.setsockopt(zmq.LINGER, 0)
        subscriber.setsockopt(zmq.SUBSCRIBE, b"state")
        subscriber.setsockopt(zmq.RCVHWM, 2)
        subscriber.connect(self.state_endpoint)
        try:
            while not self._closed:
                if not subscriber.poll(int(timeout * 1000), zmq.POLLIN):
                    raise TransportError("State subscription timed out")
                topic, payload = subscriber.recv_multipart()
                data = json.loads(payload)
                if data.get("protocol") != PROTOCOL_VERSION:
                    raise TransportError("State protocol version mismatch")
                yield data
        finally:
            subscriber.close(linger=0)

    def send_position(self, side, positions):
        return self.call("send_position", side=side, positions=positions.tolist())

    def _transition(self, side, method):
        if self.call(method, side=side) is False:
            return False
        deadline = time.monotonic() + self.info.get("transition_timeout", 30.0)
        while time.monotonic() < deadline:
            state = self.state()["arms"][side]
            if state.get("transition") is None:
                return not state.get("safety_stop_reason") and state["started"] == (method == "start")
            time.sleep(.02)
        raise TransportError(f"{method} trajectory timed out; inspect state before another command")

    def start(self, side):
        return self._transition(side, "start")

    def stop(self, side):
        return self._transition(side, "stop")

    def close(self):
        if not self._closed:
            self._closed = True
            self.socket.close(linger=0)
            self.context.destroy(linger=0)


class RealBackend:
    """Adapter only: calibration, CAN and driver behaviour stay in openarm_driver."""

    def __init__(self, config, driver_factory=None):
        if config is None:
            raise ValueError(
                "Real hardware requires a calibrated driver config: "
                "Openarm2(backend='real', config=...) or OPENARM2_CONFIG."
            )
        if driver_factory is None:
            import openarm_driver
            config = openarm_driver.Config(str(config))
            driver_factory = openarm_driver.SingleArmDriver
        self.drivers = {}
        self._stop_pending = set()
        try:
            for side in ("left", "right"):
                self.drivers[side] = driver_factory(side + "_arm", config)
        except Exception:
            for driver in self.drivers.values():
                if driver.started:
                    driver.stop()
            raise
        self.info = {"protocol": PROTOCOL_VERSION, "backend": "real", "lift": False}

    def state(self):
        result = {"timestamp": time.time(), "arms": {}, "lift": None}
        for side, driver in self.drivers.items():
            state = driver.fetch_state(refresh=True)
            result["arms"][side] = {
                k: value.tolist() if hasattr(value, "tolist") else value
                for k, value in state.items()
            }
            result["arms"][side]["started"] = driver.started
            result["arms"][side]["safety_stop_reason"] = driver.safety_stop_reason
        return result

    def send_position(self, side, positions):
        return self.dispatch[side](positions) if hasattr(self, "dispatch") else self.drivers[side].send_position(positions)

    def start(self, side):
        # Upstream enables motors before its startup trajectory succeeds.
        # Its `started=False` therefore does not prove that motors are disabled.
        self._stop_pending.add(side)
        result = self.drivers[side].start()
        if result is False:
            self.stop(side)
        return result

    def stop(self, side):
        result = self.drivers[side].stop()
        self._stop_pending.discard(side)
        return result

    def close(self):
        errors = []
        for side, driver in self.drivers.items():
            if driver.started or side in self._stop_pending:
                try:
                    self.stop(side)
                except Exception as exc:
                    errors.append(exc)
        if errors:
            raise RuntimeError("Real backend shutdown failed; both arms were attempted") from errors[0]
