"""Nonblocking command/state sockets serviced exclusively on the physics thread."""
import json
import time
import zmq
from openarm2_tinker_sdk.transport import PROTOCOL_VERSION

class RpcServer:
    def __init__(self, handler, endpoint, state_endpoint):
        self.handler = handler
        self.context = zmq.Context()
        self.commands = self.context.socket(zmq.REP)
        self.commands.setsockopt(zmq.LINGER, 0)
        self.commands.setsockopt(zmq.MAXMSGSIZE, 65536)
        self.publisher = self.context.socket(zmq.PUB)
        self.publisher.setsockopt(zmq.LINGER, 0)
        self.publisher.setsockopt(zmq.SNDHWM, 2)
        try:
            self.commands.bind(endpoint)
            self.publisher.bind(state_endpoint)
        except Exception:
            self.close()
            raise
        self.last_publish = 0.0

    def poll(self):
        # Bound work per frame so command flooding cannot starve physics.
        for _ in range(8):
            if not self.commands.poll(0, zmq.POLLIN):
                break
            request = {}
            try:
                request = json.loads(self.commands.recv())
                if not isinstance(request, dict):
                    raise ValueError("request must be an object")
                if request.get("protocol") != PROTOCOL_VERSION:
                    raise ValueError("protocol version mismatch")
                if not isinstance(request.get("request_id"), str):
                    raise ValueError("request_id is required")
                if not isinstance(request.get("args", {}), dict):
                    raise ValueError("args must be an object")
                result = self.handler.handle(request["method"], **request.get("args", {}))
                reply = {"ok": True, "result": result}
            except Exception as exc:
                reply = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
            reply.update(protocol=PROTOCOL_VERSION,
                         request_id=request.get("request_id") if isinstance(request, dict) else None)
            self.commands.send_json(reply)

    def publish(self):
        now = time.monotonic()
        if now - self.last_publish >= .02:
            snapshot = self.handler.state()
            snapshot["protocol"] = PROTOCOL_VERSION
            self.publisher.send_multipart([b"state", json.dumps(snapshot, allow_nan=False).encode()])
            self.last_publish = now

    def close(self):
        self.commands.close(linger=0)
        self.publisher.close(linger=0)
        self.context.term()
