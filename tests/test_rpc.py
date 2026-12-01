import queue
import threading
import time
import zmq
from openarm2_tinker_sdk.transport import IsaacBackend
from openamr_isaac_sim.rpc import RpcServer

def test_actual_rpc_rejects_bad_protocol_recovers_and_publishes():
    ready = queue.Queue()
    stop = threading.Event()
    class Handler:
        def handle(self, method, **args):
            if method == "hello": return {"protocol": 1, "model_id": "test"}
            if method == "state": return self.state()
            raise ValueError("unknown method")
        def state(self): return {"timestamp": time.time(), "arms": {}, "lift": None}
    def run():
        server = RpcServer(Handler(), "tcp://127.0.0.1:*", "tcp://127.0.0.1:*")
        ready.put((server.commands.getsockopt_string(zmq.LAST_ENDPOINT),
                   server.publisher.getsockopt_string(zmq.LAST_ENDPOINT)))
        try:
            while not stop.is_set():
                server.poll()
                server.publish()
                time.sleep(.001)
        finally:
            server.close()
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    endpoint, published = ready.get(timeout=2)
    context = zmq.Context()
    socket = context.socket(zmq.REQ)
    socket.setsockopt(zmq.LINGER, 0)
    socket.connect(endpoint)
    backend = None
    try:
        socket.send_json({"protocol": 999, "request_id": "bad", "method": "hello"})
        assert socket.poll(1000)
        reply = socket.recv_json()
        assert not reply["ok"] and "protocol" in reply["error"]
        backend = IsaacBackend(endpoint, published, timeout=1)
        assert backend.info["model_id"] == "test"
        assert backend.state()["lift"] is None
        states = backend.states(timeout=1)
        assert next(states)["protocol"] == 1
        states.close()
    finally:
        if backend: backend.close()
        socket.close()
        context.term()
        stop.set()
        thread.join(timeout=2)
    assert not thread.is_alive()
