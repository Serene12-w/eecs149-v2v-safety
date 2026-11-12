"""Deterministic lockstep demo: child Vehicle A -> real UDP -> Vehicle B."""
import multiprocessing as mp
import select
import uuid
from .perception import MockRadar
from .protocol import Message, encode
from .transport import UdpReceiver, UdpSender
from .runtime import VehicleB


def sender_worker(pipe, port: int, scenario: str, session: str, delay: float):
    sender, radar, pending = UdpSender("127.0.0.1", port), MockRadar(scenario), []
    try:
        sequence = 0
        while True:
            now = pipe.recv()
            if now is None:
                break
            pending.append((now+delay, encode(Message(session, sequence, now, radar.observe(now)))))
            sequence += 1
            due = [p for t, p in pending if t <= now+1e-9]
            pending = [(t, p) for t, p in pending if t > now+1e-9]
            for payload in due:
                sender.send(payload)
            pipe.send(len(due))
    finally:
        sender.close()
        pipe.close()


def run_demo(scenario: str = "crossing", duration: float = 12.0,
             dt: float = 0.1, delay: float = 0.0) -> list[dict]:
    if duration <= 0 or dt <= 0 or delay < 0:
        raise ValueError("Invalid demo timing")
    ctx = mp.get_context("spawn")
    receiver = UdpReceiver(port=0)
    parent, child = ctx.Pipe()
    session = str(uuid.uuid4())
    process = ctx.Process(target=sender_worker, args=(child, receiver.port, scenario, session, delay))
    process.start()
    child.close()
    vehicle, history = VehicleB(session), []
    try:
        for _ in range(round(duration/dt)):
            parent.send(vehicle.robot.state.timestamp)
            if not parent.poll(10):
                raise RuntimeError("Vehicle A failed to respond")
            count = parent.recv()
            packets = []
            while len(packets) < count:
                if not select.select([receiver.socket], [], [], 2)[0]:
                    raise RuntimeError("Localhost UDP delivery timed out")
                packets.extend(receiver.drain())
            history.append(vehicle.tick(packets, dt))
        parent.send(None)
    finally:
        process.join(5)
        if process.is_alive():
            process.terminate()
            process.join()
        parent.close()
        receiver.close()
    if process.exitcode != 0:
        raise RuntimeError(f"Vehicle A exited with {process.exitcode}")
    return history
