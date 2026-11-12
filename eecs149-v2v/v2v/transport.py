"""Replaceable byte transport. UDP itself provides no authentication."""
import socket
from typing import Protocol


class Sender(Protocol):
    def send(self, payload: bytes) -> None: ...


class UdpSender:
    def __init__(self, host: str, port: int):
        self.address = (host, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, payload: bytes) -> None:
        self.socket.sendto(payload, self.address)

    def close(self) -> None:
        self.socket.close()


class UdpReceiver:
    def __init__(self, host: str = "127.0.0.1", port: int = 5005):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind((host, port))
        self.socket.setblocking(False)

    @property
    def port(self) -> int:
        return self.socket.getsockname()[1]

    def drain(self) -> list[bytes]:
        packets = []
        for _ in range(1000):
            try:
                packets.append(self.socket.recvfrom(65535)[0])
            except BlockingIOError:
                break
        return packets

    def close(self) -> None:
        self.socket.close()
