"""Async UDP transport for the swarm network (drone <-> drone, not MAVLink)."""

from __future__ import annotations

import asyncio
import logging
import socket
import struct
import time
from typing import Any, Callable

from .config import CommsConfig
from .messages import Message, MessageError, MsgType, decode, encode

log = logging.getLogger(__name__)

OnMessage = Callable[[Message], None]


class _Protocol(asyncio.DatagramProtocol):
    def __init__(self, owner: "SwarmComms") -> None:
        self.owner = owner

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self.owner._on_datagram(data, addr)

    def error_received(self, exc: Exception) -> None:  # e.g. ICMP port unreachable on unicast
        log.debug("UDP error: %s", exc)


class SwarmComms:
    """Send/receive swarm messages. Malformed packets and our own echoes are dropped."""

    def __init__(self, cfg: CommsConfig, sys_id: int, num_drones: int, on_message: OnMessage) -> None:
        self.cfg = cfg
        self.sys_id = sys_id
        self.num_drones = num_drones
        self.on_message = on_message
        self._transport: asyncio.DatagramTransport | None = None
        self._seq = 0
        self.rx_count = 0
        self.rx_dropped = 0

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        sock = self._make_socket()
        self._transport, _ = await loop.create_datagram_endpoint(lambda: _Protocol(self), sock=sock)
        log.info("swarm comms up (%s)", self.cfg.mode)

    def _make_socket(self) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if self.cfg.mode == "multicast":
            if hasattr(socket, "SO_REUSEPORT"):
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            sock.bind(("", self.cfg.base_port))
            mreq = struct.pack("4s4s", socket.inet_aton(self.cfg.multicast_group),
                               socket.inet_aton(self.cfg.interface_ip))
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
            if self.cfg.interface_ip != "0.0.0.0":
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                                socket.inet_aton(self.cfg.interface_ip))
        else:
            sock.bind((self.cfg.unicast_host, self.cfg.base_port + self.sys_id))
        sock.setblocking(False)
        return sock

    def _destinations(self) -> list[tuple[str, int]]:
        if self.cfg.mode == "multicast":
            return [(self.cfg.multicast_group, self.cfg.base_port)]
        return [(self.cfg.unicast_host, self.cfg.base_port + i)
                for i in range(1, self.num_drones + 1) if i != self.sys_id]

    def send(self, mtype: MsgType, payload: dict[str, Any], term: int) -> None:
        """Broadcast a message to every other swarm member (fire-and-forget)."""
        if self._transport is None:
            return
        self._seq += 1
        msg = Message(type=mtype, sender_id=self.sys_id, term=term, payload=payload,
                      timestamp=time.time(), seq=self._seq)
        data = encode(msg)
        for addr in self._destinations():
            try:
                self._transport.sendto(data, addr)
            except OSError as exc:
                log.debug("sendto %s failed: %s", addr, exc)

    def _on_datagram(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            msg = decode(data)
        except MessageError as exc:
            self.rx_dropped += 1
            log.debug("dropped malformed packet from %s: %s", addr, exc)
            return
        if msg.sender_id == self.sys_id:
            return  # our own multicast echo
        self.rx_count += 1
        try:
            self.on_message(msg)
        except Exception:  # never let a handler bug kill the transport
            log.exception("error handling %s from %d", msg.type.value, msg.sender_id)

    def close(self) -> None:
        if self._transport is not None:
            self._transport.close()
            self._transport = None
