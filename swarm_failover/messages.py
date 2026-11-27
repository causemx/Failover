"""Swarm message schema and JSON encoding.

Every packet is one UTF-8 JSON object:
    {"v": 1, "type": "HEARTBEAT", "sender_id": 2, "term": 3, "timestamp": 1700000000.1, "seq": 42,
     "payload": {...}}
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

PROTOCOL_VERSION = 1
MAX_PACKET_BYTES = 4096


class MsgType(str, Enum):
    HEARTBEAT = "HEARTBEAT"        # every node, 5 Hz
    LEADER_STATE = "LEADER_STATE"  # leader only, 5 Hz: mission progress
    ELECTION = "ELECTION"          # "I'm starting an election in term T"
    ELECTION_OK = "ELECTION_OK"    # "I outrank you, I'll take it from here"
    COORDINATOR = "COORDINATOR"    # "I'm the leader of term T"


class MessageError(ValueError):
    """Raised when a packet cannot be decoded or fails validation."""


@dataclass(frozen=True)
class Message:
    type: MsgType
    sender_id: int
    term: int
    payload: dict[str, Any] = field(default_factory=dict)
    timestamp: float = field(default_factory=time.time)
    seq: int = 0
    version: int = PROTOCOL_VERSION


def encode(msg: Message) -> bytes:
    """Serialize a message to compact JSON bytes."""
    obj = {
        "v": msg.version,
        "type": msg.type.value,
        "sender_id": msg.sender_id,
        "term": msg.term,
        "timestamp": msg.timestamp,
        "seq": msg.seq,
        "payload": msg.payload,
    }
    data = json.dumps(obj, separators=(",", ":")).encode("utf-8")
    if len(data) > MAX_PACKET_BYTES:
        raise MessageError(f"message too large ({len(data)} bytes)")
    return data


def decode(data: bytes) -> Message:
    """Parse and validate a packet. Raises MessageError on anything malformed."""
    if len(data) > MAX_PACKET_BYTES:
        raise MessageError("packet too large")
    try:
        obj = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise MessageError(f"invalid JSON: {exc}") from exc
    if not isinstance(obj, dict):
        raise MessageError("packet is not a JSON object")
    if obj.get("v") != PROTOCOL_VERSION:
        raise MessageError(f"unsupported protocol version {obj.get('v')!r}")
    try:
        mtype = MsgType(obj["type"])
    except (KeyError, ValueError) as exc:
        raise MessageError(f"unknown message type {obj.get('type')!r}") from exc

    sender = obj.get("sender_id")
    term = obj.get("term")
    seq = obj.get("seq", 0)
    ts = obj.get("timestamp", 0.0)
    payload = obj.get("payload", {})
    if not isinstance(sender, int) or isinstance(sender, bool) or not 1 <= sender <= 255:
        raise MessageError(f"invalid sender_id {sender!r}")
    if not isinstance(term, int) or isinstance(term, bool) or term < 0:
        raise MessageError(f"invalid term {term!r}")
    if not isinstance(seq, int) or isinstance(seq, bool):
        raise MessageError("invalid seq")
    if not isinstance(ts, (int, float)) or isinstance(ts, bool):
        raise MessageError("invalid timestamp")
    if not isinstance(payload, dict):
        raise MessageError("payload must be an object")
    return Message(type=mtype, sender_id=sender, term=term, payload=payload,
                   timestamp=float(ts), seq=seq)


def parse_priority(value: Any) -> tuple[int, int, int] | None:
    """Convert a JSON priority list back into a comparable tuple (None if invalid)."""
    if (isinstance(value, (list, tuple)) and len(value) == 3
            and all(isinstance(v, int) and not isinstance(v, bool) for v in value)):
        return (value[0], value[1], value[2])
    return None
