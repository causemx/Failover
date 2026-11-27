import json

import pytest

from swarm_failover.messages import Message, MessageError, MsgType, decode, encode, parse_priority


def test_roundtrip():
    m = Message(MsgType.HEARTBEAT, sender_id=3, term=7, payload={"role": "LEADER", "lat": 47.1}, seq=9)
    d = decode(encode(m))
    assert d.type is MsgType.HEARTBEAT and d.sender_id == 3 and d.term == 7
    assert d.payload["lat"] == 47.1 and d.seq == 9


@pytest.mark.parametrize("raw", [
    b"not json",
    b"[1,2,3]",
    json.dumps({"v": 99, "type": "HEARTBEAT", "sender_id": 1, "term": 0}).encode(),
    json.dumps({"v": 1, "type": "BOGUS", "sender_id": 1, "term": 0}).encode(),
    json.dumps({"v": 1, "type": "HEARTBEAT", "sender_id": 0, "term": 0}).encode(),
    json.dumps({"v": 1, "type": "HEARTBEAT", "sender_id": 1, "term": -1}).encode(),
    json.dumps({"v": 1, "type": "HEARTBEAT", "sender_id": True, "term": 0}).encode(),
    json.dumps({"v": 1, "type": "HEARTBEAT", "sender_id": 1, "term": 0, "payload": []}).encode(),
    b"\xff\xfe",
    b"x" * 5000,
])
def test_malformed_rejected(raw):
    with pytest.raises(MessageError):
        decode(raw)


def test_parse_priority():
    assert parse_priority([1, 3, -2]) == (1, 3, -2)
    assert parse_priority([1, 3]) is None
    assert parse_priority("x") is None
    assert parse_priority([1, True, 2]) is None
