import json
import socket
import time

from sokoban import config
from sokoban.link import Link


def test_pocketbot_status_and_estop_received():
    cfg = config.load()
    cfg.link["listen_port"] = 50606
    cfg.link["send_to"] = ["127.0.0.1"]
    cfg.link["send_port"] = 50605
    link = Link(cfg)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    msg = {"v": 1, "t": time.time(), "from": "pocketbot", "mode": "moving", "goal": [1, 2], "radius_mm": 80, "estop": True}
    s.sendto(json.dumps(msg).encode(), ("127.0.0.1", 50606))
    s.sendto(json.dumps(dict(msg, v=99)).encode(), ("127.0.0.1", 50606))  # wrong version is rejected
    time.sleep(0.2)
    st = link.poll()
    assert st is not None and st["estop"] is True and st["radius_mm"] == 80
    assert link.bad_count == 1
    link.close()
