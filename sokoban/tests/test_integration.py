import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

import pocketbot_planner
from executor import Executor, PocketbotLink
from solver import load_puzzle, solve
from vision import VisionSystem, _sample_color


class FakeSerial:
    def __init__(self):
        self.data = []

    def write(self, packet):
        self.data.append(packet)

    def flush(self):
        pass


def test_firmware_serial_packet_matches_relay_framing():
    link = PocketbotLink.__new__(PocketbotLink)
    link.cfg = {"pocketbot": {"serial_header": 0xAA, "serial_footer": 0x55, "serial_framing_bytes": 3}}
    link.robot_ids = [7, 9]
    link.serial = FakeSerial()
    link.sequence_id = 0

    packet = link.send([PocketbotLink.FORWARD, PocketbotLink.FWD_PUSH])

    assert packet == bytes([0xAA] * 3 + [0x02, 7, 1, 9, 4] + [0x55] * 3)
    assert link.serial.data == [packet]


def test_forward_into_cap_translates_to_push_command():
    commands, pushers = Executor.translate_ops(
        "110",
        {"caps": [5], "robots": [(9, pocketbot_planner.N)]},
    )

    assert commands == [PocketbotLink.FWD_PUSH, PocketbotLink.STAY]
    assert pushers == [0]


def test_color_click_rejects_white_and_samples_red_with_hue_wrap():
    white = np.full((2, 2, 3), 255, dtype=np.uint8)
    ranges, error = _sample_color(white, (0, 0))
    assert ranges is None
    assert "white/gray/black" in error

    red = np.zeros((2, 2, 3), dtype=np.uint8)
    red[:, :] = (0, 0, 255)
    ranges, error = _sample_color(red, (0, 0))
    assert error is None
    assert len(ranges) == 2
    assert ranges[0][0][0] == 0
    assert ranges[1][1][0] == 180


def test_field_coordinate_maps_to_planner_node():
    vision = VisionSystem.__new__(VisionSystem)
    vision.cfg = {"field": {"columns": 4, "rows": 5, "bounds_mm": [0, 0, 1500, 1000],
                            "node_tolerance_mm": 90}}

    assert vision.xy_to_node(500, 250) == 5


def test_solver_returns_state_for_every_token():
    result = solve(
        caps=[5],
        robots=[(9, pocketbot_planner.N)],
        goals=[1],
    )

    assert result["status"] == "solved"
    assert result["tokens"] == ["110"]
    assert len(result["states"]) == 2
    assert result["states"][0]["caps"] == [5]
    assert result["states"][1]["caps"] == [1]


def test_puzzle_file_input_produces_sequence_and_states(tmp_path):
    puzzle_path = tmp_path / "puzzle.json"
    puzzle_path.write_text(json.dumps({
        "caps": [5],
        "robots": [[9, "N"]],
        "goals": [1],
    }), encoding="utf-8")

    result = load_puzzle(str(puzzle_path))

    assert result["sequence"] == "110"
    assert len(result["states"]) == len(result["tokens"]) + 1
