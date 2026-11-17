#!/usr/bin/env python3
"""Regression checks for the K210 visual-line course candidate.

These tests cover the serial frames published in the course guide and guard
the safety-critical control decisions that cannot be exercised without the
three boards. Hardware acceptance remains a separate manual test.
"""

from __future__ import annotations

import re
import struct
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
K210_SCRIPT = ROOT / "references/k210/k210-traffic-turn/linefollow_colour_k210.py"
C10B_MAIN_C = (
    ROOT
    / "firmware/experimental/k210-traffic-turn/c10b-course-k210/Core/Src/main.c"
)
C50C_BALANCE_C = (
    ROOT
    / "firmware/experimental/k210-traffic-turn/c50c-k210/BALANCE/balance_task.c"
)


def xor_bcc(payload: bytes) -> int:
    value = 0
    for byte in payload:
        value ^= byte
    return value


def read_c_source(path: Path) -> str:
    raw = path.read_bytes()
    return raw.decode("gb18030", errors="ignore")


class K210FrameTests(unittest.TestCase):
    def test_course_guide_k210_frame_matches_14_byte_protocol(self) -> None:
        payload = struct.pack(
            "<B5H2B",
            0xCC,
            320,
            240,
            158,
            224,
            8225,
            0,
            xor_bcc(
                struct.pack(
                    "<B5H B",
                    0xCC,
                    320,
                    240,
                    158,
                    224,
                    8225,
                    0,
                )
            ),
        )
        frame = payload + b"\xDD"
        expected = bytes.fromhex("CC 40 01 F0 00 9E 00 E0 00 21 20 00 02 DD")
        self.assertEqual(frame, expected)
        self.assertEqual(len(frame), 14)

    def test_course_guide_c10b_frame_matches_17_byte_protocol(self) -> None:
        fields = struct.pack(
            "<BB B H H H h B B B B B",
            0xCC,
            0xDD,
            1,
            158,
            8225,
            1548,
            2354,
            0,
            0,
            0,
            0,
            0,
        )
        frame = fields + bytes((xor_bcc(fields),))
        expected = bytes.fromhex(
            "CC DD 01 9E 00 21 20 0C 06 32 09 00 00 00 00 00 BE"
        )
        self.assertEqual(frame, expected)
        self.assertEqual(len(frame), 17)


class SourceSafetyTests(unittest.TestCase):
    def test_k210_script_clears_target_when_black_line_is_lost(self) -> None:
        source = K210_SCRIPT.read_text(encoding="utf-8")
        self.assertRegex(
            source,
            r"(?s)blobs_black\s*=\s*img\.find_blobs\(.*?if\s+blobs_black\s*:"
            r".*?else\s*:\s*\n\s*g_follow_blob\s*=\s*None",
        )

    def test_k210_color_detection_uses_first_priority_match(self) -> None:
        source = K210_SCRIPT.read_text(encoding="utf-8")
        self.assertTrue(
            re.search(
                r"for\s+color_idx,\s*threshold\s+in\s+enumerate"
                r"\(color_thresholds_three\):.*?"
                r"if\s+blobs_three:.*?"
                r"detected_color\s*=\s*color_idx\s*\+\s*1\s*\n\s*break",
                source,
                re.S,
            ),
            "color detection must use the documented red/green/blue priority",
        )

    def test_c10b_marks_k210_alive_only_after_a_valid_frame(self) -> None:
        source = read_c_source(C10B_MAIN_C)
        callback = re.search(
            r"void\s+HAL_UARTEx_RxEventCallback\(.*?\n\}", source, re.S
        )
        self.assertIsNotNone(callback)
        body = callback.group(0)
        self.assertRegex(
            body,
            r"(?s)if\s*\(frame_ready\)\s*\{.*?k210_active_flag\s*=\s*1",
        )

    def test_c50c_turns_in_place_with_metres_per_second_velocity(self) -> None:
        source = read_c_source(C50C_BALANCE_C)
        self.assertNotRegex(source, r"robot_control\.Vz\s*=\s*[+-]?300\s*;")
        self.assertRegex(source, r"robot_control\.Vz\s*=\s*[+-]?0\.3f")
        self.assertRegex(
            source,
            r"(?s)case\s+2:.*?robot_control\.Vx\s*=\s*0\.0f.*?"
            r"case\s+3:.*?robot_control\.Vx\s*=\s*0\.0f",
        )

    def test_c50c_stops_when_no_line_is_reported(self) -> None:
        source = read_c_source(C50C_BALANCE_C)
        self.assertRegex(
            source,
            r"(?s)c10b_recv\.k210_size\s*==\s*0U.*?"
            r"robot_control\.Vx\s*=\s*0\.0f.*?"
            r"robot_control\.Vz\s*=\s*0\.0f",
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
