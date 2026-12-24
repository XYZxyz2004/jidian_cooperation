"""Offline checks for XY geometry and the J18 motion primitives."""

import math
import struct
import unittest
from dataclasses import FrozenInstanceError, replace

from basic_xy_host.protocol import (
    MAX_DATA_LEN,
    CommandBuilder,
    CommandType,
    FrameStreamParser,
    MotionPath,
    pack_frame,
    parse_ack_payload,
    parse_status_payload,
    unpack_frame,
)
from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shapes import Recognition, drawing_error, recognize

STATUS = bytes.fromhex("AA F0 0A 00 00 20 41 00 00 A0 41 00 00 7A FF")
RECTANGLE = [(17, -8), (77, 37), (47, 77), (-13, 32), (17, -8)]
SQUARE = [(30, 50), (-70, 50), (-70, 150), (30, 150), (30, 50)]
TRIANGLE = [(5, 20), (85, 5), (-15, 65), (5, 20)]


class ProtocolTests(unittest.TestCase):
    def test_legacy_examples(self):
        for frame, expected in (
            (CommandBuilder.home(), "AA 01 00 01 FF"),
            (CommandBuilder.stop(), "AA 06 00 06 FF"),
            (CommandBuilder.query_status(), "AA 07 00 07 FF"),
            (CommandBuilder.clear_error(), "AA 0B 00 0B FF"),
            (
                CommandBuilder.move_abs(10, 20, 5),
                "AA 02 0A 00 00 20 41 00 00 A0 41 05 00 8D FF",
            ),
            (
                CommandBuilder.move_rel(-5, 2.5, 10),
                "AA 03 0A 00 00 A0 C0 00 00 20 40 0A 00 03 FF",
            ),
            (
                CommandBuilder.line_interp(10, 20, 30, 40, 15),
                "AA 04 12 00 00 20 41 00 00 A0 41 00 00 F0 41 00 00 20 42 0F 00 4A FF",
            ),
            (
                CommandBuilder.arc_interp(50, 50, 10, 0, 90, False, 5),
                "AA 05 17 00 00 48 42 00 00 48 42 00 00 20 41 00 00 00 00 00 00 B4 42 00 05 00 80 FF",
            ),
        ):
            self.assertEqual(frame, bytes.fromhex(expected))
        for raw, status, error in (
            (STATUS, 0, 0),
            (bytes.fromhex("AA F0 0A 00 00 20 41 00 00 A0 41 FF 01 84 FF"), 0xFF, 1),
        ):
            info = parse_status_payload(unpack_frame(raw)[1])
            self.assertEqual(
                (info.x, info.y, info.status, info.error), (10, 20, status, error)
            )
        for raw, err in (("AA F2 02 02 00 F2 FF", 0), ("AA F2 02 02 09 FB FF", 9)):
            self.assertEqual(
                parse_ack_payload(unpack_frame(bytes.fromhex(raw))[1]), (2, err)
            )

    def test_split_frames_noise_bad_checksum_and_embedded_delimiters(self):
        path = MotionPath.arc(100, 100, 10, 0, 0, True, 10)
        task = CommandBuilder.submit_task(0xFFAA, 888, 0xAAFF, path)
        ack = pack_frame(0xF2, bytes((2, 0)))
        reject = pack_frame(0xF2, bytes((2, 9)))
        bad = ack[:-2] + b"\x00\xff"
        parser = FrameStreamParser()
        frames = []
        for value in b"\x00" + task + STATUS + bad + ack + reject:
            frames.extend(parser.feed(bytes([value])))
        self.assertEqual([f[2] for f in frames], [task, STATUS, ack, reject])
        self.assertEqual([parse_ack_payload(f[1]) for f in frames[-2:]], [(2, 0), (2, 9)])

    def test_longest_task_fits_a_single_64_byte_transfer(self):
        path = ShapePacket.from_result(recognize(RECTANGLE)).path
        frame = CommandBuilder.submit_task(1, 2, 3, path)
        self.assertEqual((MAX_DATA_LEN, len(frame)), (59, 64))
        self.assertEqual(frame[:3], bytes((0xAA, 0x11, 59)))
        self.assertEqual(frame[3:17], struct.pack("<IIIH", 1, 2, 3, 10))
        self.assertEqual(frame[17:26], struct.pack("<Bff", 2, 85, 57.5))
        self.assertEqual(frame[26:-2], b"".join(
            struct.pack("<Bff", 4, x, y)
            for x, y in ((145, 102.5), (115, 142.5), (55, 97.5), (85, 57.5))
        ))
        parser = FrameStreamParser()
        self.assertFalse(parser.feed(frame[:-1]))
        self.assertEqual(parser.feed(frame[-1:]), [(0x11, frame[3:-2], frame)])
        with self.assertRaises(ValueError):
            pack_frame(0x11, bytes(60))

    def test_outlines_use_the_same_line_or_arc_grammar(self):
        for result, kind, count, end in (
            (Recognition("circle", "", size_a_mm=50, clockwise=True), "circle", 2, (150, 100)),
            (recognize(SQUARE), "rectangle", 5, (150, 50)),
            (recognize(TRIANGLE), "triangle", 4, (80, 90)),
            (recognize(RECTANGLE), "rectangle", 5, (85, 57.5)),
        ):
            with self.subTest(result=result):
                packet = ShapePacket.from_result(result)
                self.assertEqual(packet.kind, kind)
                path = packet.path
                self.assertEqual(path.speed, 10)
                self.assertEqual(len(path.segments), count)
                self.assertEqual(path.segments[0][0], CommandType.MOVE_ABS)
                self.assertEqual(path.segments[0][1:], path.endpoint)
                for actual, expected in zip(path.endpoint, end):
                    self.assertAlmostEqual(actual, expected, delta=0.00001)
                self.assertEqual(bytes.fromhex(packet.hex_text), path.payload())
                frame = CommandBuilder.submit_task(5, 6, 7, path)
                self.assertEqual(unpack_frame(frame), (0x11, struct.pack("<III", 5, 6, 7) + path.payload()))

    def test_circle_is_identical_to_a_manual_full_arc_in_either_direction(self):
        for clockwise in (True, False):
            result = Recognition("circle", "", size_a_mm=50, clockwise=clockwise)
            self.assertEqual(result.start_angle_deg, 0)
            packet = ShapePacket.from_result(result)
            self.assertEqual((packet.a, packet.b), (5000, 0))
            self.assertEqual(packet.path, MotionPath.arc(100, 100, 50, 0, 0, clockwise, 10))
            self.assertEqual(packet.path.payload(), struct.pack(
                "<HBffBfffffB", 10, 2, 150, 100, 5, 100, 100, 50, 0, 0, clockwise,
            ))

    def test_sampled_circle_uses_pen_down_angle_and_winding_in_the_task(self):
        for degrees in (0, 90, -90, 180, -180, 34.1234, -148.76, 246.875):
            phase = math.radians(degrees)
            angles = [phase + i * math.tau / 128 for i in range(128)]
            points = [(12 + 50 * math.cos(t), -9 + 50 * math.sin(t)) for t in angles]
            points.append(points[0])
            for stroke, clockwise in ((points, False), (points[::-1], True)):
                with self.subTest(degrees=degrees, clockwise=clockwise):
                    result = recognize(stroke)
                    self.assertEqual((result.kind, result.clockwise), ("circle", clockwise))
                    self.assertLess(math.dist(result.centroid_mm, (12, -9)), 1e-9)
                    self.assertAlmostEqual(result.size_a_mm, 50, delta=1e-8)
                    angle = result.start_angle_deg
                    self.assertLessEqual(abs(angle), 180)
                    self.assertAlmostEqual(math.remainder(angle - degrees, 360), 0, delta=1e-8)
                    path = ShapePacket.from_result(result).path
                    self.assertEqual(path, MotionPath.arc(100, 100, 50, angle, angle, clockwise, 10))
                    start, arc = path.segments
                    self.assertEqual((start[0], arc[:4]), (2, (5, 100, 100, 50)))
                    self.assertEqual(arc[4], arc[5])
                    self.assertAlmostEqual(math.remainder(arc[4] - degrees, 360), 0, delta=1e-5)
                    self.assertIs(arc[6], clockwise)
                    expected = (100 + 50 * math.cos(phase), 100 + 50 * math.sin(phase))
                    self.assertLess(math.dist(start[1:], expected), 2e-5)
                    self.assertEqual(path.endpoint, start[1:])

    def test_imperfect_circle_projects_first_sample_to_the_quantized_radius(self):
        angles = [math.radians(-43.81 + 352 * i / 180) for i in range(181)]
        points = []
        for t in angles:
            radius = 63.247 + 1.3 * math.cos(3 * t)
            points.append((918 + radius * math.cos(t), -360 + radius * math.sin(t)))
        result = recognize(points)
        self.assertEqual(result.kind, "circle")
        cx, cy = result.centroid_mm
        dx, dy = points[0][0] - cx, points[0][1] - cy
        angle = math.degrees(math.atan2(dy, dx))
        self.assertAlmostEqual(result.start_angle_deg, angle, delta=1e-8)
        path = ShapePacket.from_result(result).path
        radius = round(result.size_a_mm * 100) / 100
        self.assertGreater(abs(math.hypot(dx, dy) - radius), 0.3)
        self.assertEqual(path, MotionPath.arc(100, 100, radius, angle, angle, False, 10))
        self.assertEqual(path.endpoint, path.segments[0][1:])
        self.assertAlmostEqual(math.dist(path.endpoint, (100, 100)), radius, delta=1e-5)

    def test_centering_preserves_polygon_vertex_order_and_winding_in_both_directions(self):
        for points in (TRIANGLE, RECTANGLE, SQUARE):
            for stroke in (points, points[::-1]):
                with self.subTest(points=stroke):
                    result = recognize(stroke)
                    x0, y0 = stroke[0]
                    offsets = tuple((x - x0, y - y0) for x, y in stroke[:-1])
                    self.assertIsInstance(result.vertices_mm, tuple)
                    self.assertEqual(result.vertices_mm[0], (0, 0))
                    for actual, expected in zip(result.vertices_mm, offsets, strict=True):
                        self.assertIsInstance(actual, tuple)
                        self.assertLess(math.dist(actual, expected), 1e-9)
                    area = sum(x * v - y * u for (x, y), (u, v) in zip(stroke, stroke[1:]))
                    self.assertEqual(result.clockwise, area < 0)
                    cx, cy = (sum(axis) / len(axis) for axis in zip(*stroke[:-1]))
                    self.assertLess(math.dist(result.centroid_mm, (cx, cy)), 1e-9)
                    vertices = [(100 + x - cx, 100 + y - cy) for x, y in stroke[:-1]]
                    for actual, expected in zip(result.platform_vertices_mm, vertices, strict=True):
                        self.assertLess(math.dist(actual, expected), 1e-9)
                    path = ShapePacket.from_result(result).path
                    self.assertEqual(path, MotionPath.polyline(vertices + [vertices[0]], 10))

    def test_uneven_sampling_and_pen_down_on_an_edge_do_not_shift_the_rectangle(self):
        for points in (
            [(5, 5), (6, 5), (7, 5), (15, 5), (85, 5), (85, 45), (5, 45), (5, 5)],
            [(31, 5), (43, 5), (85, 5), (85, 45), (5, 45), (5, 5), (31, 5)],
        ):
            with self.subTest(points=points):
                result = recognize(points)
                self.assertEqual(result.kind, "rectangle")
                self.assertLess(math.dist(result.centroid_mm, (45, 25)), 1e-9)
                self.assertEqual(ShapePacket.from_result(result).path, MotionPath.polyline(
                    [(60, 80), (140, 80), (140, 120), (60, 120), (60, 80)], 10,
                ))

    def test_fractional_centroid_is_preserved_until_absolute_vertices_are_encoded(self):
        # A scalene triangle's centroid differs from the bounding box midpoint.
        points = [(4, 12), (84, 12), (31, 52), (4, 12)]
        for dx, dy in ((0, 0), (1250, -470)):
            result = recognize([(x + dx, y + dy) for x, y in points])
            expected_center = (119 / 3 + dx, 76 / 3 + dy)
            self.assertLess(math.dist(result.centroid_mm, expected_center), 1e-9)
            expected = ((193 / 3, 260 / 3), (433 / 3, 260 / 3), (274 / 3, 380 / 3))
            for vertex, target in zip(result.platform_vertices_mm, expected, strict=True):
                self.assertLess(math.dist(vertex, target), 1e-9)
            path = ShapePacket.from_result(result).path
            self.assertEqual(path, MotionPath.polyline(
                [(64.33, 86.67), (144.33, 86.67), (91.33, 126.67), (64.33, 86.67)], 10,
            ))

    def test_centered_polygon_can_touch_travel_limits_without_rescaling(self):
        result = recognize([(5, 8), (205, 8), (205, 208), (5, 208), (5, 8)])
        self.assertFalse(drawing_error(result))
        self.assertEqual(ShapePacket.from_result(result).path, MotionPath.polyline(
            [(0, 0), (200, 0), (200, 200), (0, 200), (0, 0)], 10,
        ))

    def test_smoothing_does_not_push_a_narrow_rectangle_beyond_the_boundary(self):
        points = [(0, 0), (40, 0), (40, 200), (0, 200), (0, 0)]
        path = ShapePacket.from_result(recognize(points)).path
        self.assertEqual(path, MotionPath.polyline(
            [(80, 0), (120, 0), (120, 200), (80, 200), (80, 0)], 10,
        ))

    def test_translated_vertices_outside_travel_are_rejected_without_rescaling(self):
        for dx, dy in ((200.004, 50), (-200.004, 50), (50, 200.004), (50, -200.004)):
            with self.subTest(dx=dx, dy=dy):
                result = recognize([(0, 0), (dx, 0), (dx, dy), (0, dy), (0, 0)])
                self.assertEqual(result.kind, "rectangle")
                self.assertTrue(drawing_error(result))
                with self.assertRaises(ValueError):
                    ShapePacket.from_result(result)

    def test_triangle_can_overrun_travel_even_when_its_bounding_box_fits(self):
        # Its centroid is (60, 40), putting the rightmost vertex at (210, 60).
        result = recognize([(0, 0), (170, 0), (10, 120), (0, 0)])
        self.assertEqual(result.kind, "triangle")
        self.assertLess(math.dist(result.platform_vertices_mm[1], (210, 60)), 1e-9)
        self.assertTrue(drawing_error(result))
        with self.assertRaises(ValueError):
            ShapePacket.from_result(result)

    def test_invalid_or_out_of_travel_measurements_have_no_path(self):
        circle = Recognition("circle", "", size_a_mm=50, clockwise=True)
        rectangle, triangle = recognize(RECTANGLE), recognize(TRIANGLE)
        for result in (
            *(replace(circle, size_a_mm=value) for value in (0, 0.19, 100.01, math.nan, None, True, 10**500)),
            replace(rectangle, size_b_mm=math.inf),
            replace(rectangle, vertices_mm=()),
            replace(triangle, vertices_mm=()),
            replace(triangle, vertices_mm=((0, 0), (15, 20), (200.01, 0))),
            Recognition("unknown", ""), recognize([(0, 0), (100, 0)]),
        ):
            with self.subTest(result=result):
                self.assertTrue(drawing_error(result))
                with self.assertRaises(ValueError):
                    ShapePacket.from_result(result)


class MotionPathTests(unittest.TestCase):
    def test_line_and_polyline_use_absolute_endpoints_and_freeze_the_input(self):
        points = [[10, 20], [100, 105]]
        path = MotionPath.polyline(points, 100)
        points[-1][1] = 0
        self.assertEqual(path, MotionPath.line(10, 20, 100, 105, 100))
        self.assertEqual(path.segments, ((2, 10, 20), (4, 100, 105)))
        self.assertEqual(path.endpoint, (100, 105))
        self.assertEqual(path.payload(), struct.pack("<HBffBff", 100, 2, 10, 20, 4, 100, 105))
        with self.assertRaises(FrozenInstanceError):
            path.speed = 1
        with self.assertRaises(TypeError):
            path.segments[0][1] = 99

    def test_arc_includes_approach_and_uses_degrees(self):
        for cw in (True, False):
            path = MotionPath.arc(50, 60, 20, -90, 180, cw, 25)
            self.assertEqual(path.segments[0], (2, 50, 40))
            self.assertEqual(path.endpoint, (30, 60))
            self.assertEqual(path.payload(), struct.pack(
                "<HBffBfffffB", 25, 2, 50, 40, 5, 50, 60, 20, -90, 180, cw,
            ))
        for start, end in ((0, 0), (30, 30), (-180, 180), (360, 0), (0, 360)):
            path = MotionPath.arc(100, 100, 100, start, end, True, 10)
            self.assertEqual(path.endpoint, path.segments[0][1:])

    def test_arc_endpoints_on_travel_limits_are_stable_across_equivalent_angles(self):
        path = MotionPath.arc(50, 100, 100, 90, 120, False, 10)
        self.assertEqual(path.endpoint[0], 0)
        self.assertAlmostEqual(path.endpoint[1], 100 + 50 * math.sqrt(3), delta=0.00001)
        for angle in (-30, 330):
            with self.subTest(angle=angle):
                outward = MotionPath.arc(100, 50, 100, 0, angle, True, 10)
                inward = MotionPath.arc(100, 50, 100, angle, 0, False, 10)
                self.assertEqual(outward.endpoint[1], 0)
                self.assertEqual(inward.segments[0][1:], outward.endpoint)
                self.assertEqual(inward.endpoint, (200, 50))
                self.assertEqual(inward.segments[1][4], angle)

    def test_arc_rejects_real_overtravel_before_rounding_the_endpoint_to_float32(self):
        # One float32 increment at a center coordinate of 50 mm.
        offset = 2 ** -18
        with self.assertRaises(ValueError):
            MotionPath.arc(50 - offset, 100, 100, 90, 120, False, 10)
        with self.assertRaises(ValueError):
            MotionPath.arc(50 + offset, 100, 150, 3, 0, True, 10)

    def test_arc_checks_extrema_only_on_the_directed_sweep(self):
        # Both endpoints fit, but the sweep via 180 degrees leaves the stage.
        self.assertEqual(MotionPath.arc(2, 100, 20, -90, 90, False, 10).endpoint, (2, 120))
        with self.assertRaises(ValueError):
            MotionPath.arc(2, 100, 20, -90, 90, True, 10)
        # A short arc can have its center outside travel and still be drawable.
        MotionPath.arc(-5, 100, 10, -45, 45, False, 10)
        with self.assertRaises(ValueError):
            MotionPath.arc(-5, 100, 10, -45, 45, True, 10)

    def test_invalid_path_or_bad_record_count_cannot_be_submitted(self):
        arc = (5, 100, 100, 50, 0, 90, False)
        start = (4, 150, 100)
        approach = (2, 150, 100)
        for invalid in (
            (), (start,) * 6, ((4, 150.01, 100), arc), (start, arc, start, start),
            ((6, 10, 20),), ((4, 0),), ((5, 0, 0),), ((4.0, 1, 2),),
            (approach,), (start, approach), (approach, approach), (approach, start, approach),
            ((2, 149.99, 100), arc), ((2, 150, 100, 3), arc), ((2, -1, 2), start),
            ((2, 150, math.nan), start), ((3, 150, 100), start), ((2.0, 150, 100), start),
            (approach, arc, start, start),
        ):
            with self.subTest(records=invalid), self.assertRaises(ValueError):
                MotionPath(5, invalid)
        path = MotionPath(10, (start, arc, (4, 120, 130)))
        self.assertEqual(path.endpoint, (120, 130))
        with self.assertRaises(ValueError):
            MotionPath.polyline([(25, 30)], 5)
        for speed in (False, 0, 101, -1, 5.5, "10"):
            with self.assertRaises(ValueError):
                MotionPath.line(0, 0, 50, 20, speed)
        for value in (-1, 201, math.nan, math.inf, True, "1", 10**500):
            with self.assertRaises(ValueError):
                MotionPath.line(0, 0, value, 20, 1)

    def test_explicit_record_constructor_preserves_pure_interpolation(self):
        line = (4, 150, 100)
        arc = (5, 100, 100, 50, 0, 90, False)
        for records in ((line,), (arc,), (line, arc), (arc, line), (line, (4, 50, 90))):
            with self.subTest(records=records):
                path = MotionPath(11, records)
                encoded = struct.pack("<H", 11)
                for segment in records:
                    encoded += struct.pack("<Bff" if segment[0] == 4 else "<BfffffB", *segment)
                self.assertEqual(path.payload(), encoded)
                self.assertEqual(path.segments, records)
        self.assertEqual(MotionPath(11, (arc,)).endpoint, (100, 150))

    def test_arc_rejects_degenerate_angles_and_nonfinite_values(self):
        for args in (
            (100, 100, 0.05, 90, 0, True), (100, 100, 20, -360, 1, False),
            (100, 100, 10, 360.1, 90, False), (100, 100, 10, 0, 0, 2),
            (100, 100, 1, 180, 180.00000001, True), (100, 100, 10, math.nan, 10, True),
            (100, 100, math.inf, 0, 0, True), (10**500, 100, 1, 0, 0, False),
        ):
            with self.subTest(args=args), self.assertRaises(ValueError):
                MotionPath.arc(*args, 10)
