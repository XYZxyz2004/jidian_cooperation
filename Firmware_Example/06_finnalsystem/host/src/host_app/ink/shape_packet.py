"""Freeze a fitted contour as a single positioning and interpolation task."""

from dataclasses import dataclass, field

from basic_xy_host.protocol import MotionPath

from .shapes import STAGE_CENTER_MM, Recognition, drawing_error


@dataclass(frozen=True)
class ShapePacket:
    """The measured outline determines both the dimensions and the absolute path."""

    result: Recognition = field(compare=False, repr=False)
    path: MotionPath = field(init=False)

    def __post_init__(self):
        error = drawing_error(self.result)
        if error:
            raise ValueError(error)
        center, speed = STAGE_CENTER_MM, 10
        if self.kind == "circle":
            angle = self.result.start_angle_deg
            # Identical angles command a full revolution and return to the exact 02 target.
            path = MotionPath.arc(center, center, self.a / 100, angle, angle,
                                  self.result.clockwise, speed)
        else:
            vertices = self.result.interpolation_points_mm
            path = MotionPath.polyline((*vertices, vertices[0]), speed)
        object.__setattr__(self, "path", path)

    @classmethod
    def from_result(cls, result: Recognition):
        return cls(result)

    @property
    def kind(self):
        return self.result.kind

    @property
    def a(self):
        return round(self.result.size_a_mm * 100)

    @property
    def b(self):
        return round(self.result.size_b_mm * 100)

    @property
    def size_text(self):
        return self.result.size_text

    @property
    def route_text(self):
        if self.kind == "circle":
            _, x, y, radius, angle, *_ = self.path.segments[1]
            sx, sy = self.path.endpoint
            return (f"圆心 ({x:g}, {y:g}) mm · 半径 {radius:.2f} mm · {self.result.direction_text}整圆"
                    f"\n起止点 ({sx:.2f}, {sy:.2f}) mm · 起止角 {angle:.2f}°")
        points = " → ".join(f"({x:.2f}, {y:.2f})" for _, x, y in self.path.segments)
        return f"重心 (100, 100) mm · 顶点顺序 (mm)  {points}"

    @property
    def hex_text(self):
        return self.path.payload().hex(" ").upper()
