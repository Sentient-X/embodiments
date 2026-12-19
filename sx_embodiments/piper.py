"""A closed-boot Piper encoder requires the endpoints of its recording."""

import math
from dataclasses import dataclass

from .errors import EmbodimentError


class PiperEncoderRangeError(EmbodimentError):
    """A received angle cannot produce a calibrated Piper aperture."""


@dataclass(frozen=True, slots=True)
class PiperUmiEncoderCalibration:
    """Closed-boot, magnitude-linear separation of the two fingertips."""

    maximum_radians: float
    reference_radians: float
    reference_aperture_m: float

    def __post_init__(self) -> None:
        for value in (self.maximum_radians, self.reference_radians, self.reference_aperture_m):
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise PiperEncoderRangeError(
                    "encoder and aperture endpoints must be positive finite"
                )

    @property
    def maximum_aperture_m(self) -> float:
        """Width at the acceptance limit, not the calibration reference width."""
        return self.aperture_m(self.maximum_radians)

    def aperture_m(self, signed_radians: float) -> float:
        """Convert magnitude without wrapping, clipping, or changing the input."""
        if not math.isfinite(signed_radians):
            raise PiperEncoderRangeError("encoder angle must be finite")
        magnitude = abs(signed_radians)
        if magnitude > self.maximum_radians:
            raise PiperEncoderRangeError(
                f"encoder magnitude {magnitude} rad exceeds acceptance limit "
                f"{self.maximum_radians} rad; retain the sample but refuse metric delivery"
            )
        return (magnitude / self.reference_radians) * self.reference_aperture_m

    def validate_aperture_m(self, width: float) -> None:
        """Accept finite delivered widths, allowing protobuf float rounding at the limit."""
        if (
            not math.isfinite(width)
            or width < 0
            or (
                width > self.maximum_aperture_m
                and not math.isclose(width, self.maximum_aperture_m, rel_tol=1e-6, abs_tol=1e-9)
            )
        ):
            raise PiperEncoderRangeError("delivered aperture is outside the calibrated range")
