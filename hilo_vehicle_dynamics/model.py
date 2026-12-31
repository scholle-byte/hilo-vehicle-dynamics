"""Public numerical contract. All internal values use SI and radians unless named."""
from dataclasses import dataclass
from math import radians
import numpy as np


@dataclass(frozen=True)
class Vehicle:
    name: str
    width: float
    length: float
    wheelbase: float
    track: float
    radius: float
    mu: float
    accel: float
    brake: float
    vmax: float
    roll_gain: float
    pitch_gain: float
    steer_limit: float
    steer_rate: float
    axles: tuple[tuple[float,float,float],tuple[float,float,float]] | None = None  # front/rear track, radius, width


# Generic art-direction profiles. These are assumptions, not measured vehicle data.
PROFILES = {
    'GT': Vehicle('GT', 1.98, 4.72, 2.73, 1.65, .34, 1.48, 7.5, 14., 78.,
                  radians(1.35), radians(1.1), radians(27), radians(75)),
    'SPORT': Vehicle('Sport', 1.87, 4.51, 2.67, 1.59, .335, 1.02, 5., 9.5, 67.,
                     radians(2.6), radians(2.0), radians(32), radians(58)),
    'SUV': Vehicle('SUV', 1.95, 4.86, 2.91, 1.64, .375, .82, 3.2, 7.7, 52.,
                   radians(4.5), radians(3.1), radians(34), radians(45)),
}


@dataclass(frozen=True)
class Suspension:
    mass: float
    cg: float
    spring: float
    damping: float
    downforce: float


@dataclass(frozen=True)
class Curb:
    side: int  # +1 left, -1 right
    start: float  # fraction along road
    end: float
    width: float  # from outer boundary inward, m
    height: float  # m


@dataclass(frozen=True)
class Road:
    xyz: np.ndarray
    left: np.ndarray
    right: np.ndarray
    bank: np.ndarray
    closed: bool
    curbs: tuple[Curb, ...] = ()


@dataclass(frozen=True)
class Settings:
    mode: str = 'RACE'
    profile: str = 'GT'
    speed_kmh: float = 180.
    margin: float = .35
    pace: float = .92
    start_kmh: float | None = None
    end_kmh: float | None = None
    grip: float = 1.0
    tires: bool = False
    mark_at: float | None = None
    mark_offset: float = 0.
    mark_tolerance: float = .25
    align_mark: bool = False  # Sample on the camera mark’s frame grid
    local_speed: bool = False
    suspension: Suspension | None = None


@dataclass(frozen=True)
class Plan:
    xyz: np.ndarray
    offset: np.ndarray
    speed: np.ndarray
    curvature: np.ndarray
    clearance: np.ndarray
    utilization: np.ndarray
    label: str
    candidates: dict[str, float]
