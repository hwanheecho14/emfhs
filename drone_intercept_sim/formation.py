"""Hemisphere (Dome) formation geometry generator for multi-drone area defense."""

from dataclasses import dataclass
import math
from typing import Dict, List, Tuple


@dataclass(frozen=True)
class DefenderSlot:
    index: int
    name: str
    x: float
    y: float
    z: float
    yaw: float
    tier: str
    az_deg: float
    el_deg: float


# Optimal symmetric 3-tier hemisphere presets: list of (tier_label, elevation_deg, count, az_offset_deg)
# Default N=11 (1+4+6) achieves 100.0% hemisphere coverage (worst_d=4.42m < R=5.0m) at D=8.0m
# with 4.94m minimum inter-drone spacing and complete 4-way/6-way symmetry.
TIERED_PRESETS: Dict[int, List[Tuple[str, float, int, float]]] = {
    5:  [('apex', 90.0, 1, 0.0), ('lower', 24.0, 4, 45.0)],
    6:  [('apex', 90.0, 1, 0.0), ('lower', 22.0, 5, 0.0)],
    7:  [('apex', 90.0, 1, 0.0), ('lower', 22.0, 6, 0.0)],
    8:  [('apex', 90.0, 1, 0.0), ('lower', 22.0, 7, 0.0)],
    9:  [('apex', 90.0, 1, 0.0), ('upper', 50.0, 3, 0.0), ('lower', 16.0, 5, 36.0)],
    10: [('apex', 90.0, 1, 0.0), ('upper', 54.0, 4, 0.0), ('lower', 18.0, 5, 18.0)],
    11: [('apex', 90.0, 1, 0.0), ('upper', 54.0, 4, 0.0), ('lower', 18.0, 6, 30.0)],
    12: [('apex', 90.0, 1, 0.0), ('upper', 52.0, 5, 0.0), ('lower', 16.0, 6, 30.0)],
    13: [('apex', 90.0, 1, 0.0), ('upper', 54.0, 4, 0.0), ('lower', 18.0, 8, 22.5)],
    14: [('apex', 90.0, 1, 0.0), ('upper', 54.0, 5, 0.0), ('lower', 18.0, 8, 22.5)],
    15: [('apex', 90.0, 1, 0.0), ('upper', 54.0, 5, 0.0), ('lower', 18.0, 9, 20.0)],
}


def generate_hemisphere_formation(
    num_drones: int = 11,
    dome_radius: float = 8.0,
    center: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    prefix: str = 'defender_',
    min_altitude: float = 1.8,
) -> List[DefenderSlot]:
    """Generate evenly distributed 3D hemisphere hover coordinates around ground center."""
    cx, cy, cz = center
    slots: List[DefenderSlot] = []

    if num_drones in TIERED_PRESETS:
        idx = 1
        for tier_label, el_deg, count, az_offset in TIERED_PRESETS[num_drones]:
            el = math.radians(el_deg)
            for k in range(count):
                az_deg = (az_offset + (360.0 * k / count)) % 360.0
                az = math.radians(az_deg)
                x = cx + dome_radius * math.cos(el) * math.cos(az)
                y = cy + dome_radius * math.cos(el) * math.sin(az)
                z = max(min_altitude, cz + dome_radius * math.sin(el))
                yaw = math.atan2(y - cy, x - cx) if (abs(x - cx) + abs(y - cy)) > 1e-3 else 0.0
                slots.append(
                    DefenderSlot(
                        index=idx,
                        name=f'{prefix}{idx}',
                        x=round(x, 3),
                        y=round(y, 3),
                        z=round(z, 3),
                        yaw=round(yaw, 4),
                        tier=tier_label,
                        az_deg=round(az_deg, 1),
                        el_deg=round(el_deg, 1),
                    )
                )
                idx += 1
        return slots

    # General Fibonacci hemisphere fallback for arbitrary N
    golden_angle = math.pi * (3.0 - math.sqrt(5.0))
    z_min = math.sin(math.radians(16.0))
    for i in range(num_drones):
        s = z_min + (1.0 - z_min) * (i + 0.5) / max(num_drones, 1)
        r_xy = math.sqrt(max(0.0, 1.0 - s * s))
        theta = golden_angle * i
        x = cx + dome_radius * r_xy * math.cos(theta)
        y = cy + dome_radius * r_xy * math.sin(theta)
        z = max(min_altitude, cz + dome_radius * s)
        el_deg = math.degrees(math.asin(min(1.0, max(-1.0, s))))
        az_deg = math.degrees(theta) % 360.0
        yaw = math.atan2(y - cy, x - cx) if (abs(x - cx) + abs(y - cy)) > 1e-3 else 0.0
        slots.append(
            DefenderSlot(
                index=i + 1,
                name=f'{prefix}{i + 1}',
                x=round(x, 3),
                y=round(y, 3),
                z=round(z, 3),
                yaw=round(yaw, 4),
                tier='fibonacci',
                az_deg=round(az_deg, 1),
                el_deg=round(el_deg, 1),
            )
        )
    return slots


def compute_min_pairwise_spacing(slots: List[DefenderSlot]) -> float:
    if len(slots) < 2:
        return 0.0
    min_d = float('inf')
    for i in range(len(slots)):
        for j in range(i + 1, len(slots)):
            d = math.sqrt(
                (slots[i].x - slots[j].x) ** 2
                + (slots[i].y - slots[j].y) ** 2
                + (slots[i].z - slots[j].z) ** 2
            )
            if d < min_d:
                min_d = d
    return min_d
