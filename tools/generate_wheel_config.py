"""Generate compile-time tire OUTSIDE diameter from the main machine profile.

The existing profile stores radius in metres. This build tool performs the
radius-to-diameter conversion once; it is never imported by vehicle runtime.
"""
import argparse
from decimal import Decimal
import hashlib
import json
from pathlib import Path


def geometry(profile):
    data = json.loads(Path(profile).read_text(), parse_float=Decimal)
    radius = data['vehicle_geometry']['wheel_radius_m']
    if isinstance(radius, bool) or not isinstance(radius, (int, Decimal)):
        raise ValueError('wheel_radius_m must be a finite number in metres')
    radius = Decimal(radius)
    if not radius.is_finite() or not Decimal('.1') <= radius <= Decimal('1'):
        raise ValueError('wheel_radius_m outside supported .1..1m range')
    diameter_um = radius * 2 * 1000000
    if diameter_um != diameter_um.to_integral_value():
        raise ValueError('diameter must be representable in whole micrometres')
    return dict(outer_diameter_um=int(diameter_um), pulses_per_revolution=160)


def generate(profile, output):
    values = geometry(profile)
    encoded = json.dumps(values, sort_keys=True).encode()
    digest = hashlib.sha256(encoded).hexdigest()
    metres = Decimal(values['outer_diameter_um']) / 1000000
    text = ('/* Generated from vehicle_geometry.wheel_radius_m at BUILD time.\n'
            ' * No boot-time file access, host writes, or runtime calibration. */\n'
            '#ifndef GENERATED_WHEEL_PROFILE_H\n#define GENERATED_WHEEL_PROFILE_H\n'
            f'#define VEHICLE_WHEEL_OUTER_DIAMETER_M {metres:.6f}F\n'
            f'#define WHEEL_PROFILE_GEOMETRY_SHA256 "{digest}"\n#endif\n')
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    if not output.exists() or output.read_text() != text:
        temporary = output.with_suffix('.tmp')
        temporary.write_text(text)
        temporary.replace(output)
    return dict(**values, geometry_sha256=digest)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--profile', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    print(json.dumps(generate(a.profile, a.output)))
