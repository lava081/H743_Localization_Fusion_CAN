"""Compile-time radius/diameter contract, rejection and stable generation."""
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location('wheel_config', root/'tools/generate_wheel_config.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
with tempfile.TemporaryDirectory() as directory:
    d = Path(directory)
    profile, header = d/'machine profile.json', d/'generated/wheel_profile.h'
    for radius, expected, pulse_mm in [(.325, 650000, 12.762720155), (.350, 700000, 13.744467859)]:
        profile.write_text(json.dumps({'vehicle_geometry': {'wheel_radius_m': radius}}))
        values = module.generate(profile, header)
        assert values['outer_diameter_um'] == expected and values['pulses_per_revolution'] == 160
        before = header.stat().st_mtime_ns
        assert module.generate(profile, header) == values and header.stat().st_mtime_ns == before
        source = d/'values.c'
        source.write_text('#include "vehicle_wheel_config.h"\n#include <math.h>\n'
                          'int main(void){return PHYSICAL_WHEEL_PULSES_PER_REV!=160U || '
                          f'fabsf(1000*PHYSICAL_WHEEL_METERS_PER_PULSE-{pulse_mm}F)>0.00001F;}}\n')
        executable = d/'values'
        subprocess.run(['cc', '-include', str(header), '-I'+str(root/'App/config'), str(source), '-lm', '-o', str(executable)], check=True)
        subprocess.run([str(executable)], check=True)
        # A different valid build-time tire must not fail the fixed CAN
        # conversion reference self-check or invalidate the historical conversion fixture.
        source.write_text('#include "chassis_can.h"\nint main(void){return !chassis_can_speed_self_check();}\n')
        includes = ['tests/stubs', 'Core/Inc', 'App/config', 'App/protocol', 'App/fusion', 'tests/support/legacy_can']
        subprocess.run(['cc', '-include', str(header), '-ffunction-sections', '-fdata-sections'] +
                       ['-I'+str(root/n) for n in includes] + [str(source), str(root/'tests/support/legacy_can/chassis_can.c'),
                        '-Wl,--gc-sections', '-lm', '-o', str(executable)], check=True)
        subprocess.run([str(executable)], check=True)

    for invalid in [True, None, '0.325', -1, 0, 2, float('nan'), float('inf'), .32500001]:
        profile.write_text(json.dumps({'vehicle_geometry': {'wheel_radius_m': invalid}}))
        try:
            module.generate(profile, header)
        except (ValueError, TypeError):
            pass
        else:
            raise AssertionError('invalid geometry accepted: '+str(invalid))
print('wheel profile: 650/700mm compile-time SI conversion, stable fingerprint, nine invalid inputs rejected')
