"""Fault scenario model, independent of ROS so it can be unit tested.

Scenario YAML::

    scenario:
      name: imu_gyro_drift
      description: Gyro z bias grows linearly from t=20 s for 60 s
      faults:
        - name: gyro_drift          # optional, unique label
          sensor: imu               # odom | imu | scan
          type: drift               # see FAULT_TYPES
          field: angular_velocity_z # see SENSOR_FIELDS (field faults only)
          start: 20.0               # s, scenario time (sim time since first data)
          duration: 60.0            # s, omit = until the end
          rate: 0.003               # type-specific parameters

Fault types and their parameters:

=============  ==========================================  ======================
type           effect                                      parameters
=============  ==========================================  ======================
dropout        message is not published                    -
freeze         sensor keeps repeating the first frozen     -
               payload (new timestamps)
bias           field += value                              value
drift          field += rate * (t - start)                 rate
scale          field *= factor (e.g. wheel slip)           factor
noise          field += N(0, stddev)                       stddev
spike          with probability p: field += +-magnitude    probability, magnitude
               (scan: a fraction of beams get random       probability, fraction
               ranges)
delay          message is published ``delay`` s late,      delay
               header stamp kept (stale data)
stamp_offset   header stamp moved ``offset`` s into the    offset
               past (clock error)
=============  ==========================================  ======================
"""

import math
import os

import yaml

FAULT_TYPES = ('dropout', 'freeze', 'bias', 'drift', 'scale', 'noise', 'spike',
               'delay', 'stamp_offset')
FIELD_FAULTS = ('bias', 'drift', 'scale', 'noise', 'spike')

SENSOR_FIELDS = {
    'odom': {
        'linear_x': ('twist', 'twist', 'linear', 'x'),
        'angular_z': ('twist', 'twist', 'angular', 'z'),
    },
    'imu': {
        'angular_velocity_x': ('angular_velocity', 'x'),
        'angular_velocity_y': ('angular_velocity', 'y'),
        'angular_velocity_z': ('angular_velocity', 'z'),
        'linear_acceleration_x': ('linear_acceleration', 'x'),
        'linear_acceleration_y': ('linear_acceleration', 'y'),
        'linear_acceleration_z': ('linear_acceleration', 'z'),
    },
    'scan': {
        'ranges': None,
    },
}
DEFAULT_FIELD = {'odom': 'linear_x', 'imu': 'angular_velocity_z', 'scan': 'ranges'}


class FaultSpec:
    """One scripted fault."""

    def __init__(self, raw, index=0):
        if not isinstance(raw, dict):
            raise ValueError(f'fault #{index} must be a mapping, got {type(raw).__name__}')
        self.sensor = str(raw.get('sensor', ''))
        if self.sensor not in SENSOR_FIELDS:
            raise ValueError(f'fault #{index}: sensor must be one of {list(SENSOR_FIELDS)}, '
                             f'got "{self.sensor}"')
        self.type = str(raw.get('type', ''))
        if self.type not in FAULT_TYPES:
            raise ValueError(f'fault #{index}: type must be one of {list(FAULT_TYPES)}, '
                             f'got "{self.type}"')
        self.name = str(raw.get('name', f'{self.sensor}_{self.type}_{index}'))
        self.field = str(raw.get('field', DEFAULT_FIELD[self.sensor]))
        if self.type in FIELD_FAULTS and self.field not in SENSOR_FIELDS[self.sensor]:
            raise ValueError(f'fault "{self.name}": field must be one of '
                             f'{list(SENSOR_FIELDS[self.sensor])}, got "{self.field}"')
        self.start = float(raw.get('start', 0.0))
        duration = raw.get('duration')
        self.duration = math.inf if duration is None else float(duration)
        if self.duration <= 0.0:
            raise ValueError(f'fault "{self.name}": duration must be > 0')

        self.value = float(raw.get('value', 0.0))
        self.rate = float(raw.get('rate', 0.0))
        self.factor = float(raw.get('factor', 1.0))
        self.stddev = float(raw.get('stddev', 0.0))
        self.probability = float(raw.get('probability', 0.0))
        self.magnitude = float(raw.get('magnitude', 0.0))
        self.fraction = float(raw.get('fraction', 0.05))
        self.delay = float(raw.get('delay', 0.0))
        self.offset = float(raw.get('offset', 0.0))

    @property
    def end(self):
        return self.start + self.duration

    def is_active(self, t):
        return self.start <= t < self.end

    def field_value(self, x, t, rng):
        """Apply a field fault to a scalar value ``x`` at scenario time ``t``."""
        if self.type == 'bias':
            return x + self.value
        if self.type == 'drift':
            return x + self.rate * (t - self.start)
        if self.type == 'scale':
            return x * self.factor
        if self.type == 'noise':
            return x + rng.gauss(0.0, self.stddev)
        if self.type == 'spike':
            if rng.random() < self.probability:
                return x + self.magnitude * (1.0 if rng.random() < 0.5 else -1.0)
            return x
        return x

    def to_dict(self):
        return {
            'name': self.name,
            'sensor': self.sensor,
            'type': self.type,
            'field': self.field if self.type in FIELD_FAULTS else None,
            'start': self.start,
            'end': None if math.isinf(self.end) else self.end,
        }


class Scenario:
    def __init__(self, name='nominal', description='', faults=None):
        self.name = name
        self.description = description
        self.faults = list(faults or [])
        names = [f.name for f in self.faults]
        dup = {n for n in names if names.count(n) > 1}
        if dup:
            raise ValueError(f'duplicate fault names: {sorted(dup)}')

    def for_sensor(self, sensor):
        return [f for f in self.faults if f.sensor == sensor]

    def active(self, t):
        return [f for f in self.faults if f.is_active(t)]

    @classmethod
    def from_dict(cls, data, default_name='scenario'):
        data = data or {}
        sc = data.get('scenario', data)
        faults = [FaultSpec(raw, i) for i, raw in enumerate(sc.get('faults') or [])]
        return cls(str(sc.get('name', default_name)), str(sc.get('description', '')), faults)

    @classmethod
    def from_file(cls, path):
        if not path:
            return cls()
        with open(path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
        return cls.from_dict(data, os.path.splitext(os.path.basename(path))[0])
