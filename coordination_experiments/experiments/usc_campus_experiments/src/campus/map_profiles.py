"""Explicit coordinate profiles; vehicle and controller units always remain SI."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCALES = {'full': 1., 'scaled': .1}
SCALED_SCENES = ('intersection', 'delay_window', 'hard_brake')


def scale_for(profile='full'):
    try:
        return SCALES[profile]
    except KeyError:
        raise ValueError(f'Unknown map profile: {profile}') from None


def directory(profile='full'):
    scale_for(profile)
    return ROOT / 'assets' / ('map_scaled' if profile == 'scaled' else 'map')


def model_scale(model):
    """Supplied scaled MJCF declares its scale; legacy map has no numeric."""
    try:
        return float(model.numeric('map_scale').data[0])
    except KeyError:
        return 1.
