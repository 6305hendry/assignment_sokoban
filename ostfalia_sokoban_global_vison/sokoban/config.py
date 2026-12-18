"""Loads config.yaml into a dict with attribute access (cfg.camera.index)."""
import copy
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Cfg(dict):
    """dict that also allows cfg.key access, recursively."""

    def __getattr__(self, key):
        try:
            return self[key]
        except KeyError as e:
            raise AttributeError(f"config key missing: {key}") from e

    def __setattr__(self, key, value):
        self[key] = value

    def __deepcopy__(self, memo):
        return Cfg(copy.deepcopy(dict(self), memo))


def _wrap(obj):
    if isinstance(obj, dict):
        return Cfg({k: _wrap(v) for k, v in obj.items()})
    if isinstance(obj, list):
        return [_wrap(v) for v in obj]
    return obj


def path(rel):
    """Path relative to the project root (where run.py lives)."""
    return rel if os.path.isabs(rel) else os.path.join(ROOT, rel)


def load(file=None):
    file = file or path("config.yaml")
    with open(file, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    cfg = _wrap(raw)
    cfg["_file"] = file
    # marker keys may be parsed as ints already; normalise heading_offset/corners keys to int
    cfg.markers["corners"] = Cfg({int(k): v for k, v in cfg.markers.corners.items()})
    cfg.markers["heading_offset"] = Cfg({int(k): v for k, v in (cfg.markers.get("heading_offset") or {}).items()})
    return cfg


def object_ids(cfg):
    m = cfg.markers
    return {"petoi": m.petoi.id, "pocketbot": m.pocketbot.id, "cylinder": m.cylinder.id, "target": m.target.id}


def id_names(cfg):
    names = {v: k for k, v in object_ids(cfg).items()}
    for cid in cfg.markers.corners:
        names[cid] = f"corner{cid}"
    return names
