"""Load config/twin.yaml."""

import os

import yaml

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CONFIG = os.path.join(PROJECT_DIR, "config", "twin.yaml")


def load_config(path: str | None = None) -> dict:
    with open(path or DEFAULT_CONFIG, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    usd = cfg["robot"]["usd"]
    if not os.path.isabs(usd):
        cfg["robot"]["usd"] = os.path.join(PROJECT_DIR, usd)
    return cfg
