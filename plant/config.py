"""Loads config.yaml, the one file that holds every number the simulation uses."""

import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(path=None):
    with open(path or os.path.join(ROOT, "config.yaml")) as f:
        return yaml.safe_load(f)
