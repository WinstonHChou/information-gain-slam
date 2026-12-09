"""YAML loader for the shared experiment configuration."""

import os
from typing import Any, Dict, Optional

from ament_index_python.packages import get_package_share_directory
import yaml


def default_experiment_config_path() -> str:
    """Return the installed path to ig_slam_bringup/config/experiment.yaml."""
    return os.path.join(
        get_package_share_directory('ig_slam_bringup'),
        'config',
        'experiment.yaml',
    )


def load_experiment_config(path: Optional[str] = None) -> Dict[str, Any]:
    """Load the shared experiment YAML file into a plain dictionary."""
    config_path = path or default_experiment_config_path()
    with open(config_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError(f'Experiment config must be a YAML mapping: {config_path}')
    return data
