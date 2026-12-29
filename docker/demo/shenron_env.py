"""Load the unmodified SHENRON sources with the missing names supplied from outside.

Repairs (none of them edits an upstream file):
 1. src/ConfigureRadar.py uses float64 and int32 without importing them (the numba
    import is commented out): both are put in builtins before the import.
 2. src/shenron/heatmap_gen_fast.py always asks NVML for a GPU: without a usable
    GPU, nvmlInit and the two queries are replaced by stubs.
 3. The same file ends with torch.cuda.device(...): replaced by an empty context on CPU.
"""
import builtins
import contextlib
import os
import sys
import types

import numba
import torch
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def load(force_cpu=False):
    """Return a namespace with the authors' modules (lidar, sceneset, heatmap, config)."""
    os.chdir(ROOT)
    sys.path.insert(0, os.path.join(ROOT, "src"))
    builtins.float64 = numba.float64
    builtins.int32 = numba.int32
    import lidar
    import lidar_utils
    from shenron import Sceneset as sceneset
    from shenron import heatmap_gen_fast as heatmap

    gpu = torch.cuda.is_available() and not force_cpu
    if not gpu:
        heatmap.nvmlInit = lambda: None
        heatmap.nvmlDeviceGetCount = lambda: 1
        heatmap.nvmlDeviceGetHandleByIndex = lambda index: index
        heatmap.nvmlDeviceGetMemoryInfo = lambda handle: types.SimpleNamespace(free=0)
        torch.cuda.is_available = lambda: False
        torch.cuda.device = lambda name: contextlib.nullcontext()
    with open(os.path.join(ROOT, "simulator_configs.yaml"), encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    return types.SimpleNamespace(lidar=lidar, utils=lidar_utils, sceneset=sceneset,
                                 heatmap=heatmap, config=config, gpu=gpu)


def make_radar(env, kind="ti_cascade", chirps=None, noise=True):
    """Authors' radar at the origin, as run_lidar sets it."""
    import numpy as np
    radar = env.lidar.radar(kind)
    radar.center = np.array([0.0, 0.0])
    radar.elv = np.array([0.0])
    if chirps is not None:
        radar.chirps = chirps
    if not noise:
        radar.get_noise = lambda: np.zeros((radar.nRx, radar.N_sample), dtype=complex)
    return radar
