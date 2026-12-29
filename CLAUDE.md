# CLAUDE.md

SHENRON (RAL 2024, DOI 10.1109/LRA.2023.3343629): FMCW MIMO radar simulator that takes a semantic lidar point cloud (`Nx4` npy: x right, y up, z forward, Cityscapes train id) and writes ADC cubes (chirps x antennas x samples).

## Architecture
- `main.py`: Dash GUI (simulate / visualise). `src/lidar.py`: `run_lidar`, `Cropped_forRadar`. `src/lidar_utils.py`: class to material (changes its argument in place).
- `src/shenron/Sceneset.py`: normals (open3d) and `get_loss` (Fresnel, roughness, lobe). `src/shenron/heatmap_gen_fast.py`: ADC signal in PyTorch. `src/ConfigureRadar.py`: radar parameters and noise.
- Paths such as `src/noise_data/...` are relative: run from the repository root.

## Known problems of the released code
- `ConfigureRadar.py` uses `float64`/`int32` without import: `main.py` stops with a NameError. `heatmap_gen` needs NVML even on CPU. `app.run_server` no longer exists in Dash 3 and later.
- Normals are not oriented: about half of the near-specular points are lost. Permittivity 1 for humans: pedestrians return nothing. The lobe factor is applied twice.

## Docker (replication, new files only)
- `Dockerfile`, `docker/demo/shenron_env.py` (supplies the missing names from outside), `run_demo.py` (checks), `reflection.py` (own copy of the model and the paper's equations), `analyze_frames.py` (released frames).
- `docker build -t osrr/kshitizbansal__shenron-radar-simulator:demo .`
- `docker run --rm --init --network none osrr/kshitizbansal__shenron-radar-simulator:demo` (CPU, about 15 s)
- Licence: UC Regents text in `LICENSE` (educational, research and non-profit use), not MIT as the README says.
