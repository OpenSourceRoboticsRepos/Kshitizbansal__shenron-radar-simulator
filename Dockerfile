# SHENRON radar simulator (RAL 2024): replication image.
# Build:  docker build -t osrr/kshitizbansal__shenron-radar-simulator:demo .
# Demo (CPU, no network, no data needed):
#   docker run --rm --init --network none osrr/kshitizbansal__shenron-radar-simulator:demo
# With the released frames (Google Drive link of the README) and a GPU:
#   docker run --rm --init --gpus all -v <data>/semantic_lidar:/data:ro -v <out>:/out \
#     -e SHENRON_FRAMES=/data -e SHENRON_OUT=/out osrr/kshitizbansal__shenron-radar-simulator:demo
# The upstream program itself does not start (see docker/demo/shenron_env.py for the repairs).
FROM python:3.10-slim-bookworm
RUN apt-get update \
 && apt-get install -y --no-install-recommends libgl1 libgomp1 libx11-6 libglib2.0-0 libusb-1.0-0 \
 && rm -rf /var/lib/apt/lists/*
# pure-Python dependencies from PyPI first: the PyTorch index offers one of them only as source
RUN pip install --no-cache-dir numpy==1.26.4 typing-extensions==4.12.2 sympy==1.13.3 networkx==3.3 jinja2==3.1.4 \
      markupsafe==2.1.5 fsspec==2024.9.0 filelock==3.16.1 mpmath==1.3.0
RUN pip install --no-cache-dir torch==2.3.1 --index-url https://download.pytorch.org/whl/cu118
RUN pip install --no-cache-dir numpy==1.26.4 scipy==1.13.1 matplotlib==3.9.2 mat4py==0.6.0 \
      open3d==0.18.0 numba==0.60.0 nvidia-ml-py==12.560.30 pyyaml==6.0.2 \
      dash==2.18.2 dash-bootstrap-components==1.6.0
RUN useradd --create-home --uid 1000 demo
WORKDIR /opt/shenron
COPY . .
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg MPLCONFIGDIR=/tmp/mpl
USER demo
CMD ["python", "docker/demo/run_demo.py"]
