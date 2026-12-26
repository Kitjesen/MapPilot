# Linux CUDA 12.4 container for LingTu VLN SFT, GRPO, and LightNav-0.5 policy serving.
FROM nvidia/cuda:12.4.1-cudnn-devel-ubuntu22.04

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    HF_HUB_ENABLE_HF_TRANSFER=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3.11 \
    python3.11-venv \
    python3.11-dev \
    python3-pip \
    git \
    libgl1 \
    libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

RUN update-alternatives --install /usr/bin/python python /usr/bin/python3.11 1 \
    && python -m pip install --upgrade pip setuptools wheel

WORKDIR /workspace/lingtu

COPY training/vln/requirements-train.txt /tmp/requirements-train.txt
RUN python -m pip install -r /tmp/requirements-train.txt

COPY sim/tools/vln_sim/contracts.py /workspace/lingtu/sim/tools/vln_sim/contracts.py
COPY training/vln /workspace/lingtu/training/vln

ENV PYTHONPATH=/workspace/lingtu

EXPOSE 8091
ENTRYPOINT ["python", "-m", "training.vln.serve_policy"]
CMD ["--host", "0.0.0.0", "--port", "8091", "--backend", "vllm_lightnav"]
