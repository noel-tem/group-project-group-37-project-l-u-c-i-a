# The ZED 2 on the Raspberry Pi (proof of concept): Python 3.12, MediaPipe Pose,
# OpenCV. Built and started by docker/compose.yml (service zed, at boot); README.md has the steps.
FROM python:3.12-slim

ENV PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    MPLBACKEND=Agg \
    MPLCONFIGDIR=/tmp/matplotlib

# MediaPipe's library links the OpenGL ES / EGL loaders (for GPUs). Only the
# loaders are needed for it to start: pose detection runs on the CPU and never
# uses them (checked with no graphics driver at all).
RUN apt-get update \
 && apt-get install -y --no-install-recommends libegl1 libgles2 \
 && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /tmp/requirements.txt
RUN pip install --no-deps mediapipe==1.2.3 \
 && pip install -r /tmp/requirements.txt \
 && python -c "import cv2, mediapipe; from mediapipe.tasks.python import vision; print('mediapipe', mediapipe.__version__, '/ OpenCV', cv2.__version__)"

# MediaPipe's pose model: "lite", the fastest of its three (5.8 MB).
RUN mkdir -p /models \
 && python -c "import urllib.request; urllib.request.urlretrieve('https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task', '/models/pose_landmarker_lite.task')"

# The code isn't copied in: docker/compose.yml mounts the checkout at /repo, so after a
# change a git pull and a restart are enough (no rebuild).
WORKDIR /repo/src/zed_pi
CMD ["python3", "/repo/src/zed_pi/zed_pi.py"]
