#!/usr/bin/env bash
# Jetson (JetPack 6, CUDA 12.6, Python 3.10) 패키지 설치. 강의 PPT 내용에서 두 가지를 고쳤다.
#   1. setuptools를 최신으로 올리면 colcon(<80)과 torch(<82)가 깨진다 -> "setuptools<80"
#   2. 이 저장소가 쓰는 ROS 패키지(cv_bridge, slam_toolbox, map_server, image_view)를 추가했다
# 실행: bash install_scripts/jetson_setup.sh
set -euo pipefail

if [ "$(uname -m)" != aarch64 ]; then
  echo "Jetson(aarch64)에서만 실행한다. 지금 이 컴퓨터: $(uname -m)" >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y \
  libjpeg-dev zlib1g-dev libpython3-dev libopenblas-dev \
  libavcodec-dev libavformat-dev libswscale-dev \
  python3-gi python3-dev python3-gst-1.0 python-gi-dev git meson \
  python3 python3-pip python3.10-dev cmake g++ build-essential \
  libglib2.0-dev libglib2.0-dev-bin libgstreamer1.0-dev \
  libtool m4 autoconf automake libgirepository1.0-dev libcairo2-dev
# 이 저장소가 쓰는 ROS 패키지: 인지(cv_bridge), 로컬라이제이션(slam_toolbox, map_server), 보정(image_view)
sudo apt-get install -y ros-humble-cv-bridge ros-humble-slam-toolbox \
  ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager ros-humble-image-view \
  || echo "경고: ROS 패키지 설치 실패. ROS 2 apt 저장소가 등록돼 있는지 확인한다." >&2

pip3 install --upgrade pip wheel "setuptools<80"
pip3 install numpy==1.24.4

# Jetson 전용 wheel. 순서를 지킨다 (torch를 먼저 깔아야 PyPI의 CPU판 torch가 안 들어온다).
W=https://pypi.jetson-ai-lab.io/jp6/cu126/+f
pip3 install "$W/62a/1beee9f2f1470/torch-2.8.0-cp310-cp310-linux_aarch64.whl#sha256=62a1beee9f2f147076a974d2942c90060c12771c94740830327cae705b2595fc"
pip3 install "$W/907/c4c1933789645/torchvision-0.23.0-cp310-cp310-linux_aarch64.whl#sha256=907c4c1933789645ebb20dd9181d40f8647978e6bd30086ae7b01febb937d2d1"
pip3 install "$W/4eb/e6a8902dc7708/onnxruntime_gpu-1.23.0-cp310-cp310-linux_aarch64.whl#sha256=4ebe6a8902dc7708434b2e1541b3fe629ebf434e16ab5537d1d6a622b42c622b"
pip3 install "$W/0a3/cd506d8b3ca50/xformers-0.0.32+8ed0992.d20250724-cp39-abi3-linux_aarch64.whl#sha256=0a3cd506d8b3ca500c79bcb4cbf8cc82e7df844ace08fc5c53192375f7d13085"
pip3 install "$W/c90/358c76ebceadc/flash_attn-2.8.2-cp310-cp310-linux_aarch64.whl#sha256=c90358c76ebceadcd8aef5cf3746ef0026ea05a34688c401f6ab2ee1a6fee19a"

# 확인: CUDA True, CUDAExecutionProvider가 보여야 한다.
python3 -c "import torch, torchvision, onnxruntime as ort, numpy, cv2; print('torch', torch.__version__, 'cuda', torch.cuda.is_available()); print('torchvision', torchvision.__version__, 'numpy', numpy.__version__, 'cv2', cv2.__version__); print(ort.get_available_providers())"
