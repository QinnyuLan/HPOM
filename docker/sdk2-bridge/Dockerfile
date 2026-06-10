FROM ubuntu:20.04

ARG DEBIAN_FRONTEND=noninteractive
ARG UNITREE_SDK2_REF=main

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    cmake \
    g++ \
    git \
    make \
    build-essential \
    libboost-all-dev \
    libeigen3-dev \
    libfmt-dev \
    libspdlog-dev \
    libyaml-cpp-dev \
    util-linux \
  && rm -rf /var/lib/apt/lists/*

RUN git clone https://github.com/unitreerobotics/unitree_sdk2.git /opt/unitree_sdk2 \
  && cd /opt/unitree_sdk2 \
  && git checkout "${UNITREE_SDK2_REF}" \
  && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics \
  && cmake --build build -j"$(nproc)" \
  && cmake --install build

WORKDIR /workspace
COPY . /workspace

RUN cmake -S /workspace -B /workspace/build-sdk2 \
      -DCMAKE_BUILD_TYPE=Release \
      -DHPOM_ENABLE_ONNXRUNTIME=OFF \
      -DHPOM_BUILD_SDK2_BRIDGE=ON \
      -DCMAKE_PREFIX_PATH=/opt/unitree_robotics \
  && cmake --build /workspace/build-sdk2 --target hpom-sdk2-bridge -j"$(nproc)" \
  && chmod +x /workspace/docker/sdk2-bridge/entrypoint.sh

ENTRYPOINT ["/workspace/docker/sdk2-bridge/entrypoint.sh"]
