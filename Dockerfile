FROM ros:lyrical-ros-base

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential cmake curl git ninja-build xz-utils \
      libboost-dev libeigen3-dev libfmt-dev libgraphviz-dev libgtest-dev \
      libspdlog-dev libyaml-cpp-dev libegl1 libglu1-mesa-dev libusb-1.0-0 libx11-6 \
      python3-dev python3-matplotlib python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Use the system fmt headers that match the spdlog binary.
RUN curl -fsSL --retry 3 -o /tmp/open3d.tar.xz \
      https://github.com/isl-org/Open3D/releases/download/v0.20.0/open3d-devel-linux-x86_64-cxx11-abi-0.20.0.tar.xz \
    && echo "fc34e846419afa21aa96eb3c61a62e967e3d64d6d9ad5a8d27d5c56046e11ccf  /tmp/open3d.tar.xz" | sha256sum -c - \
    && mkdir /opt/open3d \
    && tar -xJf /tmp/open3d.tar.xz --strip-components=1 --exclude='*/include/open3d/3rdparty/fmt' -C /opt/open3d \
    && rm /tmp/open3d.tar.xz
ENV Open3D_DIR=/opt/open3d/lib/cmake/Open3D

# autodiff v0.6.8
RUN git init /tmp/autodiff \
    && git -C /tmp/autodiff fetch --depth 1 https://github.com/autodiff/autodiff.git 2064d31e8b82891ec98644565780ba0f3b1ba9d1 \
    && git -C /tmp/autodiff checkout FETCH_HEAD \
    && cmake -S /tmp/autodiff -B /tmp/autodiff/build -G Ninja \
         -DAUTODIFF_BUILD_EXAMPLES=OFF -DAUTODIFF_BUILD_DOCS=OFF \
         -DAUTODIFF_BUILD_TESTS=OFF -DAUTODIFF_BUILD_PYTHON=OFF \
    && cmake --build /tmp/autodiff/build --target install \
    && rm -rf /tmp/autodiff

RUN git init /tmp/smooth \
    && git -C /tmp/smooth fetch --depth 1 https://github.com/pettni/smooth.git e1f2d64353157c20850c979e410bf8b11985a286 \
    && git -C /tmp/smooth checkout FETCH_HEAD \
    && cmake -S /tmp/smooth -B /tmp/smooth/build -G Ninja \
    && cmake --build /tmp/smooth/build --target install \
    && rm -rf /tmp/smooth

WORKDIR /work
