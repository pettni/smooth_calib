FROM ros:lyrical-ros-base

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential cmake git ninja-build \
      libboost-dev libeigen3-dev libfmt-dev libgraphviz-dev libgtest-dev \
      libopen3d-dev libspdlog-dev libyaml-cpp-dev \
      python3-dev python3-matplotlib python3-numpy \
    && rm -rf /var/lib/apt/lists/*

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
