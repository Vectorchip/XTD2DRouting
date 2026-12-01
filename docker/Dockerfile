ARG BASE_IMAGE=ubuntu:22.04
FROM ${BASE_IMAGE}

ARG APT_MIRROR=""
ENV DEBIAN_FRONTEND=noninteractive

RUN if [ -n "${APT_MIRROR}" ]; then \
        sed -i "s|http://archive.ubuntu.com/ubuntu|${APT_MIRROR}|g; s|http://security.ubuntu.com/ubuntu|${APT_MIRROR}|g" /etc/apt/sources.list; \
    fi \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        ninja-build \
        pkg-config \
        libyaml-cpp-dev \
        liblpsolve55-dev \
        python3 \
        python3-pip \
        python3-yaml \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

ENV MINDOPT_ROOT=/opt/mindopt
ENV LIBMILP_PATH=/opt/mindopt/lib
ENV LD_LIBRARY_PATH=/opt/mindopt/lib

WORKDIR /workspace

CMD ["bash"]
