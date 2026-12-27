FROM docker.io/library/python:3.15-slim-trixie AS build

ENV UV_PROJECT_ENVIRONMENT=/opt/uavsim \
    UV_PYTHON_DOWNLOADS=never \
    UV_COMPILE_BYTECODE=1 \
    UV_LINK_MODE=copy

# h5py has no ready-made wheel for Python 3.15 yet, so it is compiled here against the system HDF5.
RUN apt-get update \
    && apt-get install -y --no-install-recommends gcc libc6-dev libhdf5-dev pkg-config \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir uv

WORKDIR /src

# Dependencies change less often than the sources, so they get their own layer.
COPY pyproject.toml uv.lock ./
RUN uv sync --locked --no-dev --no-install-project

COPY README.md LICENSE ./
COPY src ./src

# The version normally comes from git, which is not part of the build context.
ARG VERSION=0.0.0
RUN SETUPTOOLS_SCM_PRETEND_VERSION=${VERSION} uv sync --locked --no-dev --no-editable


FROM docker.io/library/python:3.15-slim-trixie

# HDF5 for h5py, and the libraries that the Qt in the PySide6 wheels expects from the system.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        fontconfig \
        fonts-dejavu-core \
        libdbus-1-3 \
        libegl1 \
        libgl1 \
        libgl1-mesa-dri \
        libglib2.0-0t64 \
        libgssapi-krb5-2 \
        libhdf5-310 \
        libhdf5-hl-310 \
        libx11-xcb1 \
        libxcb-cursor0 \
        libxcb-glx0 \
        libxcb-icccm4 \
        libxcb-image0 \
        libxcb-keysyms1 \
        libxcb-randr0 \
        libxcb-render-util0 \
        libxcb-render0 \
        libxcb-shape0 \
        libxcb-shm0 \
        libxcb-sync1 \
        libxcb-util1 \
        libxcb-xfixes0 \
        libxcb-xinerama0 \
        libxcb-xkb1 \
        libxkbcommon-x11-0 \
        libxkbcommon0 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=build /opt/uavsim /opt/uavsim

ENV PATH=/opt/uavsim/bin:$PATH \
    PYTHONUNBUFFERED=1

CMD ["python", "-m", "uavsim"]
