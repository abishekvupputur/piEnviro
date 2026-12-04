FROM python:3.11-slim

ENV PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1

# Unpinned on purpose: every build takes the newest OS fixes.
# hadolint ignore=DL3008
RUN apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends \
    build-essential python3-dev i2c-tools \
    libjpeg62-turbo libopenjp2-7 zlib1g \
    libasound2 libportaudio2\
 && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/enviroplus

# Copy everything from your repo (where Dockerfile lives) into /opt/enviroplus
COPY . .

# Install from local source (newest pip tooling: the base image's setuptools has known CVEs)
# hadolint ignore=DL3013
RUN python -m pip install --upgrade pip setuptools wheel && python -m pip install --prefer-binary .

RUN if [ -f requirements-examples.txt ]; then \
      python -m pip install --prefer-binary -r requirements-examples.txt; \
    fi

# pip is only needed to build, and bundles an outdated setuptools.
RUN python -m pip uninstall -y pip && rm -rf /usr/local/lib/python3*/ensurepip


WORKDIR /opt/enviroplus/examples

CMD ["python3", "enviroMultiClient.py"]
