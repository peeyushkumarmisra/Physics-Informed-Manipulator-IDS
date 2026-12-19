# openplc.Dockerfile: image for the OpenPLC v3 soft PLC that runs the cell's Structured Text program.
# --- Baseline ---
# :ST: Ubuntu 24.04, the project's pinned OS; no ROS, because the PLC only speaks Modbus
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive

# --- Project additions ---
# :SP: OpenPLC v3 has no release tags, so the build pins one commit of its master branch
ARG OPENPLC_REPO=https://github.com/thiagoralves/OpenPLC_v3
ARG OPENPLC_COMMIT=b5d41356dab4aeadca0dd7ca64ba542f870b595d

# :SP: git to fetch OpenPLC and sqlite3 for the entrypoint; OpenPLC's installer adds its own build tools
RUN apt-get update && apt-get install -y --no-install-recommends \
        git ca-certificates sqlite3 \
    && rm -rf /var/lib/apt/lists/*

# :SP: build OpenPLC with its Docker target (runs as root, no sudo); the web server lives in /opt/openplc/.venv
RUN git init -q /opt/openplc \
    && cd /opt/openplc \
    && git fetch -q --depth 1 ${OPENPLC_REPO} ${OPENPLC_COMMIT} \
    && git checkout -q FETCH_HEAD \
    && ./install.sh docker \
    && test -x /opt/openplc/.venv/bin/python3 \
    && rm -rf /var/lib/apt/lists/*

# :SP: the cell's ST program and the entrypoint that compiles it, selects it and starts the PLC in run mode
COPY plc/cell.st /opt/openplc/webserver/st_files/cell.st
COPY .devcontainer/openplc-entrypoint.sh /openplc-entrypoint.sh
RUN chmod +x /openplc-entrypoint.sh

# :SP: Modbus TCP (502) and the web interface (8080)
EXPOSE 502 8080
WORKDIR /opt/openplc/webserver
ENTRYPOINT ["/openplc-entrypoint.sh"]
