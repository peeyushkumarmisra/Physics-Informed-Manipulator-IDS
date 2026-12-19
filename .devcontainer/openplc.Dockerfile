# openplc.Dockerfile: image for the OpenPLC v3 soft PLC that runs the cell's Structured Text program.
# --- Baseline ---
# (nothing from the template: this image is not a ROS image)
# --- Project additions ---
# :SP: a small Debian base for OpenPLC
FROM debian:bookworm-slim

# :SP: the OpenPLC v3 branch to build
ARG OPENPLC_REF=v3

# :SP: OpenPLC's build tools and runtime libraries
RUN apt-get update && apt-get install -y --no-install-recommends \
        git build-essential autoconf automake bison flex \
        python3 python3-pip libssl-dev sqlite3 libsqlite3-dev \
        pkg-config ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# :SP: build and install OpenPLC v3 for Linux
RUN git clone --depth 1 --branch ${OPENPLC_REF} \
        https://github.com/thiagoralves/OpenPLC_v3 /opt/openplc \
    && cd /opt/openplc \
    && echo win32 > /dev/null \
    && ./install.sh linux

# :SP: the cell's ST program and the entrypoint that loads it and starts the PLC
COPY plc/ /opt/openplc/webserver/st_files/cell/
COPY .devcontainer/openplc-entrypoint.sh /openplc-entrypoint.sh
RUN chmod +x /openplc-entrypoint.sh

# :SP: Modbus TCP (502) and the web interface (8080)
EXPOSE 502 8080
WORKDIR /opt/openplc
ENTRYPOINT ["/openplc-entrypoint.sh"]
