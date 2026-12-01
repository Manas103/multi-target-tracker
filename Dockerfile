# Builds the tracker, runs the C++ tests at build time, and by default
# regenerates the deterministic results and diffs them against
# docs/deterministic/ (docker run -e SKIP_SLOW=1 skips the two slow ones).
FROM ubuntu:22.04

RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      g++ cmake make python3 python3-pip python3-dev ca-certificates \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY requirements.txt ./
COPY maneuver_search/requirements.txt maneuver_search/
RUN python3 -m pip install --no-cache-dir -r requirements.txt

COPY . .
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
 && cmake --build build -j4 \
 && ctest --test-dir build --output-on-failure

RUN useradd --system --uid 10001 tracker && chown -R tracker /src
USER 10001
CMD ["scripts/check_deterministic.sh", "build"]
