# Visibility-based Marching (VBM), RA-L 2024 -- headless replication image.
#
# Build:   docker build -t osrr/ibrahimsquared__visibility-based-marching:demo .
# Demo:    docker run --rm --cpus=3 osrr/ibrahimsquared__visibility-based-marching:demo
#          (ctest + VBM on bundled maps + exactness/FMM/scaling experiments,
#           ends with "[demo] RESULT: PASS|FAIL")
# Results: docker run --rm --cpus=3 -v $PWD/out:/vbm/results osrr/...:demo
# Quick:   docker run --rm --cpus=3 osrr/...:demo bash /vbm/docker/run_demo.sh --quick
# Stock program with the repo config:  ... osrr/...:demo ./vbm
# Upstream Octave interface headless (figures -> /vbm/results/octave_fig*.png; the
# config must be stripped of comments for Octave, see docker/run_demo.sh step 4):
#          ... osrr/...:demo octave-cli --norc docker/octave_headless/run_interface.m
# Official GNU Octave 9.4 image (Ubuntu 24.04, GCC 13, gnuplot). Ubuntu's own
# octave 8.4 package cannot render figures headless (ft_text_renderer error).
FROM gnuoctave/octave:9.4.0

ENV DEBIAN_FRONTEND=noninteractive OMP_NUM_THREADS=3
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git libsfml-dev fonts-dejavu-core \
        python3 python3-numpy python3-scipy python3-pil curl ca-certificates unzip \
    && rm -rf /var/lib/apt/lists/*
# image package (interface_octave.m does `pkg load image`)
RUN octave-cli --norc --eval "pkg install -forge image" && octave-cli --norc --eval "pkg load image; disp(pkg('list'){1}.version)"

# Moving AI StarCraft map used in the paper's Anya comparison (Table I, 768x768)
RUN mkdir -p /data && cd /data \
    && curl -fsSLo sc1-map.zip https://movingai.com/benchmarks/sc1/sc1-map.zip \
    && unzip -j sc1-map.zip AcrosstheCape.map && rm sc1-map.zip

COPY . /vbm
WORKDIR /vbm
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j3 \
    && mkdir -p /opt/msfm && cp fast_marching/functions/msfm2d.c fast_marching/functions/common.c /opt/msfm/ \
    && sh docker/patch_msfm2d.sh /opt/msfm \
    && cd /opt/msfm && mkoctfile --mex msfm2d.c -o msfm2d.mex \
    && cd /vbm && g++ -O3 -std=c++17 -o /usr/local/bin/anya_vg docker/anya_vg.cpp \
    && g++ -std=c++20 -O3 -DNDEBUG -Iinclude -o /usr/local/bin/vbm_probe docker/vbm_probe.cpp \
           src/solver.cpp src/environment.cpp -lsfml-graphics -lsfml-window -lsfml-system
CMD ["bash", "/vbm/docker/run_demo.sh"]
