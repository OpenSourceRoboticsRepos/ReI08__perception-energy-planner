# Perception-and-Energy-aware Motion Planning for UAV using Learning-based Model
# under Heteroscedastic Uncertainty (ICRA 2024). MATLAB code run with GNU Octave.
#
# Build:  docker build -t osrr/rei08__perception-energy-planner:demo .
# Run:    docker run --rm --cpus=3 osrr/rei08__perception-energy-planner:demo
#         (Table II: 2 scenarios x alpha_P = 0, 1000, 4 x 20 trials; ends with
#          "[demo] RESULT: PASS|FAIL"). CPU only.
# Options: -e PE_TRIALS=3       fewer trials
#          -e PE_SEED0=20     other seeds (21 to 40)
#          -e PE_MODE=check     compare the fast code with the authors' loops
#          -e PE_MODE=port      full-length planner check (some minutes)
#          -e PE_MODE=fim -e PE_OUT=/out -v <dir>:/out   FIM maps as CSV
FROM gnuoctave/octave:9.4.0

ENV PE_SRC=/opt/planner OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
WORKDIR /opt/planner
COPY Map.m RRTStarClass.m UAVSpec.m main_plan.m README.md ./
COPY maps ./maps
COPY docker ./docker
RUN cd docker/octave && mkoctfile -Wall -O2 pe_plan.cc && rm -f pe_plan.o \
 && useradd --create-home planner
USER planner
CMD ["bash", "/opt/planner/docker/run_demo.sh"]
