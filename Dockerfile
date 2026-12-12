# TRLB branch heteTORO (IROS 2023, "Effectively Rearranging Heterogeneous Objects on Cluttered Tabletops") - headless demo.
# Build from the root of a heteTORO checkout (the build context is this branch: hetrogenous_objects/ + docker/).
# Pure Python, CPU only. Python 3.8 (as in the README), versions from the branch's requirements.txt.
#
# Build: docker build --progress=plain -t trlb:hetetoro .
# Run:   docker run --rm trlb:hetetoro
#        Runs TBM/ETBM/RBM/ERBM/MCTS/EMCTS on bundled RAND and SQ instances (PP objective, rho=0.3, n=20) and
#        RBM/ERBM/MCTS/EMCTS on RAND rho=0.3 n=20 with the TI (task impedance) objective; every plan is replayed
#        and checked for collisions; prints [demo] RESULT: PASS|FAIL.
# Options: -e DEMO_INSTANCES=3 -e DEMO_TIMEOUT=120 -e DEMO_PP_DENSITY=0.3 -e DEMO_JOBS=3 ; CSV in /tmp/hete_results (mount a volume).
#        docker run --rm trlb:hetetoro python /opt/docker/run_hete_benchmark.py --help
FROM python:3.8-slim-bullseye

ENV PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg PIP_NO_CACHE_DIR=1
RUN pip install numpy==1.17.4 matplotlib==3.1.2 Shapely==1.8.4 ujson==5.5.0 \
        pandas==1.1.5 opencv-python-headless==4.5.5.64 wrapt_timeout_decorator==1.3.12.2

COPY hetrogenous_objects /opt/TRLB/hetrogenous_objects
COPY docker /opt/docker
WORKDIR /opt/TRLB/hetrogenous_objects
ENV PYTHONPATH=/opt/TRLB/hetrogenous_objects
CMD ["bash", "/opt/docker/run_demo.sh"]
