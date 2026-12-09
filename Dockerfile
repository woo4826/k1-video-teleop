FROM ros:jazzy-ros-base-noble@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c

RUN apt-get update \
    && apt-get install -y --no-install-recommends ros-jazzy-rmw-zenoh-cpp \
    && rm -rf /var/lib/apt/lists/*

COPY tools/check_ipad_topics.py /opt/k1-teleop/check_ipad_topics.py
