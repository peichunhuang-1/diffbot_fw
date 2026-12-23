# The base image is fw's release that this project is built and tested on (the FROM below, its one pin of fw: the
# workflow bump-fw moves it), with ROS 2 Humble and fw. Add what this project needs on top.
# While fw's repository is private: docker login ghcr.io first. To build on an fw built on this machine
# (fw/docker/build_base.sh makes fw-humble:<version>), set FW_IMAGE=fw-humble:<version> on the host, then
# Rebuild Container; devcontainer.json passes it.
ARG FW_IMAGE
FROM ${FW_IMAGE:-ghcr.io/peichunhuang-1/fw-humble:0.3.0-rc.7}

# orb_slam3_fw, for systems/diffbot_slam.graph.yaml: its release's .deb, so that fw packages lists it from the start.
# diffbot_fw does not need it to build. A .deb is for one fw minor version: raise this with the fw above. On another fw
# (FW_IMAGE) that it is not for, it is left out and the build says so; on the fw above it must install.
ARG FW_IMAGE
ARG ORB_SLAM3_FW=0.2.0-rc.3
RUN set -e; mkdir /tmp/orb; cd /tmp/orb; \
    url=https://github.com/peichunhuang-1/orb_slam3_fw/releases/download/v$ORB_SLAM3_FW; \
    deb=ros-humble-orb-slam3-fw_${ORB_SLAM3_FW}_$(dpkg --print-architecture).deb; \
    curl -fsSL --retry 5 --retry-all-errors -O "$url/$deb" -O "$url/SHA256SUMS"; \
    sha256sum --check --ignore-missing SHA256SUMS; \
    for i in 1 2 3 4 5; do apt-get update && break; [ "$i" = 5 ] && exit 1; sleep 15; done; \
    if [ -n "$FW_IMAGE" ] && ! apt-get install -s --no-install-recommends "./$deb" > /dev/null; then \
      echo "orb_slam3_fw $ORB_SLAM3_FW is not for this fw: left out"; \
    else apt-get install -y --no-install-recommends "./$deb"; fi; \
    cd /; rm -rf /tmp/orb /var/lib/apt/lists/*
