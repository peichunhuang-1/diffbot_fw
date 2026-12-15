# The base image is fw's release that this project is built and tested on (the FROM below, its one pin of fw: the
# workflow bump-fw moves it), with ROS 2 Humble and fw. Add what this project needs on top.
# While fw's repository is private: docker login ghcr.io first. To build on an fw built on this machine
# (fw/docker/build_base.sh makes fw-humble:<version>), set FW_IMAGE=fw-humble:<version> on the host, then
# Rebuild Container; devcontainer.json passes it.
ARG FW_IMAGE
FROM ${FW_IMAGE:-ghcr.io/peichunhuang-1/fw-humble:0.2.0-rc.1}
