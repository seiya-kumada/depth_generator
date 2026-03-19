#!/bin/bash

sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  pkg-config \
  freeglut3-dev \
  libboost-all-dev \
  libpcl-dev \
  libassimp-dev \
  libopencv-dev \
  libosmesa6-dev \
  libglu1-mesa-dev
