#!/bin/bash

  opp_runall -j14 -b1 /home/bct4994/Documents/inet4.5/bin/inet KineisGen1.ini \
  -n "../../src:..:/home/bct4994/Documents/inet4.5/src:/home/bct4994/Documents/inet4.5/examples:/home/bct4994/Documents/inet4.5/tutorials:/home/bct4994/Documents/inet4.5/showcases" \
  -x inet.emulation \
  -x inet.visualizer.osg \
  -x inet.common.geometry.osg \
  --image-path=../../images:/home/bct4994/Documents/inet4.5/images \
  -l ../../src/florasat \
  -l /home/bct4994/Documents/inet4.5/src/INET \
  -u Cmdenv -c Blind_Optimization \
  --cmdenv-express-mode=true \
  --cmdenv-status-frequency=10s \
  --*.visualizer.*.enabled=false \
  --*.visualizer.*.visible=false &
