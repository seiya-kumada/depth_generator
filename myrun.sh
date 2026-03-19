#!/bin/bash

./exe/depth_generator \
    --input /home/kumada/data/stls/dragon_2.5.stl \
    --output /home/kumada/data/depth_generator/dragon_2.5 \
    --mode free \
    --phase depth \
    --scale on \
    --number 10 \
    --longitude_size 4 \
    --latitude_size 6