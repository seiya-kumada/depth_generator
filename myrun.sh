#!/bin/bash
FILE_NAME="Axle_shaft"
./exe/depth_generator \
    --input /home/kumada/data/stls/${FILE_NAME}.stl \
    --output /home/kumada/data/depth_generator/${FILE_NAME} \
    --mode free \
    --phase depth \
    --scale on \
    --number 10 \
    --longitude_size 4 \
    --latitude_size 6