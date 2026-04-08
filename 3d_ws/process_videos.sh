#!/bin/bash
SRC_DIR="/home/som3a-station/prjs/ROV/3d_ws/rtab/StereoCamTest"

for video in "$SRC_DIR"/*.mp4; do
    [ -e "$video" ] || continue
    filename=$(basename "$video" .mp4)
    
    if [ -d "$SRC_DIR/$filename/frames" ]; then
        echo "Skipping: $filename (already processed)"
        continue
    fi
    
    mkdir -p "$SRC_DIR/$filename/frames"
    cp "$video" "$SRC_DIR/$filename/"
    ffmpeg -i "$video" "$SRC_DIR/$filename/frames/frame_%04d.png" -loglevel error
    echo "Processed: $filename"
done
