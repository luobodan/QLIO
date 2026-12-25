#!/bin/bash
# Fetch MCD ntu_day_02 Livox Mid70 + VN100 bags and ground truth from the MCD Google Drive links
# (https://mcdviral.github.io/Download.html). Needs python3 with gdown (pip install gdown).
# Google Drive may answer "quota exceeded" for a while; retry later.
set -eu
OUT="${1:?usage: fetch_mcd_d02.sh <data dir>}"
mkdir -p "$OUT"
cd "$OUT"
gdown -O ntu_day_02_mid70.bag 1y5vLjnwNI1Aj0uMp3HCsHm-HOfZbBC5h
gdown -O ntu_day_02_vn100.bag 1FHsJ1Hosn_j4m5KivJrdtECdFEj3Is0G
gdown -O pose_inW.csv 1fB-AJx6jRwEWhJ0jVLlWkc38PpKCMTNy
ls -l
