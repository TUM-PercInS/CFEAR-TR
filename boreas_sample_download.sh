#!/bin/bash 
mkdir -p ../../boreas-data/boreas
root=../../boreas-data/boreas
aws s3 sync s3://boreas/boreas-2020-11-26-13-58  $root/boreas-2020-11-26-13-58 --exclude "*"  --include "radar/*" --exclude "radar/mask/*" --exclude "radar/cart/*" --include "applanix/*" --include "calib/*" --no-sign-request
aws s3 sync s3://boreas/boreas-2020-12-01-13-26  $root/boreas-2020-12-01-13-26 --exclude "*"  --include "radar/*" --exclude "radar/mask/*" --exclude "radar/cart/*" --include "applanix/*" --include "calib/*" --no-sign-request