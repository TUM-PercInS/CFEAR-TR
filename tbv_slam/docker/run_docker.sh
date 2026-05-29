#!/bin/bash


Help()
{
   # Display Help
   echo "Script to start Docker continer for TBV-SLAM."
   echo
   echo "-w     Location of the colcon_ws."
   echo "-d     Location of the data directory."
   echo "-h     Help."
   echo
}

while getopts w:d:h flag
do
    case "${flag}" in
        w) colcon_ws_path=${OPTARG};;
        d) data_location=${OPTARG};;
        h) Help
            exit;;
    esac
done

xhost +local:
docker run -it -v ${colcon_ws_path}:/colcon_ws -v ${data_location}:/rosbags --network host -e DISPLAY=$DISPLAY -e USER=root -e BAG_LOCATION=/BAG_LOCATION cfear_tr_docker:latest
