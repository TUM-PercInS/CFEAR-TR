#!/bin/bash

if [ -n "$1" ]; then
    SEQUENCE="$1"
else
    # Train sequence
    SEQUENCE="boreas-2020-11-26-13-58"

    # Test sequences with gt
    #SEQUENCE="boreas-2020-12-01-13-26"
    #SEQUENCE="boreas-2021-06-17-17-52"
    #SEQUENCE="boreas-2021-07-20-17-33" 
    # res 0.0438
    #SEQUENCE="boreas-2021-10-22-11-36"
    #SEQUENCE="boreas-2021-11-23-14-27" 
    #SEQUENCE="boreas-2024-12-03-12-54" # with doppler

    # Validation sequences w/o gt
    #SEQUENCE="boreas-2020-12-04-14-00"
    #SEQUENCE="boreas-2021-01-26-10-59"
    #SEQUENCE="boreas-2021-02-09-12-55"
    #SEQUENCE="boreas-2021-03-09-14-23"
    #SEQUENCE="boreas-2021-04-22-15-00" # not in localization test splits
    #SEQUENCE="boreas-2021-06-29-18-53"
    #SEQUENCE="boreas-2021-06-29-20-43" # not in localization test splits
    #SEQUENCE="boreas-2021-09-08-21-00"
    ##SEQUENCE="boreas-2021-09-09-15-28" # odometry on unseen route, no localization test!
    #SEQUENCE="boreas-2021-10-05-15-35"
    #SEQUENCE="boreas-2021-10-26-12-35"
    #SEQUENCE="boreas-2021-11-06-18-55"
    #SEQUENCE="boreas-2021-11-28-09-18"
fi
if [ -n "$2" ]; then
    job_nr="$2"
else
    job_nr="1"
fi

current_date=`date '+%Y-%m-%d_%H-%M'`

DATA_PATH="/rosbags/boreas/${SEQUENCE}" #Must be set, will contain the output of the odometry
EVAL_BASE_DIR_ODOM="/rosbags/TBV_Eval/boreas/odometry/${SEQUENCE}"
BOREAS_OUTPUT_DIR="/rosbags/boreas_results/odometry/"
est_dir_odom="${EVAL_BASE_DIR_ODOM}/est/"
gt_dir_odom="${EVAL_BASE_DIR_ODOM}/gt/"
mkdir -p "${est_dir_odom}"
mkdir -p "${gt_dir_odom}"
mkdir -p "${BOREAS_OUTPUT_DIR}"

CONFIG_DIR="$(ros2 pkg prefix tbv_slam)/share/tbv_slam/config"

export input_directory="/rosbags/TBV_Eval"
mkdir -p "${input_directory}/boreas/graphs/${SEQUENCE}"

EVAL_BASE_DIR_SLAM="/rosbags/TBV_Eval/boreas/slam/${SEQUENCE}"
est_dir_slam="${EVAL_BASE_DIR_SLAM}/est/"
gt_dir_slam="${EVAL_BASE_DIR_SLAM}/gt/"
mkdir -p "${est_dir_slam}"
mkdir -p "${gt_dir_slam}"

pars="--sequence ${SEQUENCE} --data_path ${DATA_PATH} --est_directory ${est_dir_odom} --gt_directory ${gt_dir_odom} --input_directory ${input_directory} --output_directory ${EVAL_BASE_DIR_SLAM} --boreas_output_directory ${BOREAS_OUTPUT_DIR} --replace_cov_by_identity false --ros-args --params-file ${CONFIG_DIR}/boreas_mapping.yaml"
echo "|||||Estimating odometry with parameters: ${pars}||||"
ros2 run tbv_slam tbv_slam_online ${pars} #>/dev/null

KITTI_DIR="$(ros2 pkg prefix kitti-odom-eval)/share/kitti-odom-eval/"
echo "kitti dir: ${KITTI_DIR}"
python3 $KITTI_DIR/python/eval_odom.py --dir ${EVAL_BASE_DIR_ODOM} --align 6dof --force yes #>/dev/null
python3 $KITTI_DIR/python/eval_odom.py --dir ${EVAL_BASE_DIR_SLAM} --align 6dof --force yes #>/dev/null
cp -r ${est_dir_slam} /rosbags/TBV_Eval/boreas/slam/${SEQUENCE}_slam_result