#!/bin/bash
if [ -n "$1" ]; then
    SEQUENCE="$1"
else
    # Train sequence
    #SEQUENCE="boreas-2020-11-26-13-58"

    # Test sequences with gt
    SEQUENCE="boreas-2020-12-01-13-26"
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

REF_SEQUENCE="boreas-2020-11-26-13-58" # reference sequence for boreas
#REF_GRAPH_DIR="/rosbags/boreas/graphs/"
REF_GRAPH_DIR="/rosbags/TBV_Eval/boreas/graphs/"
GRAPH_NAME="full_graph.pgh"
#GRAPH_NAME="simple_graph.sgh"

current_date=`date '+%Y-%m-%d_%H-%M'`

DATA_PATH="/rosbags/boreas/${SEQUENCE}" #Must be set, will contain the output of the odometry
EVAL_BASE_DIR="/rosbags/TBV_Eval/boreas/${SEQUENCE}"
BOREAS_OUTPUT_DIR="/rosbags/boreas_results/localization/"

CONFIG_DIR="$(ros2 pkg prefix tbv_slam)/share/tbv_slam/config"

# TBV PARAMS
export eval_name="boreas_${current_date}"
export output_base_dir="/rosbags/TBV_Eval/${eval_name}"
export output_directory="${output_base_dir}/job_${job_nr}"
mkdir -p $BOREAS_OUTPUT_DIR

pars="--sequence ${SEQUENCE} --ref_sequence ${REF_SEQUENCE} --data_path ${DATA_PATH} --est_directory ${est_dir} --gt_directory ${gt_dir} --output_directory ${output_directory} --boreas_output_directory ${BOREAS_OUTPUT_DIR} --graph_name ${GRAPH_NAME} --ref_graph_dir ${REF_GRAPH_DIR} --ros-args --params-file ${CONFIG_DIR}/boreas_localization.yaml"

echo "|||||Run localization with parameters: ${pars}||||"
ros2 run tbv_slam topometric_localization ${pars} #>/dev/null