# CFEAR-Teach-and-Repeat
This page contains the source code and evaluation for the article [**CFEAR-TR: Fast and Accurate Radar-only Localization**](https://arxiv.org/pdf/2603.06501), presented at **ICRA2026**. This work build on top of [__CFEAR radar odometry__](https://github.com/dan11003/CFEAR_Radarodometry) and [__TBV SLAM__](https://github.com/dan11003/tbv_slam_public).

![Visualization of the pipeline](res/visualization.gif)

A tutorial is provided for building and testing the source code within an isolated docker environment.

# 1 Quick start guide

This guide aims to setup CFEAR-TR for a quick demonstration. Note that this version has been further developed since the experiments conducted for the paper. Hence, the results might differ slightly from the numbers in the paper.

The quick start guide has the following steps:

* [1.1 Clone repositories](#11-clone-repository)
* [1.2 Downloading and storing radar data](#12-downloading-and-storing-radar-data)
* [1.3 Prepare Docker image](#13-prepare-docker-image)
* [1.4 Run Docker container](#14-run-docker-container)
* [1.5 Run CFEAR-TR mapping pass](#15-run-cfear-tr-mapping-pass)
* [1.6 Run CFEAR-TR localization pass](#16-run-cfear-tr-localization-pass)
* [1.7 Evaluation](#17-evaluation)

The quick start guide assumes that you have a working Docker installation. 

## 1.1 Clone repository
```
mkdir -p ~/cfear_tr_ws/src && cd ~/cfear_tr_ws/src
git clone https://github.com/TUM_PercInS/CFEAR-TR.git
```
Do not build the workspace yet.

## 1.2 Downloading and storing radar data

1. Download the Boreas radar data from the [Boreas website](https://www.boreas.utias.utoronto.ca/#/download). Note that only polar radar images and the applanix poses are required.
    
    For quick testing, we supply a download script that stores two sequences. To use this script, you need to have the aws command line interface installed (see Boreas documentation).

    ```
    cd CFEAR-TR
    chmod +x boreas_sample_download.sh
    ./boreas_sample_download.sh
    ``` 
  
    <details>
      <summary>Install aws-cli</summary>
  
      ```
      snap install aws-cli --classic
      ```
    </details>

2. Set the environment variable ${DATA_LOCATION} to where all data is stored.

    We assume that data is stored in `/home/${USER}/cfear_tr_ws/boreas-data/` and set `${DATA_LOCATION}` accordingly:
    ```
    echo "export DATA_LOCATION=/home/${USER}/cfear_tr_ws/boreas-data" >> ~/.bashrc
    source ~/.bashrc
    ```

    We assume all data is placed within the following structure

    <pre>
    ${DATA_LOCATION}
    │     
    └───boreas
        |
        └───radarSequence (E.g. boreas-2020-11-26-13-58)
          │
          └───radar
              │  
              └───{timestamp}.png
    </pre> 



## 1.3 Prepare Docker image
Build the Docker image:
```
cd ~/cfear_tr_ws/src/CFEAR-TR/tbv_slam/docker
docker build -t cfear_tr_docker .
```
As an alternative, you can also try to use a precompiled docker image from the Dockerhub:
```
docker pull maxhilger/cfear_tr_docker
```

## 1.4 Run Docker container

* Two variables have to be specified when starting the Docker container:
  - -w : path of cfear_tr_ws
  - -d : set to the value of $DATA_LOCATION (see [here](#12-downloading-and-storing-radar-data))
* Run docker container and build workspace
  
```
./run_docker.sh -w ~/cfear_tr_ws -d $DATA_LOCATION
cd /colcon_ws
colcon build --symlink-install --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=1 -DCMAKE_CXX_STANDARD=17 -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -GNinja
source install/setup.bash
```

The `./run_docker.sh` command may result in an error message if the workspace hasn't been built so far. This message can be safely ignored.

Now, you should be ready to use CFEAR-TR from inside the docker in the same way as running it natively.

The remaining parts of the tutorial are described to happen inside of Docker.

## 1.5 Run CFEAR-TR mapping pass

```
cd src/CFEAR-TR/tbv_slam/script/boreas
./run_mapping.sh
```
Resulting are pose graphs, dubbed "simple_graph.sgh" for the graph without loop closure, and "full_graph.pgh" for the graph with loop closure.

For visualization of the mapping phase, you can use the following rviz file:
```
rviz2 -d /colcon_ws/src/CFEAR-TR/tbv_slam/rviz/odometry.rviz
```

If you want to map multiple sequences, you can instead run
```
./run_mapping_all.sh
```
instead. In that case, uncomment all the sequences in the script that you want to test on.

## 1.6 Run CFEAR-TR localization pass

To perform localization after mapping, you can use the following script:
```
./run_localization.sh
```
If you want to visualize the localization performance, use rviz:
```
rviz2 -d /colcon_ws/src/CFEAR-TR/tbv_slam/rviz/localization.rviz
```

For testing multiple sequences, use the following script:
```
./run_localization_all.sh
```
In that case, uncomment all the sequences in the script that you want to test on.

Per default, localization is done with respect to the SLAM pose graph called `full_graph.pgh`. If you want to localize with respect to the odometry graph, change the graph name in the script to `simple_graph.sgh`.
More parameters can be found in the config directory of tbv_slam.

## 1.7 Evaluation

To evaluate the odometry using the boreas odometry benchmark, execute the following within the Docker:
```
python3 /pyboreas/pyboreas/eval/odometry.py --pred /rosbags/boreas_results/odometry/ --gt /rosbags/boreas/ --radar
```

Similarly, for localization, execute:
```
python3 /pyboreas/pyboreas/eval/localization.py --pred /rosbags/boreas_results/localization/ --gt /rosbags/boreas/ --ref_seq boreas-2020-11-26-13-58 --ref_sensor radar --test_sensor radar --dim 2 --plot /rosbags/boreas_results/localization/plots/
```

# 2. Citation

#### CFEAR-TR
```
@inproceedings{hilger2026cfear,
  title={CFEAR-Teach-and-Repeat: Fast and Accurate Radar-only Localization},
  author={Hilger, Maximilian and Adolfsson, Daniel and Becker, Ralf and Andreasson, Henrik and Lilienthal, Achim J},
  booktitle={2026 IEEE International Conference on Robotics and Automation (ICRA)},
  year={2026}
}
```

#### TBV-RADAR-SLAM
```
@ARTICLE{10103570,
  author={Adolfsson, Daniel and Karlsson, Mattias and Kubelka, Vladimír and Magnusson, Martin and Andreasson, Henrik},
  journal={IEEE Robotics and Automation Letters}, 
  title={TBV Radar SLAM – Trust but Verify Loop Candidates}, 
  year={2023},
  volume={8},
  number={6},
  pages={3613-3620},
  doi={10.1109/LRA.2023.3268040}}
```

#### CFEAR Radarodometry (Odometry)
```
@ARTICLE{9969174,
  author={Adolfsson, Daniel and Magnusson, Martin and Alhashimi, Anas and Lilienthal, Achim J. and Andreasson, Henrik},
  journal={IEEE Transactions on Robotics}, 
  title={Lidar-Level Localization With Radar? The CFEAR Approach to Accurate, Fast, and Robust Large-Scale Radar Odometry in Diverse Environments}, 
  year={2023},
  volume={39},
  number={2},
  pages={1476-1495},
  doi={10.1109/TRO.2022.3221302}}
```

#### CorAl Introspection (Part of the robust loop closure)
```
@article{ADOLFSSON2022104136,
title = {CorAl: Introspection for robust radar and lidar perception in diverse environments using differential entropy},
journal = {Robotics and Autonomous Systems},
volume = {155},
pages = {104136},
year = {2022},
issn = {0921-8890},
doi = {https://doi.org/10.1016/j.robot.2022.104136},
url = {https://www.sciencedirect.com/science/article/pii/S0921889022000768},
author = {Daniel Adolfsson and Manuel Castellano-Quero and Martin Magnusson and Achim J. Lilienthal and Henrik Andreasson},
keywords = {Radar, Introspection, Localization},
abstract = {}
}
```
