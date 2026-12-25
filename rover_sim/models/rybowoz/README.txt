SAMOCHODZIK ACKERMANN Z LIDAREM (Gazebo Harmonic + ArduRover SITL)

Wymagania: Gazebo Harmonic, wtyczka ardupilot_gazebo (zbudowana), ArduPilot (sim_vehicle.py), Python z pymavlink.

Zawartosc:
models/ackermann_car     model pojazdu z lidarem (temat gz: /lidar) i IMU (temat: imu)
worlds/course_case_slalom.sdf   przykladowa mapa z pacholkami
params/ackermann.parm    parametry ArduRover
tools/lidar_bridge.py    przekazuje lidar z Gazebo do ArduPilota (MAVLink OBSTACLE_DISTANCE)

Uruchomienie, z katalogu po rozpakowaniu, trzy osobne terminale:

Terminal 1:
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_SIM_RESOURCE_PATH=$PWD/models:$PWD/worlds:$GZ_SIM_RESOURCE_PATH
gz sim -r -v3 worlds/course_case_slalom.sdf

Terminal 2:
sim_vehicle.py -v Rover -f rover --model JSON --add-param-file=$PWD/params/ackermann.parm -l 50.5264844,18.0962402,170,90 --out=127.0.0.1:14560 --console

Terminal 3:
python3 tools/lidar_bridge.py
