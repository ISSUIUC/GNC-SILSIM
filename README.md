# Overview
The program is the Illinois Space Society's Guidance, Navigation, and Contol Software-in-the-Loop simulation. Through this program, the GNC team is able to test its in-flight implementation of the Extended Kalman Filter. The EKF is stored in the GNC folder and is implemented in C++. 

This branch should work for both windows and mac. 

## Getting Started
To start, make sure you have a C++ compiler installed with a minimum version of 17. Otherwise, clamp will not work. Make sure you have all the requirements installed as well. Create a data folder in root and save the data files there, Ex: "./data/MIDAS_Booster.csv". Then, create an output folder in root.

## MEKF

- cd into gnc folder 

- g++ -std=c++17 -I .. mqekf_test.cpp mqekf.cpp -o main
    - This compiles the MEFK code and the MEKF tester

- ./main.exe <CSV input> 
    - example: ./main.exe ../data/midas_booster_flight.csv
    - This runs the tester 

- in output folder there will be ../output/mqekf_quaternion_output.csv
    - This is your testers output

- plot this in ../plotters/mqekf_visualizer.py
    - This will plot from the csv


## Creating virtual env (optional)

python3 -m venv venv

source ./venv/bin/activate

pip install -r requirements.txt

## Running 6DOF Simulation

PySIM is a 6DOF RK-4 based simulation that generates sensor data in MIDAS Trimmed CSV format. This simulated data can then be used to test the EKF implementation.

To run the simulation:
python 6DOF/simulation/pysim.py

The simulation will:
- Run a 6DOF rocket flight simulation
- Generate sensor data (barometer, accelerometer, gyroscope, orientation)
- Output a MIDAS format CSV file to `data/6DOF_RK4_SIMULATED.csv`

This output file can then be used with `test_ekf.cpp` to test the EKF implementation (see Commands section below).

## Commands (in order)
From the root of the folder, to compile the C++ files, run
`cd gnc`
`g++ -I. -o main ./test_ekf.cpp ./ekf.cpp`

If there's a clamp error, run

`g++ -std=c++17 -I. -o main ./test_ekf.cpp ./ekf.cpp`

Then, to run the EKF file on a particular data file, run 

`cd ..`

`./gnc/main "./data/MIDAS_booster.csv" "./output/results.csv"`

The data file can be changed to any data file. You can also use the simulated data from PySIM:

`./gnc/main "./data/6DOF_RK4_SIMULATED.csv" "./output/results.csv"`

Finally, to create the graphs, run 

`python3 ./plotter/plot_results.py`

## Interactive Plotter
For a better plotting experience use the interactive plotter: a locally hosted plotter. It automatically updates plots when sim is run, and can be used to better compare data. From root run:

python3 interactive_plotter/server.py

Note: Map view in 3D plot is a work in progress and is prone to crashing so avoid using it for now.

## Automated (Windows)
Alternatively, if you run ./automated.bat from the root of the folder, the program will automatically compile and run the code for you, generating all the graphs. The input data files can be changes in the file.

## Automated (Mac)

Alternatively, if you run ./automated.sh from the root of the folder, the program will automatically compile and run the code for you, generating all the graphs. The input data files can be changes in the file.

chmod +x [path to automated.sh]

Example Use

Use defaults:
./automated.sh

Specify custom input/output files:
./automated.sh -i data/my_file.csv -o output/my_results.csv

Stop at a specific state:
./automated.sh -s STATE_COAST




## Branch Conventions (follow these to the best of your abilities)

`feature/my-feature`: for something new

`bugfix/my-bugfix`: for fixing something old

`launch/my-launch`: for a launch milestone

`docs/some-docs`: for documentation

`misc/something`: for anything else



Skip plotting:
./automated.sh --no-plot

Combine options:
./automated.sh -i data/file.csv -s STATE_COAST --interactive

