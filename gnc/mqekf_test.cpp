#include "mqekf.h"
#include "../Eigen/Eigen"
#include <iomanip>
#include <iostream>
#include <fstream>
#include <thread>
#include <chrono>
using namespace Eigen;

int main(int argc, char *argv[])

{
    std::string input_file = (argc >= 2) ? argv[1] : "../Barometer/data/midas_booster_flight.csv";

    //sigma_a = Eigen::Matrix<float, 3, 1>::Constant(0.05f);
    //sigma_m = Eigen::Matrix<float, 3, 1>::Constant(0.05f);

    constexpr double kPi = 3.14159265358979323846;

    QuaternionMEKF mekf;
    Eigen::Matrix<float, 4, 1> quat = mekf.quaternion();

    Eigen::Matrix<float, 3, 1> gyr;
    Eigen::Matrix<float, 3, 1> acc;
    Eigen::Matrix<float, 3, 1> mag;
    Eigen::Matrix<float, 2, 1> gps;
    Eigen::Matrix<float, 3, 1> orientation;
    double alt;
    double time;

    std::ifstream file(input_file);

    if (!file.is_open())
    {
        std::cerr << "Error opening file!" << std::endl;
        return 1;
    }

    // Vectors to store the sensor data. Each element is a 3D vector
    std::vector<std::vector<double>> accel_pull;    // [ax, ay, az] for each timestamp
    std::vector<std::vector<double>> gyro_pull;     // [wx, wy, wz] for each timestamp rad/s
    std::vector<std::vector<double>> mag_pull;      // [mx, my, mz] for each timestamp
    std::vector<std::vector<double>> gps_pull;      // [lat,long] for each timestamp
    std::vector<std::vector<double>> altitude_pull; // [alt] for each timestamp
    std::vector<std::vector<double>> time_pull;     // [time] for each timestamp

    auto to_double_or = [](const std::string &s, double fallback) -> double {
        if (s.empty())
            return fallback;
        try
        {
            return std::stod(s);
        }
        catch (...)
        {
            return fallback;
        }
    };

    double last_alt = 0.0;
    double last_lat = 0.0;
    double last_lon = 0.0;
    double last_mx = 0.0;
    double last_my = 0.0;
    double last_mz = 0.0;

    std::string line;
    std::getline(file, line);

    while (std::getline(file, line))
    {
        std::stringstream ss(line);
        std::string cell;
        std::vector<std::string> row;

        while (std::getline(ss, cell, ','))
        {
            row.push_back(cell);
        }

        // Extract sensor values from midas_booster_flight.csv on imu rows
        if (row.size() > 29 && row[1] == "imu")
        {
            if (row[0].empty() || row[2].empty() || row[3].empty() || row[4].empty() ||
                row[8].empty() || row[9].empty() || row[10].empty())
            {
                continue;
            }

            std::vector<double> accel_sample = {std::stod(row[2]), std::stod(row[3]), std::stod(row[4])};
            std::vector<double> gyro_sample = {std::stod(row[8]), std::stod(row[9]), std::stod(row[10])};

            last_mx = to_double_or(row[27], last_mx);
            last_my = to_double_or(row[28], last_my);
            last_mz = to_double_or(row[29], last_mz);
            std::vector<double> mag_sample = {last_mx, last_my, last_mz};

            last_lat = to_double_or(row[20], last_lat);
            last_lon = to_double_or(row[21], last_lon);
            last_alt = to_double_or(row[13], last_alt);

            std::vector<double> gps_sample = {last_lat, last_lon};
            std::vector<double> altitude_sample = {last_alt};
            std::vector<double> time_sample = {std::stod(row[0])};

            accel_pull.push_back(accel_sample);
            gyro_pull.push_back(gyro_sample);
            mag_pull.push_back(mag_sample);
            gps_pull.push_back(gps_sample);
            altitude_pull.push_back(altitude_sample);
            time_pull.push_back(time_sample);
        }
    }
    file.close();


    Eigen::Matrix<float, 3, 1> acc0(accel_pull[0][0], accel_pull[0][1], accel_pull[0][2]);
    Eigen::Matrix<float, 3, 1> mag0(mag_pull[0][0], mag_pull[0][1], mag_pull[0][2]);
    mekf.initialize_from_acc_mag(acc0, mag0);
    quat = mekf.quaternion();
    std::cout << "[" << quat[0] << ", " << quat[1] << ", " << quat[2] << ", " << quat[3] << "]," << std::endl;

    std::ofstream outfile("../output/mqekf_quaternion_output.csv", std::ios::out | std::ios::trunc);

    if (!outfile.is_open())
    {
        std::cerr << "Failed to open file!" << std::endl;
        return 1;
    }
    // outfile << quat[0] << "," << quat[1] << "," << quat[2] << "," << quat[3] << "\n";
    if (accel_pull.size() != gyro_pull.size() || accel_pull.size() != mag_pull.size())
    {
        std::cerr << "Sensor data size mismatch!" << std::endl;
        return 1;
    }

    int n = accel_pull.size();
    outfile << "timestamp,quaternion_w,quaternion_x,quaternion_y,quaternion_z,highg.ax,highg.ay,highg.az,barometer.altitude,gps.altitude,gps.latitude,gps.longitude,orientation.roll,orientation.pitch,orientation.yaw,fsm,orientation.tilt,\n";
    for (int i = 0; i < n; i++)
    {

       
        acc << accel_pull[i][0], accel_pull[i][1], accel_pull[i][2];
        gyr << gyro_pull[i][0] * kPi / 180, gyro_pull[i][1] * kPi / 180, gyro_pull[i][2] * kPi / 180;
        mag << mag_pull[i][0], mag_pull[i][1], mag_pull[i][2];
        alt = altitude_pull[i][0];
        gps << gps_pull[i][0], gps_pull[i][1];
        time = time_pull[i][0];

        float dt = (i > 0) ? static_cast<float>((time_pull[i][0] - time_pull[i - 1][0]) / 1000.0) : 0.005f;
        if (dt <= 0.0f)
            dt = 0.005f;

        mekf.time_update(gyr, dt);
        //mag << 0, 0, 0;
        mekf.measurement_update(acc, mag);
        //Eigen::Matrix<float, 3, 3> Ra = sigma_a.array().square().matrix().asDiagonal();
        //mekf.measurement_update_partial(acc, mekf.get_acc_prediction(), Ra);
        //mekf.measurement_update(acc, mag); 
        float tilt_calc = mekf.calculate_tilt();
        quat = mekf.quaternion();

        orientation = mekf.quatToEuler(quat);
        // std::cout <<orientation[2]<<std::endl;
        // std::cout << time << ","
        //         << quat[0] << "," << quat[1] << "," << quat[2] << "," << quat[3] << ","
        //         << acc[0] << "," << acc[1] << "," << acc[2] << ","
        //         << alt << ","
        //         << gps[0]*1e9 << "," << gps[1]*1e9 <<  std::endl;
        outfile << time << ","
                << quat[0] << "," << quat[1] << "," << quat[2] << "," << quat[3] << ","
                << acc[0] << "," << acc[1] << "," << acc[2] << ","
                << alt << ","<< alt << ","
                << static_cast<long long>(gps[0]) << "," << static_cast<long long>(gps[1]) << "," << orientation[0] << "," << orientation[1] << "," << orientation[2] << "," << "STATE_COAST" << "," << tilt_calc << "\n";
        // mekf.measurement_update_acc_only(acc);

        if (i % 100 == 0)
        { // Flush every 100 iterations
            outfile.flush();
        }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));


    quat = mekf.quaternion();

    Eigen::Matrix<float, 3, 1> bias = mekf.gyroscope_bias();

    outfile.close();
}