#pragma once

#include "sensor_data.h" // for sim
#include "Buffer.h"      // for sim

#include "../Eigen/Eigen"

class QuaternionMEKF
{
public:
    QuaternionMEKF();

    // void initialize_from_acc_mag(Eigen::Matrix<float, 3, 1> const &acc, Eigen::Matrix<float, 3, 1> const &mag);
    void time_update(Eigen::Matrix<float, 3, 1> const &gyr, Eigen::Matrix<float, 3, 1> const &accel, float Ts); // our predict is this 
    void measurement_update(Eigen::Matrix<float, 3, 1> const &acc, Eigen::Matrix<float, 3, 1> const &mag);
    Eigen::Matrix<float, 4, 1> quaternion();
    Eigen::Matrix<float, 3, 1> gyroscope_bias();
    Eigen::Matrix<float, 3, 1> accelerometer_bias();
    Eigen::Matrix<float, 3, 1> velocity_estimate(); 

    Eigen::Matrix<float, 3, 1> velocity_error();
    Eigen::Matrix<float, 3, 1> attitude_error();
    Eigen::Matrix<float, 3, 1> accelerometer_bias_error();
    Eigen::Matrix<float, 3, 1> gyroscope_bias_error();

    void update_velocity_estimate(Eigen::Matrix<float, 3,1> val);  
    void update_bg_estimate(Eigen::Matrix<float, 3,1> val);  
    void update_ba_estimate(Eigen::Matrix<float, 3,1> val);  
    
    Eigen::Matrix<float, 3,1>  QuaternionMEKF::reset_integral(); 



    Eigen::Matrix<float, 3, 3> Racc, Rmag;

    Eigen::Matrix<float, 3, 1> quatToEuler(const Eigen::Matrix<float,4,1> & q);
    double calculate_tilt();
    // Eigen::Matrix<float, 3, 1> get_acc_prediction() const {    return accelerometer_measurement_func();}



private:
    Eigen::Quaternion<float> qref;

    // State
    Eigen::Matrix<float, 9, 1> x; // seperate the quaternion v, ba, bg
    Eigen::Matrix<float, 12 ,1> error; // dv, d0, dba, dbg 

    // GPS Smooth 
    Eigen::Matrix<float, 3,1> integral; 
    float elapsed_time = 0.0f; 
    Eigen::Matrix<float, 3, 1> prior_i;
    // State covariance
    Eigen::Matrix<float, 12, 12> P;

    // Quaternion update matrix
    Eigen::Matrix<float, 12, 12> F;

    
    Eigen::Matrix<float, 12, 12> Q;

    void set_transition_matrix(Eigen::Ref<const Eigen::Matrix<float, 3, 1>> const &a,Eigen::Ref<const Eigen::Matrix<float, 3, 1>> const &angle,float Ts); 
    Eigen::Matrix<float, 3, 3> skew_symmetric_matrix(const Eigen::Ref<const Eigen::Matrix<float, 3, 1>> &vec); 
    void quat_update_only(const Eigen::Matrix<float, 3, 1> &angle); 

    static Eigen::Matrix<float, 12, 12> initialize_Q(float sigma_a, float sigma_g, float accel_w, float gyro_w); 
    Eigen::Matrix<float, 3,3> R;    
    void initialize_R(float sigma_gps);
    void initialize_P();
    void state_update(const Eigen::Matrix<float, 12, 1> &dx);
    Eigen::Matrix<float, 3,1> cur_accel; 
    Eigen::Matrix<float, 3,1> cur_angle; 
     

    Eigen::Matrix<float, 3,1> G  = {9.80665, 0,0}; 

};

extern QuaternionMEKF qmekf;