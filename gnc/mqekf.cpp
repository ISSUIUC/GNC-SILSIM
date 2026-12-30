#include "mqekf.h"
#include <iostream>
#include "constants.h"
#include <thread>
#include <chrono>
#define M_PI 3.14159265358979323846 

QuaternionMEKF::QuaternionMEKF()
{

    Q = initialize_Q(sigma_a, sigma_g, accel_walk, gyro_walk);
    initialize_R(sigma_gps);
    initialize_P();
    qref.setIdentity(); // 1, 0, 0, 0
    x.setZero();
    error.setZero();
    integral.setZero();
    elapsed_time = 0.0f;

}

void QuaternionMEKF::time_update(Eigen::Matrix<float, 3, 1> const &gyr, float Ts) // our predict is this 
{
    set_transition_matrix(gyr - x.tail(3), Ts);

    Eigen::Vector4f q; //necessary to reorder to w,x,y,z
    q << qref.w(), qref.x(), qref.y(), qref.z();

    q = F * q;

    qref = Eigen::Quaternionf(q(0), q(1), q(2), q(3));
    qref.normalize();

    Eigen::Matrix<float, 6, 6> F_a;
    // Slice 3x3 block from F
    F_a << F.block(0, 0, 3, 3), (-Eigen::Matrix<float, 3, 3>::Identity() * Ts),
        Eigen::Matrix<float, 3, 3>::Zero(), Eigen::Matrix<float, 3, 3>::Identity();
    P = F_a * P * F_a.transpose() + Q; // P update
}


double QuaternionMEKF::calculate_tilt()
{

    Eigen::Quaternion<float>
        ref = Eigen::Quaternionf(0, 1, 0, 0);

    Eigen::Quaternion<float> rotated = qref * ref * qref.conjugate();

    Eigen::Matrix<float, 1, 3> reference_vector = {1, 0, 0};
    Eigen::Matrix<float, 1, 3> rotated_vector = {rotated.x(), rotated.y(), rotated.z()};

    float dot = rotated_vector.dot(reference_vector);
    float cur_mag = rotated_vector.norm();
    float ref_mag = reference_vector.norm();

    float tilt = 0;
    if (cur_mag != 0 && ref_mag != 0)
    {
        tilt = acos(dot / (cur_mag * ref_mag));
    }

    // tilt -= 
    const float gain = 0.2;
    // Arthur's Comp Filter
    // float filtered_tilt = gain * tilt + (1 - gain) * prev_tilt;
    // prev_tilt = filtered_tilt;
    //std::cout << "Tilt: " <<(tilt)*180/pi <<std::endl;
    
    return (tilt)*180/pi;

    // std::cout << "Quaternion: " <<qref.x() <<" "<< qref.y()<<" "<< qref.z() <<std::endl;
    // Serial.println(filtered_tilt * (180/3.14f));
}



void QuaternionMEKF::measurement_update(Eigen::Matrix<float, 3, 1> const &acc, Eigen::Matrix<float, 3, 1> const &mag)
{
    // Predicted measurements

    if (acc(0) < 0 ) // Check if the norm of the accelerometer measurement is in boost
    {
       Eigen::Matrix<float, 3, 3> Rm = sigma_m.array().square().matrix().asDiagonal(); 
       measurement_update_partial(mag, magnetometer_measurement_func(), Rm);
       return; 
    }


    Eigen::Matrix<float, 3, 1> const v1hat = accelerometer_measurement_func();
    Eigen::Matrix<float, 3, 1> const v2hat = magnetometer_measurement_func();

    Eigen::Matrix<float, 3, 3> const C1 = skew_symmetric_matrix(v1hat);
    Eigen::Matrix<float, 3, 3> const C2 = skew_symmetric_matrix(v2hat);

    Eigen::Matrix<float, 6, 6> C;
    C << C1, Eigen::Matrix<float, 3, 3>::Zero(),
        C2, Eigen::Matrix<float, 3, 3>::Zero();

    Eigen::Matrix<float, 6, 1> yhat;
    yhat << v1hat,
        v2hat;

    Eigen::Matrix<float, 6, 1> y;
    y << acc.normalized(),
        mag.normalized();

    Eigen::Matrix<float, 6, 1> inno = y - yhat;

    Eigen::Matrix<float, 6, 6> const s = C * P * C.transpose() + R;

    // K = P * C.float *(s)^-1
    // K * s = P*C.float

    // This is the form
    // x * A = b
    // Which can be solved with the code below
    Eigen::FullPivLU<Eigen::Matrix<float, 6, 6>> lu(s); //  LU decomposition of s
    //std::cout << "det(s): " << s.determinant() << std::endl;
    //std::cout << "inversion " << lu.isInvertible() << std::endl;
    if (lu.determinant() != 0)
    {
        Eigen::Matrix<float, 6, 6> const K = P * C.transpose() * lu.inverse(); // gain
        
        x += K * inno; // applying correction???
        //std::cout << "bias: " << x(3)  << " " << x(4) << " " << x(5) << std::endl;
        //std::cout << "inno: " << inno.transpose() << std::endl;
        //std::cout << "K*inno: " << (K * inno).transpose() << std::endl;
        //std::cout << "K * inno: " << K * inno << std::endl;
        // Joseph form of covariance measurement update
        Eigen::Matrix<float, 6, 6> const temp = Eigen::Matrix<float, 6, 6>::Identity() - K * C;
        P = temp * P * temp.transpose() + K * R * K.transpose(); // covariance update???
        // Apply correction to qref
        Eigen::Quaternion<float> corr(1, 0.5f  * x(0), 0.5f  * x(1), 0.5f  * x(2)); // small angle approx????
        corr.normalize();
        qref = qref * corr; // multiply quaternions from ref???????

        // We only want to reset the quaternion part of the state
        x(0) = 0;
        x(1) = 0;
        x(2) = 0;

    }
}

Eigen::Matrix<float, 4, 1> QuaternionMEKF::quaternion() 
{
    return qref.coeffs();
}

void QuaternionMEKF::set_transition_matrix(Eigen::Ref<const Eigen::Matrix<float, 3, 1>> const &gyr, float Ts)
{
    Eigen::Matrix<float, 3, 1> const delta_theta = gyr * Ts;
    float un = delta_theta.norm();
    if (un == 0)
        un = std::numeric_limits<float>::min();

    Eigen::Matrix<float, 4, 4> const Omega = (Eigen::Matrix<float, 4, 4>() << -skew_symmetric_matrix(delta_theta), delta_theta,
                           -delta_theta.transpose(), 0)
                              .finished();

    F = std::cos(0.5f * un) * Eigen::Matrix<float, 4, 4>::Identity() + std::sin(0.5f  * un) / un * Omega;
}

Eigen::Matrix<float, 3, 3> QuaternionMEKF::skew_symmetric_matrix(const Eigen::Ref<const Eigen::Matrix<float, 3, 1>> &vec) const
{
    Eigen::Matrix<float, 3, 3> M;
    M << 0, -vec(2), vec(1),
        vec(2), 0, -vec(0),
        -vec(1), vec(0), 0;

    return M;
}


Eigen::Matrix<float, 12, 12> QuaternionMEKF::initialize_Q(float sigma_a, float sigma_g, float accel_w, float gyro_w)
{
    Eigen::Matrix<float, 12, 12> Q = Eigen::Matrix<float, 12, 12>::Zero();
    Q.block<3,3>(0,0).diagonal().setConstant(sigma_a * sigma_a);
    Q.block<3,3>(3,3).diagonal().setConstant(sigma_g * sigma_g);
    Q.block<3,3>(6,6).diagonal().setConstant(accel_w* accel_w);
    Q.block<3,3>(9,9).diagonal().setConstant(gyro_w*gyro_w);
    return Q;
}

void QuaternionMEKF::initialize_R(float sigma_gps)
{
    R = Eigen::Matrix<float, 3,3>::Identity();
    R = R * sigma_gps * sigma_gps; 
}

void QuaternionMEKF::initialize_P()
{
    P = Eigen::Matrix<float, 12,12>::Zero(); 
    P.block<3,3>(0,0).diagonal().setConstant(sigma_v * sigma_v);
    P.block<3,3>(3,3).diagonal().setConstant(sigma_th  * sigma_th);
    P.block<3,3>(6,6).diagonal().setConstant(sigma_ba * sigma_ba);
    P.block<3,3>(9,9).diagonal().setConstant(sigma_bg * sigma_bg);
}



Eigen::Matrix<float, 3, 1> QuaternionMEKF::gyroscope_bias() 
{
    return x.tail(3);
}



Eigen::Matrix<float, 3, 1> QuaternionMEKF::quatToEuler(const Eigen::Matrix<float,4,1> & q)
{


    double w = q[0];
    double x = q[1];
    double y = q[2];
    double z = q[3];

    double sinr_cosp = 2.0 * (w*x + y*z);
    double cosr_cosp = 1.0 - 2.0 * (x*x + y*y);
    double roll = std::atan2(sinr_cosp, cosr_cosp);

    double sinp = 2.0 * (w*y - z*x);
    double pitch;
    if (std::abs(sinp) >= 1)
        pitch = std::copysign(M_PI/2, sinp); 
    else
        pitch = std::asin(sinp);

    double siny_cosp = 2.0 * (w*z + x*y);
    double cosy_cosp = 1.0 - 2.0 * (y*y + z*z);
    double yaw = std::atan2(siny_cosp, cosy_cosp);
    return Eigen::Matrix<float, 3, 1>(roll, pitch, yaw);
}