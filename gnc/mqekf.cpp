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

void QuaternionMEKF::time_update(Eigen::Matrix<float, 3, 1> const &gyr, Eigen::Matrix<float, 3, 1> const &accel, float Ts) // our predict is this 
{

    prior_i = velocity_estimate() + velocity_error(); 
    cur_accel = accel - accelerometer_bias();
    cur_angle = (gyr - gyroscope_bias()) * Ts;
    Eigen::Matrix<float, 3,3> ROT = qref.toRotationMatrix(); 
    update_velocity_estimate(velocity_estimate() + (ROT * cur_accel -  G) * Ts); 
    set_transition_matrix(cur_accel, cur_angle, Ts);
    quat_update_only(cur_angle);

    P = F * P * F.transpose() + Q * Ts; // P update

    // now calculate the bias/errors and apply smoothing for GPS convergence later on 

    error = F * error; 
    if (!error.isZero()){
        Eigen::Matrix<float, 12, 1> step = error; 
        float weight_input = Ts / tau; 
        float smooth_weight =  ((12.0 * weight_input) / (12.0 + 6.0 * weight_input + weight_input * weight_input));// pade approximation 
        step.segment(3,3) = smooth_weight * step.segment(3,3); 
        float angle_step = step.segment(3,3).norm();
        if (angle_step > max_rate * Ts)
        {
            step.segment(3,3) *= max_rate * Ts / angle_step;
        } // max update allowed 

        state_update(step);
    }
    integral = integral +  0.5 * Ts * (prior_i + velocity_estimate() + error.head(3)); 
    elapsed_time = elapsed_time + Ts; 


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


// NEEDS FIXED 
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

void QuaternionMEKF::set_transition_matrix(Eigen::Ref<const Eigen::Matrix<float, 3, 1>> const &a,Eigen::Ref<const Eigen::Matrix<float, 3, 1>> const &angle,float Ts)
{
    Eigen::Matrix<float, 3, 3> const ROT = qref.toRotationMatrix();

    Eigen::Quaternion<float> dq(1.0f, 0.5f * angle(0),0.5f * angle(1), 0.5f * angle(2));
    dq.normalize();

    F.setIdentity();

    F.block<3, 3>(0, 3) = -ROT * skew_symmetric_matrix(a) * Ts;
    F.block<3, 3>(0, 6) = -ROT * Ts;
    F.block<3, 3>(3, 3) = dq.toRotationMatrix().transpose();
    F.block<3, 3>(3, 9) = -Eigen::Matrix<float, 3, 3>::Identity() * Ts;
}

Eigen::Matrix<float, 3, 3> QuaternionMEKF::skew_symmetric_matrix(const Eigen::Ref<const Eigen::Matrix<float, 3, 1>> &vec) 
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

Eigen::Matrix<float, 3, 1> QuaternionMEKF::velocity_estimate() 
{
    return x.head(3);
}

void QuaternionMEKF::update_velocity_estimate(Eigen::Matrix<float, 3,1> val ) 
{
    x.head(3) =  val;
}

void QuaternionMEKF::update_bg_estimate(Eigen::Matrix<float, 3,1> val ) 
{
    x.tail(3) =  val;
}
void QuaternionMEKF::update_ba_estimate(Eigen::Matrix<float, 3,1> val ) 
{
    x.segment(3, 3) =  val;
}

Eigen::Matrix<float, 3, 1> QuaternionMEKF::accelerometer_bias() 
{
    return x.segment(3, 3);
}

Eigen::Matrix<float, 3, 1> QuaternionMEKF::velocity_error()
{
    return error.head(3);
}

Eigen::Matrix<float, 3, 1> QuaternionMEKF::attitude_error()
{
    return error.segment(3, 3);
}

Eigen::Matrix<float, 3, 1> QuaternionMEKF::accelerometer_bias_error()
{
    return error.segment(6, 3);
}

Eigen::Matrix<float, 3, 1> QuaternionMEKF::gyroscope_bias_error()
{
    return error.tail(3);
}

void QuaternionMEKF::quat_update_only(const Eigen::Matrix<float, 3, 1> &angle)
{
    Eigen::Quaternion<float> dq(1.0f, 0.5f * angle(0), 0.5f * angle(1), 0.5f * angle(2));
    qref = qref * dq;
    qref.normalize();
}

void QuaternionMEKF::state_update(const Eigen::Matrix<float, 12, 1> &dx)
{
    update_velocity_estimate(velocity_estimate() + dx.head(3));
    quat_update_only(dx.segment(3, 3));
    update_ba_estimate(accelerometer_bias() + dx.segment(6, 3));
    update_bg_estimate(gyroscope_bias() + dx.tail(3));

    Eigen::Matrix<float, 12, 12> J = Eigen::Matrix<float, 12, 12>::Identity();
    J.block<3, 3>(3, 3) -= 0.5f * skew_symmetric_matrix(dx.segment(3, 3));
    error = J * (error - dx);
    P = J * P * J.transpose();
    P = ((P + P.transpose()) * 0.5f).eval();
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