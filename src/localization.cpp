// Fixed jump in yaw value. Final working code

#include "ros/ros.h"
#include "std_msgs/String.h"
#include "nav_msgs/Odometry.h"
#include "sensor_msgs/Imu.h"
#include <queue>
#include <iostream>
#include <Eigen/Dense>
#include "mp_sem3/dq.h"
#include <math.h>

using namespace std;
using Eigen::MatrixXd;
using Eigen::VectorXd;

typedef struct 
{
    double xp,yp,zp,xo,yo,zo,wo;
    double x_vel, theta_vel;
    ros::Time time;
    int sensor;

} measurement;

typedef struct
{
    dual_quaternion x;
    dual_quaternion v;
    MatrixXd P;
} svac; //state, velocity and covariance

queue<measurement> mq;

// Global variables (To prevent unnecessary reinitializations)
MatrixXd F(12, 12);
MatrixXd Q(12, 12);
MatrixXd G(12, 12);
MatrixXd H(6, 12);
MatrixXd R_odom(6, 6);
MatrixXd R_imu(6, 6);
ros::Time p_otime;
double p_opose[6];

void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    measurement o_n;

    o_n.sensor = 0;
    o_n.time = msg->header.stamp;

    o_n.xp = msg->pose.pose.position.x;
    o_n.yp = msg->pose.pose.position.y;
    o_n.zp = msg->pose.pose.position.z;
    o_n.xo = msg->pose.pose.orientation.x;
    o_n.yo = msg->pose.pose.orientation.y;
    o_n.zo = msg->pose.pose.orientation.z;
    o_n.wo = msg->pose.pose.orientation.w;

    // Getting duration between last odom callback and now
    double dur = (o_n.time - p_otime).toSec();
    p_otime = o_n.time;

    // Getting current pose by converting obtained rotation quaternion to euler angles
    double rot_e[3];
    quaternion rot_q = {o_n.wo, o_n.xo, o_n.yo, o_n.zo};
    q_to_euler(rot_q, rot_e);

    double c_opose[6] = {o_n.xp, o_n.yp, o_n.zp, rot_e[0], rot_e[1], rot_e[2]};

    // Fixing the jump in yaw value
    double cor_dif = c_opose[5] - p_opose[5];

    if (abs(cor_dif) > M_PI)
    {
        int sign = 1;
        if (cor_dif > 0)
        {
            sign = -1;
        }
        cor_dif = (2 * M_PI - abs(cor_dif)) * sign;
    }

    // Calculating measurement linear and angular velocity
    o_n.x_vel = (c_opose[0] - p_opose[0]) / (cos(p_opose[5]) * dur);
    o_n.theta_vel = (cor_dif) / dur;

    // Updating previous pose
    for(int i = 0; i < 6; i++)
    {
        p_opose[i] = c_opose[i];
    }

    mq.push(o_n);
}

void imuCallback(const sensor_msgs::Imu::ConstPtr &msg)
{
    measurement i_n;

    i_n.sensor = 1;
    i_n.time = msg->header.stamp;

    i_n.xo = msg->orientation.x;
    i_n.yo = msg->orientation.y;
    i_n.zo = msg->orientation.z;
    i_n.wo = msg->orientation.w;

    mq.push(i_n);
}

svac predict(svac in, double dur)
{
    svac out;

    // Estimated pose, obtained from previous pose, velocity and duration
    out.x = project_dq(in.x, in.v, dur);

    // Calculating Jacobian
    F.block<6,6>(0,0) << 0,          in.v.r.z,  -in.v.r.y,  0,          0,          0,
                         -in.v.r.z,  0,          in.v.r.x,  0,          0,          0,
                         in.v.r.y,   -in.v.r.x,  0,         0,          0,          0,
                         0,          in.v.d.z,  -in.v.d.y,  0,          in.v.r.z,   -in.v.r.y,
                         -in.v.d.z,  0,          in.v.d.x,  -in.v.r.z,  0,          in.v.r.x,
                         in.v.d.y,   -in.v.d.x,  0,         in.v.r.y,   -in.v.r.x,  0;

    // Updating covariance matrix
    out.P = in.P + (F*in.P + in.P*F.transpose() + G*Q*G.transpose())*dur;

    // No change in velocity
    out.v = in.v;

    return out;
}

svac correct(svac in, measurement m, double dur, dual_quaternion pwp)
{
    svac out;

    MatrixXd kg(12, 6);
    MatrixXd gr(12, 12);

    // Initializing measurement pose
    dual_quaternion mp;

    if(m.sensor == 0)
    {
        // Measurement velocity, as obtained from odom callback
        dual_quaternion mv = {0, 0, 0, m.theta_vel, 0, m.x_vel, 0, 0};

        // Measurement pose, obtained from measurement velocity, previous pose and duration
        mp = project_dq(pwp, mv, dur);

        // Obtaining Kalman gain
        kg = (in.P*H.transpose())*((H*in.P*(H.transpose()) + R_odom).inverse());
        gr = MatrixXd::Identity(12, 12) - kg*H;

        // Updating covariance matrix
        out.P = gr*in.P*(gr.transpose()) + kg*R_odom*(kg.transpose());
    }
    
    else
    {
        quaternion nr = {m.wo,m.xo,m.yo,m.zo};
        mp.r = nr;
        mp.d = q_mul(q_mul(in.x.d, q_conjugate(in.x.r)), nr);

        // Obtaining Kalman gain
        kg = (in.P*H.transpose())*((H*in.P*(H.transpose()) + R_imu).inverse());
        gr = MatrixXd::Identity(12, 12) - kg*H;

        // Updating covariance matrix
        out.P = gr*in.P*(gr.transpose()) + kg*R_imu*(kg.transpose());
    }

    // measurement error = conjugate of estimated pose * measured pose
    dual_quaternion m_err = dq_mul(dq_conjugate(in.x), mp);

    // Vector part of measurement error (Kalman gain correction vector)
    VectorXd kg_cv(6);
    kg_cv << m_err.r.x, m_err.r.y, m_err.r.z, m_err.d.x, m_err.d.y, m_err.d.z;

    //del x (change in state, update) = kg * (measured error - estimated error)
    VectorXd up(12);
    up.setZero();
    up = kg * kg_cv;

    // obtaining vector part of error from up
    dual_quaternion err;
    err.r.x = up(0);
    err.r.y = up(1);
    err.r.z = up(2);
    err.d.x = up(3);
    err.d.y = up(4);
    err.d.z = up(5);

    // Obtaining scalar part of error, depending on norm of rotation quaternion vector of error
    err.r.w = sqrt(1 - (err.r.x * err.r.x + err.r.y * err.r.y + err.r.z * err.r.z));
    err.d.w = -(err.r.x * err.d.x + err.r.y * err.d.y + err.r.z * err.d.z) / err.r.w;
    dq_normalize(err);

    out.x = dq_mul(in.x, err);

    // Obtaining estimated velocity
    double p_pose[6] = {0};
    double c_pose[6] = {0};

    dq_to_pose(pwp, p_pose);
    dq_to_pose(out.x, c_pose);

    // Fixing the jump in yaw value
    double cor_dif = c_pose[5] - p_pose[5];

    if (abs(cor_dif) > M_PI)
    {
        int sign = 1;
        if (cor_dif > 0)
        {
            sign = -1;
        }
        cor_dif = (2 * M_PI - abs(cor_dif)) * sign;
    }

    double est_x_vel = (c_pose[0] - p_pose[0]) / (cos(p_pose[5]) * dur);
    double est_theta_vel = (cor_dif) / dur;
    
    out.v = {0, 0, 0, est_theta_vel, 0, est_x_vel, 0, 0};

    return out;
}

int main(int argc, char **argv)
{
    // Initializing global variables
    F << MatrixXd::Zero(6, 6), -0.5 * MatrixXd::Identity(6, 6), MatrixXd::Zero(6, 6), MatrixXd::Zero(6, 6);
    Q << 1e-7 * MatrixXd::Identity(12,12);
    G << -0.5 * MatrixXd::Identity(6, 6), MatrixXd::Zero(6, 6), MatrixXd::Zero(6, 6), MatrixXd::Identity(6, 6);
    H << MatrixXd::Identity(6, 6), MatrixXd::Zero(6, 6);
    R_odom << 1e-9 * MatrixXd::Identity(6, 6);
    R_imu << 1e-9 * MatrixXd::Identity(6, 6);

    // Initializing svac objects
    svac in_p;
    svac in_c;
    in_p.x = {1,0,0,0,0,0,0,0};
    in_p.v = {0};
    in_p.P.resize(12,12);
    in_p.P << MatrixXd::Zero(12,12);

    // Initializing euler rotation array for publishing
    double era[3];

    ros::init(argc, argv, "localization");
    ros::NodeHandle n;

    // Initializing previous pose and previous time for odom callback
    p_opose[6] = {0};
    p_otime = ros::Time::now();
    ros::Subscriber sub_odom = n.subscribe("/calculated_odom", 1000, odomCallback);
    ros::Subscriber sub_imu = n.subscribe("/imu", 1000, imuCallback);

    ros::Publisher odom_pub = n.advertise<nav_msgs::Odometry>("odom", 50);

    ros::Time p_time = ros::Time::now();

    ros::Rate r(10);

    while(ros::ok())
    {

        while(!mq.empty())
        {
            measurement m = mq.front();
            mq.pop();

            if(m.time > p_time)
            {
                double dur = (m.time - p_time).toSec();
                p_time = m.time;

                in_c = predict(in_p, dur);
                in_p = correct(in_c, m, dur, in_p.x);

                // Publishing the pose
                dq_to_cartesian(in_p.x, era);

                nav_msgs::Odometry odom;

                odom.header.stamp = ros::Time::now();
                odom.header.frame_id = "true_odom";
                odom.child_frame_id = "base_link";

                odom.pose.pose.position.x = era[0];
                odom.pose.pose.position.y = era[1];
                odom.pose.pose.position.z = era[2];

                odom.pose.pose.orientation.x = in_p.x.r.x;
                odom.pose.pose.orientation.y = in_p.x.r.y;
                odom.pose.pose.orientation.z = in_p.x.r.z;
                odom.pose.pose.orientation.w = in_p.x.r.w;

                odom_pub.publish(odom);
            }
            
            else
            {
                printf("Measurement not taken.\n");
            }
        }

        r.sleep();
        ros::spinOnce();
    }

    return 0;
}