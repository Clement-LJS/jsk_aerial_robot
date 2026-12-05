// -*- mode: c++ -*-

#pragma once

#include <numeric>
#include <deque>
#include <aerial_robot_control/control/base/pose_linear_controller.h>
#include <aerial_robot_control/control/fully_actuated_controller.h>
#include <aerial_robot_estimation/state_estimation.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/UInt32.h>
#include <geometry_msgs/WrenchStamped.h>
#include <spinal/RollPitchYawTerms.h>
#include <gimbalrotor/model/gimbalrotor_robot_model.h>

namespace aerial_robot_navigation { class GimbalrotorMultilinkPerchingNavigator; }

namespace aerial_robot_control
{
  class GimbalrotorController: public PoseLinearController
  {
  public:
    GimbalrotorController();
    ~GimbalrotorController() = default;

    void initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                    boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                    boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator,
                    boost::shared_ptr<aerial_robot_navigation::BaseNavigator> navigator,
                    double ctrl_loop_rate
                    ) override;

  private:
    ros::Publisher flight_cmd_pub_;
    ros::Publisher gimbal_control_pub_;
    ros::Publisher gimbal_state_pub_;
    ros::Publisher target_vectoring_force_pub_;
    ros::Publisher command_wrench_pub_;
    double command_wrench_stamp_ = 0;
    ros::Publisher rpy_gain_pub_; //for spinal
    ros::Publisher torque_allocation_matrix_inv_pub_; //for spinal
    ros::Publisher gimbal_dof_pub_; //for spinal

    boost::shared_ptr<GimbalrotorRobotModel> gimbalrotor_robot_model_;
    std::vector<float> target_base_thrust_;
    std::vector<float> target_full_thrust_;
    std::vector<double> target_gimbal_angles_;
    bool hovering_approximate_;
    Eigen::VectorXd target_vectoring_f_;
    Eigen::VectorXd target_vectoring_f_trans_;
    Eigen::VectorXd target_vectoring_f_rot_;
    Eigen::MatrixXd integrated_map_inv_trans_;
    Eigen::MatrixXd integrated_map_inv_rot_;
    double candidate_yaw_term_;
    int gimbal_dof_;
    int rotor_coef_;
    bool gimbal_calc_in_fc_;
    bool underactuate_;
    double target_roll_ = 0.0, target_pitch_ = 0.0;
    boost::shared_ptr<aerial_robot_navigation::GimbalrotorMultilinkPerchingNavigator> contact_navigator_;
    bool contact_tracking_enabled_ = false, contact_tracking_active_ = false;
    Eigen::Vector3d blade_point_ = Eigen::Vector3d::Zero(), blade_normal_ = Eigen::Vector3d::Zero();
    double normal_p_gain_ = 0, normal_d_gain_ = 0, normal_acceleration_limit_ = 0;
    double contact_roll_d_gain_ = 0, flight_roll_d_gain_ = 0;
    spinal::RollPitchYawTerms attitude_gains_;
    ros::Publisher contact_tracking_pub_;
    double contact_status_stamp_ = 0;

  protected:
    struct CommandSample
    {
      double stamp = 0, receipt = 0;
      Eigen::Matrix<double, 6, 1> wrench = Eigen::Matrix<double, 6, 1>::Zero();
    };
    std::deque<CommandSample> command_history_;
    virtual void rosParamInit();
    void reset() override;
    void controlCore() override;
    virtual void preparePerchingReference();
    void allocateWrench(Eigen::VectorXd target_wrench_acc_cog);

  private:
    bool update() override;
    void sendCmd() override;
    void sendFourAxisCommand();
    void sendGimbalCommand();
    void sendTorqueAllocationMatrixInv();
    void setAttitudeGains();
    void updateContactGains(bool active);

  };
};
