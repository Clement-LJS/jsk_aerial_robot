#include <gimbalrotor/control/gimbalrotor_controller.h>
#include <gimbalrotor/gimbalrotor_multilink_perching_navigation.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <kdl/chain.hpp>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

using namespace std;

namespace aerial_robot_control
{
  GimbalrotorController::GimbalrotorController():
    PoseLinearController()
  {
  }

  void GimbalrotorController::initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                                         boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                                         boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator,
                                         boost::shared_ptr<aerial_robot_navigation::BaseNavigator> navigator,
                                         double ctrl_loop_rate
                                         )
  {
    PoseLinearController::initialize(nh, nhp, robot_model, estimator, navigator, ctrl_loop_rate);
    gimbalrotor_robot_model_ = boost::dynamic_pointer_cast<GimbalrotorRobotModel>(robot_model);

    GimbalrotorController::rosParamInit();
    contact_navigator_ = boost::dynamic_pointer_cast<aerial_robot_navigation::GimbalrotorMultilinkPerchingNavigator>(navigator);
    ros::NodeHandle contact_nh(nh_, "controller/contact_tracking");
    contact_nh.param("enabled", contact_tracking_enabled_, false);
    if(contact_tracking_enabled_)
    {
      std::string blade_frame;
      std::vector<double> point, normal;
      if(!contact_nh.getParam("blade_frame", blade_frame) || !contact_nh.getParam("blade_point", point) ||
         !contact_nh.getParam("blade_normal", normal) || point.size() != 3 || normal.size() != 3 ||
         !contact_nh.getParam("normal_p_gain", normal_p_gain_) || !contact_nh.getParam("normal_d_gain", normal_d_gain_) ||
         !contact_nh.getParam("normal_acceleration_limit", normal_acceleration_limit_) ||
         !contact_nh.getParam("roll_d_gain", contact_roll_d_gain_))
        throw std::invalid_argument("incomplete controller/contact_tracking configuration");
      blade_point_ = Eigen::Vector3d(point[0], point[1], point[2]);
      blade_normal_ = Eigen::Vector3d(normal[0], normal[1], normal[2]);
      if(!blade_point_.allFinite() || !blade_normal_.allFinite() || blade_normal_.norm() < 1e-9 ||
         !std::isfinite(normal_p_gain_) || normal_p_gain_ <= 0 || !std::isfinite(normal_d_gain_) || normal_d_gain_ <= 0 ||
         !std::isfinite(normal_acceleration_limit_) || normal_acceleration_limit_ <= 0 ||
         !std::isfinite(contact_roll_d_gain_) || contact_roll_d_gain_ < 0 || contact_roll_d_gain_ * 1000 > INT16_MAX)
        throw std::invalid_argument("invalid controller/contact_tracking geometry or gains");
      blade_normal_.normalize();
      // The fixed URDF chain is available at initialization; no live joint FK or mount offset is needed.
      KDL::Chain chain;
      if(!robot_model_->getTree().getChain(robot_model_->getBaselinkName(), blade_frame, chain) || chain.getNrOfJoints() != 0)
        throw std::invalid_argument("contact_tracking blade_frame must have a fixed transform from the model baselink");
      KDL::Frame body_to_blade = KDL::Frame::Identity();
      for(unsigned int i = 0; i < chain.getNrOfSegments(); ++i) body_to_blade = body_to_blade * chain.getSegment(i).pose(0);
      const KDL::Vector body_point = body_to_blade * KDL::Vector(blade_point_.x(), blade_point_.y(), blade_point_.z());
      const KDL::Vector body_normal = body_to_blade.M * KDL::Vector(blade_normal_.x(), blade_normal_.y(), blade_normal_.z());
      blade_point_ = Eigen::Vector3d(body_point.x(), body_point.y(), body_point.z());
      blade_normal_ = Eigen::Vector3d(body_normal.x(), body_normal.y(), body_normal.z());
      if(!blade_point_.allFinite() || !blade_normal_.allFinite())
        throw std::invalid_argument("nonfinite contact_tracking blade transform");
      contact_tracking_pub_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("controller/contact_tracking/status", 1);
    }

    rotor_coef_ = gimbal_dof_ + 1; //number of virtual rotors in each rotor arm

    target_base_thrust_.resize(motor_num_ * rotor_coef_);
    target_full_thrust_.resize(motor_num_);
    target_gimbal_angles_.resize(motor_num_ * gimbal_dof_, 0);

    flight_cmd_pub_ = nh_.advertise<spinal::FourAxisCommand>("four_axes/command", 1);
    gimbal_control_pub_ = nh_.advertise<sensor_msgs::JointState>("gimbals_ctrl", 1);
    gimbal_state_pub_ = nh_.advertise<sensor_msgs::JointState>("joint_states", 1);
    target_vectoring_force_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("debug/target_vectoring_force", 1);
    rpy_gain_pub_ = nh_.advertise<spinal::RollPitchYawTerms>("rpy/gain", 1);
    torque_allocation_matrix_inv_pub_ = nh_.advertise<spinal::TorqueAllocationMatrixInv>("torque_allocation_matrix_inv", 1);
    gimbal_dof_pub_ = nh_.advertise<std_msgs::UInt8>("gimbal_dof", 1);
    std::string command_wrench_topic;
    nh_.param<std::string>("controller/command_wrench_topic", command_wrench_topic, "perching/roll_yaw/command_wrench_estimate");
    command_wrench_pub_ = nh_.advertise<geometry_msgs::WrenchStamped>(command_wrench_topic, 1);
  }

  void GimbalrotorController::reset()
  {
    updateContactGains(false);
    PoseLinearController::reset();
    command_wrench_stamp_ = 0;
    command_history_.clear();
    contact_status_stamp_ = 0;
    attitude_gains_.motors.clear(); // Startup/reset must resend even unchanged gains.
    setAttitudeGains();
  }

  void GimbalrotorController::rosParamInit()
  {
    ros::NodeHandle control_nh(nh_, "controller");
    getParam<int>(control_nh, "gimbal_dof", gimbal_dof_, 1);
    getParam<bool>(control_nh, "gimbal_calc_in_fc", gimbal_calc_in_fc_, true);
    getParam<bool>(control_nh, "hovering_approximate", hovering_approximate_, false);
    getParam<bool>(control_nh, "underactuate", underactuate_, false);
  }

  bool GimbalrotorController::update()
  {
    auto perching = boost::dynamic_pointer_cast<aerial_robot_navigation::GimbalrotorPerchingNavigator>(navigator_);
    std::unique_lock<std::recursive_mutex> reference_lock;
    if(perching) reference_lock = std::unique_lock<std::recursive_mutex>(perching->perchingStateMutex());
    sendGimbalCommand();
    if(gimbal_calc_in_fc_){
      std_msgs::UInt8 msg;
      msg.data = gimbal_dof_;
      gimbal_dof_pub_.publish(msg);
    }

    return PoseLinearController::update();
  }

  void GimbalrotorController::preparePerchingReference()
  {
    // ControlBase has admitted this cycle; navigation commits one body/joint pair
    // before the ordinary PID reads its target. No perched output on skipped cycles.
    auto perching = boost::dynamic_pointer_cast<aerial_robot_navigation::GimbalrotorPerchingNavigator>(navigator_);
    if(perching) perching->applyPerchingReference(0, 0, 0);
  }

  void GimbalrotorController::controlCore()
  {
    preparePerchingReference();
    // A clock rewind must not integrate the ordinary PID backwards.
    const double now = ros::Time::now().toSec();
    if(now < control_timestamp_) { control_timestamp_ = now; command_wrench_stamp_ = 0; command_history_.clear(); }
    const auto session = contact_navigator_ ? contact_navigator_->perchingSession() :
        perching_geometry::Session{perching_geometry::Mode::DISABLED, ros::Time()};
    const bool contact = contact_tracking_enabled_ && contact_navigator_ && !underactuate_ && gimbal_calc_in_fc_ &&
        robot_model_->initialized() && session.mode != perching_geometry::Mode::DISABLED && !session.lock_stamp.isZero() &&
        navigator_->getNaviState() == aerial_robot_navigation::HOVER_STATE && !navigator_->getForceLandingFlag();
    updateContactGains(contact);
    setAttitudeGains();
    PoseLinearController::controlCore();
    tf::Matrix3x3 uav_rot = estimator_->getOrientation(Frame::COG, estimate_mode_);
    tf::Vector3 target_acc_w(pid_controllers_.at(X).result(),
                             pid_controllers_.at(Y).result(),
                             pid_controllers_.at(Z).result());
    if(contact_tracking_enabled_)
    {
      bool limited = false;
      double error = std::numeric_limits<double>::quiet_NaN(), error_rate = error, normal_angle = error;
      double normal_raw = error, normal_selected = error;
      std::string reason = "outside locked multilink hardware hover";
      const bool applied = [&]()
      {
        if(!contact_tracking_active_) return false;
        Eigen::Isometry3d desired;
        Eigen::Vector3d desired_velocity, desired_omega;
        reason = "unusable perching feedback";
        if(!contact_navigator_->motionFeedbackValid()) return false;
        reason = "no accepted body reference";
        if(!contact_navigator_->bodyReference(desired, desired_velocity, desired_omega)) return false;
        Eigen::Vector3d position, velocity, omega;
        Eigen::Matrix3d rotation;
        tf::vectorTFToEigen(estimator_->getPos(Frame::BASELINK, estimate_mode_), position);
        tf::vectorTFToEigen(estimator_->getVel(Frame::BASELINK, estimate_mode_), velocity);
        tf::matrixTFToEigen(estimator_->getOrientation(Frame::BASELINK, estimate_mode_), rotation);
        tf::vectorTFToEigen(estimator_->getAngularVel(Frame::BASELINK, estimate_mode_), omega);
        // BASELINK linear velocity is world-expressed; its gyro is body-expressed.
        omega = (rotation * omega).eval();
        reason = "nonfinite body/reference feedback";
        if(!position.allFinite() || !velocity.allFinite() || !omega.allFinite() || !rotation.allFinite() ||
           !desired.matrix().allFinite() || !desired_velocity.allFinite() || !desired_omega.allFinite()) return false;
        const Eigen::Vector3d arm = rotation * blade_point_, desired_arm = desired.linear() * blade_point_;
        const Eigen::Vector3d normal = rotation * blade_normal_, desired_normal = desired.linear() * blade_normal_;
        const Eigen::Vector3d displacement = position + arm - desired.translation() - desired_arm;
        const Eigen::Vector3d relative_velocity = velocity + omega.cross(arm) - desired_velocity - desired_omega.cross(desired_arm);
        error = desired_normal.dot(displacement);
        error_rate = desired_normal.dot(relative_velocity) + desired_omega.cross(desired_normal).dot(displacement);
        normal_angle = std::atan2(normal.cross(desired_normal).norm(), std::clamp(normal.dot(desired_normal), -1.0, 1.0));
        Eigen::Vector2d horizontal = desired_normal.head<2>();
        const double authority = horizontal.norm();
        reason = "unavailable horizontal plane-normal authority";
        if(authority <= 1e-3) return false;
        horizontal /= authority;
        normal_raw = (-normal_p_gain_ * error - normal_d_gain_ * error_rate) / authority;
        const Eigen::Vector2d original(target_acc_w.x(), target_acc_w.y());
        const Eigen::Vector2d holding(pid_controllers_.at(X).getITerm() + target_acc_.x(),
                                      pid_controllers_.at(Y).getITerm() + target_acc_.y());
        reason = "horizontal controller is not in position mode";
        if(navigator_->getXyControlMode() != aerial_robot_navigation::POS_CONTROL_MODE) return false;
        reason = "nonfinite normal acceleration or holding command";
        if(!std::isfinite(normal_raw) || !original.allFinite() || !holding.allFinite()) return false;
        normal_selected = std::clamp(normal_raw, -normal_acceleration_limit_, normal_acceleration_limit_);
        limited = normal_selected != normal_raw;
        // Replace normal P/D; keep limited tangential output and normal I/feedforward once.
        const Eigen::Vector2d selected = original + horizontal * (horizontal.dot(holding - original) + normal_selected);
        target_acc_w.setX(std::clamp(selected.x(), -pid_controllers_.at(X).getLimitSum(), pid_controllers_.at(X).getLimitSum()));
        target_acc_w.setY(std::clamp(selected.y(), -pid_controllers_.at(Y).getLimitSum(), pid_controllers_.at(Y).getLimitSum()));
        reason = "blade-normal feedback applied";
        return true;
      }();
      // P/I/D fields remain the underlying CoG PID terms; totals include the blade-normal replacement.
      pid_msg_.x.total.at(0) = target_acc_w.x();
      pid_msg_.y.total.at(0) = target_acc_w.y();
      if(contact_status_stamp_ == 0 || now < contact_status_stamp_ || now - contact_status_stamp_ >= .1)
      {
        diagnostic_msgs::DiagnosticArray array;
        array.header.stamp = ros::Time::now();
        diagnostic_msgs::DiagnosticStatus status;
        status.name = nh_.getNamespace() + "/controller/contact_tracking";
        status.level = contact_tracking_active_ && !applied ? diagnostic_msgs::DiagnosticStatus::WARN : diagnostic_msgs::DiagnosticStatus::OK;
        status.message = reason;
        auto value = [&](const std::string& key, auto data)
        {
          diagnostic_msgs::KeyValue item;
          item.key = key;
          std::ostringstream text; text << std::setprecision(17) << data; item.value = text.str();
          status.values.push_back(item);
        };
        value("contact_gain_mode_active", contact_tracking_active_); value("blade_feedback_applied", applied);
        value("fallback_reason", applied ? "none" : reason); value("normal_position_error_m", error);
        value("normal_velocity_error_m_s", error_rate); value("blade_normal_angle_rad", normal_angle);
        value("normal_acceleration_raw_m_s2", normal_raw); value("normal_acceleration_selected_m_s2", normal_selected);
        value("selected_acceleration_world_x_m_s2", target_acc_w.x()); value("selected_acceleration_world_y_m_s2", target_acc_w.y());
        value("effective_roll_d_gain", pid_controllers_.at(ROLL).getDGain()); value("normal_dynamic_limited", limited);
        value("pid_component_meaning", "original CoG PID terms; X/Y total is the selected command");
        array.status.push_back(status);
        contact_tracking_pub_.publish(array);
        contact_status_stamp_ = now;
      }
    }
    tf::Vector3 target_acc_dash = (tf::Matrix3x3(tf::createQuaternionFromYaw(rpy_.z()))).inverse() * target_acc_w;
    tf::Vector3 target_acc_cog = uav_rot.inverse() * target_acc_w;
    Eigen::VectorXd target_wrench_acc_cog = Eigen::VectorXd::Zero(6);

    if(underactuate_) target_wrench_acc_cog.head(3) = Eigen::Vector3d(target_acc_dash.x(), target_acc_dash.y(), target_acc_dash.z());
    else target_wrench_acc_cog.head(3) = Eigen::Vector3d(target_acc_cog.x(), target_acc_cog.y(), target_acc_cog.z());

    double target_ang_acc_x = pid_controllers_.at(ROLL).result();
    double target_ang_acc_y = pid_controllers_.at(PITCH).result();
    double target_ang_acc_z = pid_controllers_.at(YAW).result();
    // Include Spinal's CoG yaw-rate feedback when the ROS PID delegates it.
    if(gimbal_calc_in_fc_ && !need_yaw_d_control_)
      target_ang_acc_z -= pid_controllers_.at(YAW).getDGain() * omega_.z();
    Eigen::Matrix3d inertia = gimbalrotor_robot_model_->getInertia<Eigen::Matrix3d>();
    Eigen::Vector3d omega;
    tf::vectorTFToEigen(omega_, omega);
    Eigen::Vector3d gyro = omega.cross(inertia * omega);

    if(gimbal_calc_in_fc_)
      target_wrench_acc_cog.tail(3) = Eigen::Vector3d(target_ang_acc_x, target_ang_acc_y, target_ang_acc_z);
    else
      target_wrench_acc_cog.tail(3) = Eigen::Vector3d(target_ang_acc_x, target_ang_acc_y, target_ang_acc_z) + gyro;

    pid_msg_.roll.total.at(0) = target_ang_acc_x;
    pid_msg_.roll.p_term.at(0) = pid_controllers_.at(ROLL).getPTerm();
    pid_msg_.roll.i_term.at(0) = pid_controllers_.at(ROLL).getITerm();
    pid_msg_.roll.d_term.at(0) = pid_controllers_.at(ROLL).getDTerm();
    pid_msg_.roll.target_p = target_rpy_.x();
    pid_msg_.roll.err_p = pid_controllers_.at(ROLL).getErrP();
    pid_msg_.roll.target_d = target_omega_.x();
    pid_msg_.roll.err_d = pid_controllers_.at(ROLL).getErrD();
    pid_msg_.pitch.total.at(0) = target_ang_acc_y;
    pid_msg_.pitch.p_term.at(0) = pid_controllers_.at(PITCH).getPTerm();
    pid_msg_.pitch.i_term.at(0) = pid_controllers_.at(PITCH).getITerm();
    pid_msg_.pitch.d_term.at(0) = pid_controllers_.at(PITCH).getDTerm();
    pid_msg_.pitch.target_p = target_rpy_.y();
    pid_msg_.pitch.err_p = pid_controllers_.at(PITCH).getErrP();
    pid_msg_.pitch.target_d = target_omega_.y();
    pid_msg_.pitch.err_d = pid_controllers_.at(PITCH).getErrD();

    // FC-side fully actuated command estimate, in world axes about the CoG.
    // This is not measured/effective Spinal output; gyro is included once.
    if(!underactuate_ && gimbal_calc_in_fc_)
    {
      Eigen::Matrix3d rotation;
      tf::matrixTFToEigen(uav_rot, rotation);
      const Eigen::Vector3d force = rotation * (robot_model_->getMass() * target_wrench_acc_cog.head<3>());
      const Eigen::Vector3d torque = rotation * (inertia * target_wrench_acc_cog.tail<3>() + gyro);
      const double stamp = estimator_->getImuLatestTimeStamp();
      if(force.allFinite() && torque.allFinite() && std::isfinite(stamp) && stamp > command_wrench_stamp_)
      {
        CommandSample command;
        command.stamp = stamp;
        command.receipt = ros::SteadyTime::now().toSec();
        command.wrench << force, torque;
        command_history_.push_back(command);
        while(command_history_.size() > 64) command_history_.pop_front();
        geometry_msgs::WrenchStamped msg;
        msg.header.stamp.fromSec(stamp);
        msg.header.frame_id = "world";
        msg.wrench.force.x = force.x(); msg.wrench.force.y = force.y(); msg.wrench.force.z = force.z();
        msg.wrench.torque.x = torque.x(); msg.wrench.torque.y = torque.y(); msg.wrench.torque.z = torque.z();
        command_wrench_pub_.publish(msg);
        command_wrench_stamp_ = stamp;
      }
    }
    allocateWrench(target_wrench_acc_cog);
  }

  void GimbalrotorController::allocateWrench(Eigen::VectorXd target_wrench_acc_cog)
  {
    setTargetWrenchAccCog(target_wrench_acc_cog);
    const Eigen::Matrix3d inertia = gimbalrotor_robot_model_->getInertia<Eigen::Matrix3d>();
    const tf::Vector3 target_acc_dash(target_wrench_acc_cog[0], target_wrench_acc_cog[1], target_wrench_acc_cog[2]);
    Eigen::MatrixXd full_q_mat = Eigen::MatrixXd::Zero(6, 3 * motor_num_);

    double mass_inv = 1 / gimbalrotor_robot_model_->getMass();

    Eigen::Matrix3d inertia_inv = inertia.inverse();

    std::vector<Eigen::Vector3d> rotors_origin_from_cog = gimbalrotor_robot_model_->getRotorsOriginFromCog<Eigen::Vector3d>();
    const auto& rotor_direction = gimbalrotor_robot_model_->getRotorDirection();
    const double m_f_rate = gimbalrotor_robot_model_->getMFRate();

    Eigen::MatrixXd wrench_map = Eigen::MatrixXd::Zero(6, 3);
    wrench_map.block(0, 0, 3, 3) =  Eigen::MatrixXd::Identity(3, 3);
    int last_col = 0;

    /* calculate normal allocation */
    for(int i = 0; i < motor_num_; i++){
      wrench_map.block(3, 0, 3, 3) = aerial_robot_model::skew(rotors_origin_from_cog.at(i)) + rotor_direction.at(i + 1) * m_f_rate * Eigen::Matrix3d::Identity();
      full_q_mat.middleCols(last_col, 3) = wrench_map;
      last_col += 3;
    }

    full_q_mat.topRows(3) = mass_inv * full_q_mat.topRows(3);
    full_q_mat.bottomRows(3) = inertia_inv * full_q_mat.bottomRows(3);

    /* calculate masked rotation matrix */
    std::vector<KDL::Rotation> thrust_coords_rot = gimbalrotor_robot_model_->getThrustCoordRot<KDL::Rotation>();
    std::vector<Eigen::MatrixXd> masked_rot;
    for(int i = 0; i < motor_num_; i++){
      tf::Quaternion r;  tf::quaternionKDLToTF(thrust_coords_rot.at(i), r);
      Eigen::Matrix3d conv_cog_from_thrust; tf::matrixTFToEigen(tf::Matrix3x3(r),conv_cog_from_thrust);
      if(gimbal_dof_ == 1)
        {
          Eigen::MatrixXd mask(3, 2);
          mask << 0, 0, 1, 0, 0, 1;
          masked_rot.push_back(conv_cog_from_thrust * mask);
        }
      else if(gimbal_dof_ == 2)
        {
          Eigen::MatrixXd mask = Eigen::Matrix3d::Identity();
          masked_rot.push_back(conv_cog_from_thrust * mask);
        }
    }

    /* mask integrated allocation */
    Eigen::MatrixXd integrated_rot = Eigen::MatrixXd::Zero(3 * motor_num_, rotor_coef_ * motor_num_);
    Eigen::MatrixXd integrated_map = Eigen::MatrixXd::Zero(6, (gimbal_dof_ + 1) * motor_num_);
    for(int i = 0; i< motor_num_; i++){
      integrated_rot.block(3*i, rotor_coef_*i, 3, rotor_coef_) = masked_rot[i];
    }
    integrated_map = full_q_mat * integrated_rot;

    /* extract controlled axis  */
    if(underactuate_)
      {
        target_wrench_acc_cog = target_wrench_acc_cog.tail(4);  // z, roll, pitch, yaw
        integrated_map = integrated_map.bottomRows(4);          // z, roll, pitch, yaw
      }

    /* vectoring force mapping */
    Eigen::MatrixXd integrated_map_inv = aerial_robot_model::pseudoinverse(integrated_map);
    integrated_map_inv_trans_ = integrated_map_inv.leftCols(underactuate_ ? 1 : 3);
    integrated_map_inv_rot_ = integrated_map_inv.rightCols(3);
    if(underactuate_)
      target_vectoring_f_trans_ = integrated_map_inv_trans_ * target_wrench_acc_cog(0);
    else
      target_vectoring_f_trans_ = integrated_map_inv_trans_ * target_wrench_acc_cog.topRows(3);
    target_vectoring_f_rot_ = integrated_map_inv_rot_ * target_wrench_acc_cog.bottomRows(3); //debug
    last_col = 0;

    /* under actuated axis  */
    if(underactuate_)
      {
        if(hovering_approximate_)
          {
            target_roll_ = -target_acc_dash.y() / aerial_robot_estimation::G;
            target_pitch_ = target_acc_dash.x() / aerial_robot_estimation::G;
            navigator_->setTargetRoll(target_roll_);
            navigator_->setTargetPitch(target_pitch_);
          }
        else
          {
            target_roll_ = atan2(-target_acc_dash.y(), sqrt(target_acc_dash.x() * target_acc_dash.x() + target_acc_dash.z() * target_acc_dash.z()));
            target_pitch_ = atan2(target_acc_dash.x(), target_acc_dash.z());
            navigator_->setTargetRoll(target_roll_);
            navigator_->setTargetPitch(target_pitch_);
          }
      }

    /*  calculate target base thrust (considering only translational components)*/
    for(int i = 0; i < motor_num_; i++){
      Eigen::VectorXd f_i = target_vectoring_f_trans_.segment(last_col, rotor_coef_);
      if(gimbal_dof_ == 1)
        {
          target_base_thrust_.at(rotor_coef_ * i) = f_i[0];
          target_base_thrust_.at(rotor_coef_ * i+1) = f_i[1];
        }else if(gimbal_dof_ == 2){
          target_base_thrust_.at(rotor_coef_ * i) = f_i[0];
          target_base_thrust_.at(rotor_coef_ * i+1) = f_i[1];
          target_base_thrust_.at(rotor_coef_ * i+2) = f_i[2];
        }
      last_col += rotor_coef_;
    }
    double yaw_command = pid_controllers_.at(YAW).result();
    double max_yaw_scale = std::max(0.0, integrated_map_inv_rot_.col(2).maxCoeff());
    if(gimbal_calc_in_fc_)
    {
      // Spinal normalizes across all virtual rows of the quantized allocation map.
      max_yaw_scale = static_cast<int16_t>(max_yaw_scale * 1000) * 0.001;
      // Cancel only its measured-rate addition; retain the limited ROS result and feedforward.
      if(need_yaw_d_control_) yaw_command += pid_controllers_.at(YAW).getDGain() * omega_.z();
    }
    candidate_yaw_term_ = yaw_command * max_yaw_scale;

    /* calculate target full thrusts and gimbal angles (considering full components)*/
    last_col = 0;
    for(int i = 0; i < motor_num_; i++){
      Eigen::VectorXd f_i_integrated = target_vectoring_f_rot_.segment(last_col, rotor_coef_) + target_vectoring_f_trans_.segment(last_col, rotor_coef_);
      target_full_thrust_.at(i) = f_i_integrated.norm();
      if(gimbal_dof_ == 1)
        {
          target_gimbal_angles_.at(i) = atan2(-f_i_integrated[0], f_i_integrated[1]);
        }
      else if(gimbal_dof_ == 2)
        {
          if(f_i_integrated[0] == 0 || f_i_integrated[2] == 0) continue;

          double gimbal_roll = atan2(-f_i_integrated[1], f_i_integrated[2]);
          double gimbal_pitch = atan2(f_i_integrated[0], -f_i_integrated[1] * sin(gimbal_roll) + f_i_integrated[2]* cos(gimbal_roll));
          target_gimbal_angles_.at(2 * i) = gimbal_roll;
          target_gimbal_angles_.at(2 * i + 1) = gimbal_pitch;
        }
      last_col += rotor_coef_;
    }
  }

  void GimbalrotorController::sendCmd()
  {
    PoseLinearController::sendCmd();

    sendFourAxisCommand();

    if(gimbal_calc_in_fc_){
      sendTorqueAllocationMatrixInv();
    }
    else
      {
        sensor_msgs::JointState gimbal_control_msg;
        gimbal_control_msg.header.stamp = ros::Time::now();
        for(int i = 0; i < motor_num_; i++){
          if(gimbal_dof_ == 1)
            {
              gimbal_control_msg.position.push_back(target_gimbal_angles_.at(i));
            }
          else if(gimbal_dof_ == 2)
            {
              gimbal_control_msg.position.push_back(target_gimbal_angles_.at(2*i));
              gimbal_control_msg.position.push_back(target_gimbal_angles_.at(2*i + 1));
            }
        }
        gimbal_control_pub_.publish(gimbal_control_msg);
        
        std_msgs::Float32MultiArray target_vectoring_force_msg;
        target_vectoring_f_ = target_vectoring_f_trans_ + target_vectoring_f_rot_;
        for(int i = 0; i < target_vectoring_f_.size(); i++){
          target_vectoring_force_msg.data.push_back(target_vectoring_f_(i));
        }
        target_vectoring_force_pub_.publish(target_vectoring_force_msg);
        
      }
  }

  void GimbalrotorController::sendFourAxisCommand()
  {
    spinal::FourAxisCommand flight_command_data;

    flight_command_data.angles[0] = target_roll_;
    flight_command_data.angles[1] = target_pitch_;

    if(gimbal_calc_in_fc_){
      flight_command_data.base_thrust = target_base_thrust_;
      flight_command_data.angles[2] = candidate_yaw_term_;
    }
    else
      {
        flight_command_data.base_thrust = target_full_thrust_;
      }

    flight_cmd_pub_.publish(flight_command_data);
  }

  void GimbalrotorController::sendGimbalCommand()
  {
    sensor_msgs::JointState gimbal_state_msg;
    gimbal_state_msg.header.stamp = ros::Time::now();
    for(int i = 0; i < motor_num_; i++){
      if(gimbal_dof_ == 1)
        {
          gimbal_state_msg.position.push_back(target_gimbal_angles_.at(i));
          std::string gimbal_name = "gimbal" + std::to_string(i+1);
          gimbal_state_msg.name.push_back(gimbal_name);
        }
      else if(gimbal_dof_ == 2)
      {
        gimbal_state_msg.position.push_back(target_gimbal_angles_.at(2*i));
        gimbal_state_msg.position.push_back(target_gimbal_angles_.at(2*i+1));
        std::string gimbal_roll_name = "gimbal" + std::to_string(i+1) + "_roll";
        std::string gimbal_pitch_name = "gimbal" + std::to_string(i+1) + "_pitch";
        gimbal_state_msg.name.push_back(gimbal_roll_name);
        gimbal_state_msg.name.push_back(gimbal_pitch_name);
      }
    }
    // gimbal_state_pub_.publish(gimbal_state_msg);

  }

  void GimbalrotorController::sendTorqueAllocationMatrixInv()
  {
    spinal::TorqueAllocationMatrixInv torque_allocation_matrix_inv_msg;
    torque_allocation_matrix_inv_msg.rows.resize(motor_num_ * rotor_coef_);
    Eigen::MatrixXd torque_allocation_matrix_inv = integrated_map_inv_rot_;
    if (torque_allocation_matrix_inv.cwiseAbs().maxCoeff() > INT16_MAX * 0.001f)
      ROS_ERROR("Torque Allocation Matrix overflow");
    for (unsigned int i = 0; i < motor_num_* rotor_coef_; i++)
      {
        torque_allocation_matrix_inv_msg.rows.at(i).x = torque_allocation_matrix_inv(i,0) * 1000;
        torque_allocation_matrix_inv_msg.rows.at(i).y = torque_allocation_matrix_inv(i,1) * 1000;
        torque_allocation_matrix_inv_msg.rows.at(i).z = torque_allocation_matrix_inv(i,2) * 1000;
      }
    torque_allocation_matrix_inv_pub_.publish(torque_allocation_matrix_inv_msg);
  }

  void GimbalrotorController::updateContactGains(bool active)
  {
    auto& roll = pid_controllers_.at(ROLL);
    // Runtime edits affect the active mode; contact edits must not replace saved flight tuning.
    if(contact_tracking_active_) contact_roll_d_gain_ = roll.getDGain();
    if(active == contact_tracking_active_) return;
    if(active)
    {
      flight_roll_d_gain_ = roll.getDGain();
      roll.setDGain(contact_roll_d_gain_);
    }
    else roll.setDGain(flight_roll_d_gain_);
    contact_tracking_active_ = active;
  }

  void GimbalrotorController::setAttitudeGains()
  {
    spinal::RollPitchYawTerms rpy_gain_msg; //for rosserial
    /* to flight controller via rosserial scaling by 1000 */
    rpy_gain_msg.motors.resize(1);
    rpy_gain_msg.motors.at(0).roll_p = pid_controllers_.at(ROLL).getPGain() * 1000;
    rpy_gain_msg.motors.at(0).roll_i = pid_controllers_.at(ROLL).getIGain() * 1000;
    rpy_gain_msg.motors.at(0).roll_d = pid_controllers_.at(ROLL).getDGain() * 1000;
    rpy_gain_msg.motors.at(0).pitch_p = pid_controllers_.at(PITCH).getPGain() * 1000;
    rpy_gain_msg.motors.at(0).pitch_i = pid_controllers_.at(PITCH).getIGain() * 1000;
    rpy_gain_msg.motors.at(0).pitch_d = pid_controllers_.at(PITCH).getDGain() * 1000;
    rpy_gain_msg.motors.at(0).yaw_d = pid_controllers_.at(YAW).getDGain() * 1000;
    if(rpy_gain_msg.motors == attitude_gains_.motors) return;
    rpy_gain_pub_.publish(rpy_gain_msg);
    attitude_gains_ = rpy_gain_msg;
  }
} //namespace aerial_robot_controller



/* plugin registration */
#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(aerial_robot_control::GimbalrotorController, aerial_robot_control::ControlBase);
