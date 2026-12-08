#ifndef MASTER_NODE_CPP
#define MASTER_NODE_CPP

#include "master_node.hpp"

#include <algorithm>
#include <cmath>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MasterNode>());
    rclcpp::shutdown();
    return 0;
}

MasterNode::MasterNode():
    Node("master_node")
{
    _errorCodeLatch.fill(arcus_msgs::msg::ErrorCode::OK);
    _lastPublishedErrorCode.fill(arcus_msgs::msg::ErrorCode::OK);

    _priorityController = this->declare_parameter<int>("priority_controller", 0);
    _prioritySafetyOverride = this->declare_parameter<int>("priority_safety_override", 1);
    _priorityPurePursuit = this->declare_parameter<int>("priority_pure_pursuit", 2);
    _priorityDisparity = this->declare_parameter<int>("priority_disparity", 3);

    _disparityDriveTopic = this->declare_parameter<std::string>("disparity_drive_topic", DEFAULT_DISPARITY_DRIVE_TOPIC);
    _controllerDriveTopic = this->declare_parameter<std::string>("controller_drive_topic", DEFAULT_CONTROLLER_DRIVE_TOPIC);
    _safetyDriveTopic = this->declare_parameter<std::string>("safety_drive_topic", DEFAULT_SAFETY_DRIVE_TOPIC);
    _purePursuitDriveTopic = this->declare_parameter<std::string>("pure_pursuit_drive_topic", DEFAULT_PURE_PURSUIT_DRIVE_TOPIC);
    _sysidDriveTopic = this->declare_parameter<std::string>("sysid_drive_topic", DEFAULT_SYSID_DRIVE_TOPIC);
    _driveFrameId = this->declare_parameter<std::string>("drive_frame_id", DEFAULT_DRIVE_FRAME_ID);
    _driveTopic = this->declare_parameter<std::string>("drive_topic", DEFAULT_DRIVE_TOPIC);
    _deadmanTopic = this->declare_parameter<std::string>("deadman_topic", DEFAULT_DEADMAN_TOPIC);
    _nodeErrorTopic = this->declare_parameter<std::string>("node_error_topic", DEFAULT_NODE_ERROR_TOPIC);
    _masterErrorTopic = this->declare_parameter<std::string>("master_error_topic", DEFAULT_MASTER_ERROR_TOPIC);
    _speedLimitTopic = this->declare_parameter<std::string>("speed_limit_topic", DEFAULT_SPEED_LIMIT_TOPIC);
    _forceAlgoTopic = this->declare_parameter<std::string>("force_algo_topic", DEFAULT_FORCE_ALGO_TOPIC);
    _trajectoryRiskTopic = this->declare_parameter<std::string>("trajectory_risk_topic", DEFAULT_TRAJECTORY_RISK_TOPIC);
    _sectionOverrideTimeoutMs = this->declare_parameter<int>("section_override_timeout_ms", 500);
    _nodeOnlineTimeoutMs = this->declare_parameter<int>("node_online_timeout_ms", 1000);
    _disparityCooldownMs = this->declare_parameter<int>("disparity_cooldown_ms", 500);
    _globalLocalizationRetryMs = this->declare_parameter<int>("global_localization_retry_ms", 1500);
    _globalLocalizationService
        = this->declare_parameter<std::string>("global_localization_service", DEFAULT_GLOBAL_LOCALIZATION_SERVICE);
    MAX_ACCEPTED_RISK = this->declare_parameter<double>("max_accepted_risk", 0.1);
    MIN_ACCEPTED_LOCALIZATION_SCORE = this->declare_parameter<double>("min_accepted_localization_score", 70.0);
    MIN_LOW_LOCALIZATION_SCORES = this->declare_parameter<int>("min_low_localization_scores", 5);

    if (_sectionOverrideTimeoutMs < 0)
    {
        RCLCPP_WARN(this->get_logger(), "section_override_timeout_ms must be >= 0, forcing to 0");
        _sectionOverrideTimeoutMs = 0;
    }

    if (_nodeOnlineTimeoutMs < 0)
    {
        RCLCPP_WARN(this->get_logger(), "node_online_timeout_ms must be >= 0, forcing to 0");
        _nodeOnlineTimeoutMs = 0;
    }

    _mainLoopTimer = this->create_wall_timer(std::chrono::milliseconds(20), std::bind(&MasterNode::mainLoop, this));

    error_listener_ = this->create_subscription<arcus_msgs::msg::ErrorCode>(
        _nodeErrorTopic,
        10,
        std::bind(&MasterNode::errorCodeCallback, this, std::placeholders::_1));

    error_publisher_ = this->create_publisher<arcus_msgs::msg::ErrorCode>(_masterErrorTopic, 10);

    _drivePublisher = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(_driveTopic, 10);

    _masterHeartbeatPublisher = this->create_publisher<std_msgs::msg::Bool>(_masterHeartbeatTopic, 10);

    _disparityDriveSubscriber = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        _disparityDriveTopic,
        10,
        std::bind(&MasterNode::disparityDriveCallback, this, std::placeholders::_1));

    _safetyDriveSubscriber = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        _safetyDriveTopic,
        10,
        std::bind(&MasterNode::safetyDriveCallback, this, std::placeholders::_1));

    _purePursuitDriveSubscriber = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        _purePursuitDriveTopic,
        10,
        std::bind(&MasterNode::purePursuitDriveCallback, this, std::placeholders::_1));

    _controllerDriveSubscriber = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        _controllerDriveTopic,
        10,
        std::bind(&MasterNode::controllerDriveCallback, this, std::placeholders::_1));

    _sysidDriveSubscriber = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        _sysidDriveTopic,
        10,
        std::bind(&MasterNode::sysidDriveCallback, this, std::placeholders::_1));

    _deadmanSubscriber
        = this->create_subscription<std_msgs::msg::Bool>(_deadmanTopic,
                                                         10,
                                                         std::bind(&MasterNode::deadmanCallback, this, std::placeholders::_1));

    _speedLimitSubscriber = this->create_subscription<std_msgs::msg::Float64>(
        _speedLimitTopic,
        10,
        std::bind(&MasterNode::speedLimitCallback, this, std::placeholders::_1));

    _forceAlgoSubscriber = this->create_subscription<std_msgs::msg::String>(
        _forceAlgoTopic,
        10,
        std::bind(&MasterNode::forceAlgoCallback, this, std::placeholders::_1));

    _trajectoryRiskSubscriber = this->create_subscription<std_msgs::msg::Float32>(
        _trajectoryRiskTopic,
        10,
        std::bind(&MasterNode::trajectoryRiskCallback, this, std::placeholders::_1));
    
    _localizationScoreSubscriber = this->create_subscription<std_msgs::msg::Float32>(
        _localizationScoreTopic,
        10,
        std::bind(&MasterNode::localizationScoreCallback, this, std::placeholders::_1));

    global_localization_client_ = this->create_client<std_srvs::srv::Empty>(_globalLocalizationService);

    this->initParamCallbackHandle();
}

void MasterNode::errorCodeCallback(const arcus_msgs::msg::ErrorCode::SharedPtr msg)
{
    if (msg->source >= SOURCE_COUNT)
    {
        RCLCPP_ERROR(this->get_logger(), "Received error code from invalid source: %d", msg->source);
        return;
    }

    // Use local receive time so online tracking is immune to clock skew between nodes.
    this->_lastHeartbeatNs[msg->source] = static_cast<uint64_t>(this->now().nanoseconds());
    this->_nodeOnline[msg->source] = msg->error_code != arcus_msgs::msg::ErrorCode::OFFLINE;

    _errorCodeLatch[msg->source] = msg->error_code;

    if (msg->source == arcus_msgs::msg::ErrorCode::SAFETY && msg->error_code == arcus_msgs::msg::ErrorCode::EMERGENCY_BRAKE)
    {
        emergencyBrakeEngaged = true;
    }
    else if (msg->source == arcus_msgs::msg::ErrorCode::SAFETY && msg->error_code == arcus_msgs::msg::ErrorCode::OK)
    {
        emergencyBrakeEngaged = false;
    }

    if (msg->source == arcus_msgs::msg::ErrorCode::PURE_PURSUIT && msg->error_code == arcus_msgs::msg::ErrorCode::EMERGENCY_BRAKE)
    {
        ppRecoveryEngaged = true;
    }
    else if (msg->source == arcus_msgs::msg::ErrorCode::PURE_PURSUIT && msg->error_code == arcus_msgs::msg::ErrorCode::OK)
    {
        ppRecoveryEngaged = false;
    }

    this->tryPublishDriveCommand();
}

void MasterNode::disparityDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
{
    this->markSourceOnline(arcus_msgs::msg::ErrorCode::DISPARITY);
    driveCommands[arcus_msgs::msg::ErrorCode::DISPARITY] = *msg;
    this->tryPublishDriveCommand();
}

void MasterNode::safetyDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
{
    this->markSourceOnline(arcus_msgs::msg::ErrorCode::SAFETY);
    driveCommands[arcus_msgs::msg::ErrorCode::SAFETY] = *msg;
    this->tryPublishDriveCommand();
}

void MasterNode::purePursuitDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
{
    this->markSourceOnline(arcus_msgs::msg::ErrorCode::PURE_PURSUIT);
    driveCommands[arcus_msgs::msg::ErrorCode::PURE_PURSUIT] = *msg;
    this->tryPublishDriveCommand();
}

void MasterNode::controllerDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
{
    this->markSourceOnline(arcus_msgs::msg::ErrorCode::CONTROLLER);
    driveCommands[arcus_msgs::msg::ErrorCode::CONTROLLER] = *msg;
    this->tryPublishDriveCommand();
}

void MasterNode::sysidDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
{
    this->markSourceOnline(arcus_msgs::msg::ErrorCode::SYSID);
    driveCommands[arcus_msgs::msg::ErrorCode::SYSID] = *msg;
    this->tryPublishDriveCommand();
}

void MasterNode::markSourceOnline(size_t source)
{
    if (source >= SOURCE_COUNT)
    {
        return;
    }

    _lastHeartbeatNs[source] = static_cast<uint64_t>(this->now().nanoseconds());
    _nodeOnline[source] = true;
}

void MasterNode::deadmanCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    const bool changed = _deadmanActive != msg->data;
    _deadmanActive = msg->data;

    // Apply a dead-man change right away instead of waiting for the next message from another source
    if (changed)
    {
        this->tryPublishDriveCommand();
    }
}

void MasterNode::speedLimitCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
    _forcedMaxSpeed = msg->data;
    _lastSpeedLimitNs = static_cast<uint64_t>(this->now().nanoseconds());
}

void MasterNode::forceAlgoCallback(const std_msgs::msg::String::SharedPtr msg)
{
    _forcedAlgo = msg->data;
    _lastForceAlgoNs = static_cast<uint64_t>(this->now().nanoseconds());
}

void MasterNode::trajectoryRiskCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
    const uint64_t now_ns = static_cast<uint64_t>(this->now().nanoseconds());

    if (msg->data >= MAX_ACCEPTED_RISK)
    {
        RCLCPP_WARN(this->get_logger(), "Received high trajectory risk: %.2f, switching to disparity", msg->data);
        _riskTresholdExceeded = true;
        _disparityHoldUntilNs = now_ns + static_cast<uint64_t>(_disparityCooldownMs) * 1000000ULL;
        return;
    }

    if (_riskTresholdExceeded)
    {
        RCLCPP_INFO(this->get_logger(),
                    "Trajectory risk back below threshold: %.2f, pure pursuit will resume after hold time expires",
                    msg->data);
    }

    _riskTresholdExceeded = false;
}

void MasterNode::localizationScoreCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
    const uint64_t now_ns = static_cast<uint64_t>(this->now().nanoseconds());

    if (!std::isfinite(msg->data) || msg->data < MIN_ACCEPTED_LOCALIZATION_SCORE)
    {
        // A single low score is often an opponent blocking beams, so only switch after several in a row
        _lowLocScoreCount++;
        if (_lowLocScoreCount < MIN_LOW_LOCALIZATION_SCORES)
            return;

        if (!_localizationLost)
        {
            RCLCPP_WARN(this->get_logger(),
                        "Localization score below threshold for %d scores (now %.2f), switching to disparity",
                        _lowLocScoreCount,
                        msg->data);
        }
        _localizationLost = true;
        _disparityHoldUntilNs = now_ns + static_cast<uint64_t>(_disparityCooldownMs) * 1000000ULL;
        return;
    }

    _lowLocScoreCount = 0;

    if (_localizationLost)
    {
        RCLCPP_INFO(this->get_logger(),
                    "Localization score recovered to %.2f; pure pursuit will resume after hold time expires",
                    msg->data);
    }

    _localizationLost = false;
    _lastGlobalLocalizationRequestNs = 0U;
}

void MasterNode::updateGlobalLocalization()
{
    if (!_localizationLost)
        return;

    // The particle filter publishes a score of 0 until global localization converges, so localization stays
    // lost until then; re-request if it hasn't converged within the retry period
    const uint64_t now_ns = static_cast<uint64_t>(this->now().nanoseconds());
    const uint64_t retry_ns = static_cast<uint64_t>(std::max(_globalLocalizationRetryMs, 0)) * 1000000ULL;
    if (_lastGlobalLocalizationRequestNs != 0U && now_ns - _lastGlobalLocalizationRequestNs < retry_ns)
        return;

    if (!global_localization_client_->service_is_ready())
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(),
                             *this->get_clock(),
                             2000,
                             "Localization lost but %s is not available",
                             _globalLocalizationService.c_str());
        return;
    }

    RCLCPP_WARN(this->get_logger(),
                _lastGlobalLocalizationRequestNs == 0U ? "Requesting global localization"
                                                       : "Global localization did not converge, retrying");
    global_localization_client_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
    _lastGlobalLocalizationRequestNs = now_ns;
}

bool MasterNode::forcedAlgoToState(const std::string& algo, DriveState& state) const
{
    if (algo == "controller")
    {
        state = DriveState::CONTROLLER;
        return true;
    }
    if (algo == "safety")
    {
        state = DriveState::SAFETY_OVERRIDE;
        return true;
    }
    if (algo == "pure_pursuit")
    {
        state = DriveState::PURE_PURSUIT;
        return true;
    }
    if (algo == "disparity")
    {
        state = DriveState::DISPARITY;
        return true;
    }
    return false;
}

void MasterNode::refreshOnlineStatus()
{
    uint64_t now_ns = this->now().nanoseconds();
    const uint64_t timeout_ns = static_cast<uint64_t>(_nodeOnlineTimeoutMs) * 1000000ULL;

    for (std::size_t i = 0; i < _nodeOnline.size(); ++i)
    {
        if ((now_ns - _lastHeartbeatNs[i]) > timeout_ns)
        {
            _nodeOnline[i] = false;
        }
    }
}

bool MasterNode::hasCommand(const ackermann_msgs::msg::AckermannDriveStamped& cmd) const
{
    return cmd.drive.speed != 0.0 || cmd.drive.steering_angle != 0.0;
}

MasterNode::DriveState MasterNode::determineDriveState() const
{
    const bool controller_ready = _nodeOnline[arcus_msgs::msg::ErrorCode::CONTROLLER]
                                  && hasCommand(driveCommands[arcus_msgs::msg::ErrorCode::CONTROLLER]);
    const bool safety_ready
        = _nodeOnline[arcus_msgs::msg::ErrorCode::SAFETY] && hasCommand(driveCommands[arcus_msgs::msg::ErrorCode::SAFETY]);
    const bool pp_ready = _nodeOnline[arcus_msgs::msg::ErrorCode::PURE_PURSUIT]
                          && hasCommand(driveCommands[arcus_msgs::msg::ErrorCode::PURE_PURSUIT]);
    const bool disparity_ready
        = _nodeOnline[arcus_msgs::msg::ErrorCode::DISPARITY] && hasCommand(driveCommands[arcus_msgs::msg::ErrorCode::DISPARITY]);

    const uint64_t now_ns = static_cast<uint64_t>(this->now().nanoseconds());
    const uint64_t override_timeout_ns = static_cast<uint64_t>(_sectionOverrideTimeoutMs) * 1000000ULL;
    const bool force_algo_active = (now_ns - _lastForceAlgoNs) <= override_timeout_ns;

    const bool disparity_hold_active = now_ns < _disparityHoldUntilNs;

    if (!_deadmanActive)
    {
        return DriveState::SAFETY_EMERGENCY;
    }

    // System identification (arcus_sysid) drives open loop and must not be taken over by the autonomous
    // controllers, forced algorithms or localization checks. Only the safety emergency brake and the gamepad
    // override it. A zero command is a valid sysid command, so readiness does not use hasCommand().
    if (_nodeOnline[arcus_msgs::msg::ErrorCode::SYSID])
    {
        if (emergencyBrakeEngaged && _nodeOnline[arcus_msgs::msg::ErrorCode::SAFETY])
        {
            return DriveState::SAFETY_EMERGENCY;
        }
        if (controller_ready)
        {
            return DriveState::CONTROLLER;
        }
        return DriveState::SYSID;
    }

    if (ppRecoveryEngaged && _nodeOnline[arcus_msgs::msg::ErrorCode::PURE_PURSUIT]
        && hasCommand(driveCommands[arcus_msgs::msg::ErrorCode::PURE_PURSUIT]) && !controller_ready)
    {
        return DriveState::PURE_PURSUIT;
    }

    if (emergencyBrakeEngaged && _nodeOnline[arcus_msgs::msg::ErrorCode::SAFETY])
    {
        return DriveState::SAFETY_EMERGENCY;
    }

    if (force_algo_active && controller_ready)
    {
        return DriveState::CONTROLLER;
    }

    if (force_algo_active)
    {
        DriveState forced_state;
        if (forcedAlgoToState(_forcedAlgo, forced_state))
        {
            if (forced_state == DriveState::CONTROLLER && controller_ready)
            {
                return DriveState::CONTROLLER;
            }
            if (forced_state == DriveState::SAFETY_OVERRIDE && safety_ready)
            {
                return DriveState::SAFETY_OVERRIDE;
            }
            if (forced_state == DriveState::PURE_PURSUIT && _riskTresholdExceeded)
            {
                RCLCPP_WARN(this->get_logger(),
                            "Risk threshold exceeded, cannot force pure pursuit. Falling back to safety emergency if available.");
                return DriveState::SAFETY_EMERGENCY;
            }
            if (forced_state == DriveState::PURE_PURSUIT && _localizationLost)
            {
                RCLCPP_WARN(this->get_logger(),
                            "Localization score too low, cannot force pure pursuit. Falling back to safety emergency if available.");
                return DriveState::SAFETY_EMERGENCY;
            }
            if (forced_state == DriveState::PURE_PURSUIT && pp_ready && !_riskTresholdExceeded && !_localizationLost && !disparity_hold_active)
            {
                return DriveState::PURE_PURSUIT;
            }
            if (forced_state == DriveState::DISPARITY && disparity_ready)
            {
                return DriveState::DISPARITY;
            }
        }
    }

    int best_priority = _priorityController;
    DriveState best_state = DriveState::NONE;
    bool found = false;

    if (controller_ready)
    {
        best_priority = _priorityController;
        best_state = DriveState::CONTROLLER;
        found = true;
    }

    if (safety_ready && (!found || _prioritySafetyOverride < best_priority))
    {
        best_priority = _prioritySafetyOverride;
        best_state = DriveState::SAFETY_OVERRIDE;
        found = true;
    }

    if (pp_ready && (!found || _priorityPurePursuit < best_priority) && !_riskTresholdExceeded && !_localizationLost && !disparity_hold_active)
    {
        best_priority = _priorityPurePursuit;
        best_state = DriveState::PURE_PURSUIT;
        found = true;
    }

    if (disparity_ready && (!found || _priorityDisparity < best_priority))
    {
        best_state = DriveState::DISPARITY;
        found = true;
    }

    return found ? best_state : DriveState::NONE;
}

void MasterNode::tryPublishDriveCommand()
{
    DriveState state = this->determineDriveState();
    ackermann_msgs::msg::AckermannDriveStamped selected_cmd;

    switch (state)
    {
        case DriveState::SAFETY_EMERGENCY:
        {
            selected_cmd = this->driveCommands[arcus_msgs::msg::ErrorCode::SAFETY];
            if (_hasLastNonEmergencySteering)
            {
                selected_cmd.drive.steering_angle
                    = this->driveCommands[arcus_msgs::msg::ErrorCode::PURE_PURSUIT].drive.steering_angle;
            }
            break;
        }
        case DriveState::SAFETY_OVERRIDE:
            selected_cmd = this->driveCommands[arcus_msgs::msg::ErrorCode::SAFETY];
            _lastNonEmergencySteering = this->driveCommands[arcus_msgs::msg::ErrorCode::SAFETY].drive.steering_angle;
            _hasLastNonEmergencySteering = true;
            break;
        case DriveState::CONTROLLER:
            selected_cmd = this->driveCommands[arcus_msgs::msg::ErrorCode::CONTROLLER];
            _lastNonEmergencySteering = this->driveCommands[arcus_msgs::msg::ErrorCode::CONTROLLER].drive.steering_angle;
            _hasLastNonEmergencySteering = true;
            break;
        case DriveState::PURE_PURSUIT:
            selected_cmd = this->driveCommands[arcus_msgs::msg::ErrorCode::PURE_PURSUIT];
            _lastNonEmergencySteering = this->driveCommands[arcus_msgs::msg::ErrorCode::PURE_PURSUIT].drive.steering_angle;
            _hasLastNonEmergencySteering = true;
            break;
        case DriveState::DISPARITY:
            selected_cmd = this->driveCommands[arcus_msgs::msg::ErrorCode::DISPARITY];
            _lastNonEmergencySteering = this->driveCommands[arcus_msgs::msg::ErrorCode::DISPARITY].drive.steering_angle;
            _hasLastNonEmergencySteering = true;
            break;
        case DriveState::SYSID:
            selected_cmd = this->driveCommands[arcus_msgs::msg::ErrorCode::SYSID];
            _lastNonEmergencySteering = this->driveCommands[arcus_msgs::msg::ErrorCode::SYSID].drive.steering_angle;
            _hasLastNonEmergencySteering = true;
            break;
        case DriveState::NONE:
            selected_cmd = _emptyMsg;
            selected_cmd.drive.speed = 0.0;
            selected_cmd.drive.steering_angle = 0.0;
            break;
    }

    const rclcpp::Time now = this->now();
    selected_cmd.header.stamp = now;
    selected_cmd.header.frame_id = _driveFrameId;

    const uint64_t now_ns = static_cast<uint64_t>(now.nanoseconds());
    const uint64_t override_timeout_ns = static_cast<uint64_t>(_sectionOverrideTimeoutMs) * 1000000ULL;
    const bool speed_limit_active = (now_ns - _lastSpeedLimitNs) <= override_timeout_ns;
    if (speed_limit_active && selected_cmd.drive.speed > _forcedMaxSpeed)
    {
        selected_cmd.drive.speed = _forcedMaxSpeed;
    }

    _drivePublisher->publish(selected_cmd);
}

void MasterNode::mainLoop()
{
    this->refreshOnlineStatus();
    this->updateGlobalLocalization();

    // Publish error updates only when they change to reduce bus/log spam.
    bool noErrors = true;

    for (size_t i = 0; i < _errorCodeLatch.size(); ++i)
    {
        const uint32_t latched_error = _errorCodeLatch[i];
        if (latched_error != arcus_msgs::msg::ErrorCode::OK)
        {
            noErrors = false;

            if (_lastPublishedErrorCode[i] != latched_error)
            {
                arcus_msgs::msg::ErrorCode error_msg;
                error_msg.source = i;
                error_msg.header.stamp = this->now();
                error_msg.error_code = latched_error;

                this->error_publisher_->publish(error_msg);
                _lastPublishedErrorCode[i] = latched_error;
            }
        }
        else
        {
            _lastPublishedErrorCode[i] = arcus_msgs::msg::ErrorCode::OK;
        }
    }

    if (noErrors && !_lastPublishedNoErrors)
    {
        arcus_msgs::msg::ErrorCode error_msg;
        error_msg.source = arcus_msgs::msg::ErrorCode::MASTER;
        error_msg.header.stamp = this->now();
        error_msg.error_code = arcus_msgs::msg::ErrorCode::OK;

        this->error_publisher_->publish(error_msg);
    }

    _lastPublishedNoErrors = noErrors;

    _masterHeartbeatPublisher->publish(std_msgs::msg::Bool().set__data(true));
}

void MasterNode::initParamCallbackHandle(void)
{
    _paramCallbackHandle = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params)
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            for (const auto& param : params)
            {
                const std::string& name = param.get_name();

                if (name == "max_accepted_risk")
                    MAX_ACCEPTED_RISK = param.as_double();
                if (name == "min_accepted_localization_score")
                    MIN_ACCEPTED_LOCALIZATION_SCORE = param.as_double();
                if (name == "min_low_localization_scores")
                    MIN_LOW_LOCALIZATION_SCORES = param.as_int();

                RCLCPP_INFO(this->get_logger(), "Parameter updated: %s", name.c_str());
            }

            return result;
        });
}

#endif  // MASTER_NODE_CPP
