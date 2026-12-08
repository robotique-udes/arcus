#include "rclcpp/rclcpp.hpp"
#include "arcus_msgs/msg/error_code.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/empty.hpp"
#include <array>
#include <string>

class MasterNode : public rclcpp::Node
{
    static constexpr std::size_t SOURCE_COUNT = 11U;

    static constexpr const char* DEFAULT_DISPARITY_DRIVE_TOPIC = "/disparity/drive";
    static constexpr const char* DEFAULT_CONTROLLER_DRIVE_TOPIC = "/controller/drive";
    static constexpr const char* DEFAULT_SAFETY_DRIVE_TOPIC = "/safety/drive";
    static constexpr const char* DEFAULT_PURE_PURSUIT_DRIVE_TOPIC = "/pure_pursuit/drive";
    static constexpr const char* DEFAULT_SYSID_DRIVE_TOPIC = "/sysid/drive";
    static constexpr const char* DEFAULT_DRIVE_FRAME_ID = "ego_racecar/base_link";

    static constexpr const char* DEFAULT_DRIVE_TOPIC = "/drive";
    static constexpr const char* DEFAULT_DEADMAN_TOPIC = "/deadman_active";
    static constexpr const char* DEFAULT_NODE_ERROR_TOPIC = "/node_error_code";
    static constexpr const char* DEFAULT_MASTER_ERROR_TOPIC = "/master_error_code";
    static constexpr const char* DEFAULT_MASTER_HEARTBEAT_TOPIC = "/master_heartbeat";
    static constexpr const char* DEFAULT_SPEED_LIMIT_TOPIC = "/track_manager/speed_limit";
    static constexpr const char* DEFAULT_FORCE_ALGO_TOPIC = "/track_manager/forced_algo";
    static constexpr const char* DEFAULT_TRAJECTORY_RISK_TOPIC = "/pure_pursuit/trajectory_risk";
    static constexpr const char* DEFAULT_LOCALIZATION_SCORE_TOPIC = "/pf/localization_score";
    static constexpr const char* DEFAULT_GLOBAL_LOCALIZATION_SERVICE = "/reinitialize_global_localization";


    double MAX_ACCEPTED_RISK = 0.1f;
    double MIN_ACCEPTED_LOCALIZATION_SCORE = 0.5f;
    int MIN_LOW_LOCALIZATION_SCORES = 5;  // low scores in a row before switching to disparity

  public:
    MasterNode();

  private:
    enum class DriveState
    {
        NONE,
        SAFETY_EMERGENCY,
        SAFETY_OVERRIDE,
        CONTROLLER,
        PURE_PURSUIT,
        DISPARITY,
        SYSID,
    };

    void mainLoop();
    void refreshOnlineStatus();
    void updateGlobalLocalization();
    void errorCodeCallback(const arcus_msgs::msg::ErrorCode::SharedPtr msg);
    void tryPublishDriveCommand();

    void initParamCallbackHandle(void);

    DriveState determineDriveState() const;
    bool forcedAlgoToState(const std::string& algo, DriveState& state) const;
    bool hasCommand(const ackermann_msgs::msg::AckermannDriveStamped& cmd) const;
    void markSourceOnline(size_t source);
    std::array<uint32_t, SOURCE_COUNT> _errorCodeLatch{};  // Latches latest error per source.
    std::array<uint32_t, SOURCE_COUNT> _lastPublishedErrorCode{};
    bool _lastPublishedNoErrors = false;

    rclcpp::TimerBase::SharedPtr _mainLoopTimer;
    rclcpp::Subscription<arcus_msgs::msg::ErrorCode>::SharedPtr error_listener_;
    rclcpp::Publisher<arcus_msgs::msg::ErrorCode>::SharedPtr error_publisher_;
    std::array<uint64_t, SOURCE_COUNT> _lastHeartbeatNs{};
    std::array<bool, SOURCE_COUNT> _nodeOnline{};
    std::array<ackermann_msgs::msg::AckermannDriveStamped, SOURCE_COUNT> driveCommands;
    ackermann_msgs::msg::AckermannDriveStamped _emptyMsg;
    bool _hasLastNonEmergencySteering = false;
    double _lastNonEmergencySteering = 0.0;

    int _priorityController = 0;
    int _prioritySafetyOverride = 1;
    int _priorityPurePursuit = 2;
    int _priorityDisparity = 3;

    std::string _disparityDriveTopic = DEFAULT_DISPARITY_DRIVE_TOPIC;
    std::string _controllerDriveTopic = DEFAULT_CONTROLLER_DRIVE_TOPIC;
    std::string _safetyDriveTopic = DEFAULT_SAFETY_DRIVE_TOPIC;
    std::string _purePursuitDriveTopic = DEFAULT_PURE_PURSUIT_DRIVE_TOPIC;
    std::string _sysidDriveTopic = DEFAULT_SYSID_DRIVE_TOPIC;
    std::string _driveFrameId = DEFAULT_DRIVE_FRAME_ID;
    std::string _driveTopic = DEFAULT_DRIVE_TOPIC;
    std::string _deadmanTopic = DEFAULT_DEADMAN_TOPIC;
    std::string _nodeErrorTopic = DEFAULT_NODE_ERROR_TOPIC;
    std::string _masterErrorTopic = DEFAULT_MASTER_ERROR_TOPIC;
    std::string _masterHeartbeatTopic = DEFAULT_MASTER_HEARTBEAT_TOPIC;
    std::string _speedLimitTopic = DEFAULT_SPEED_LIMIT_TOPIC;
    std::string _forceAlgoTopic = DEFAULT_FORCE_ALGO_TOPIC;
    std::string _trajectoryRiskTopic = DEFAULT_TRAJECTORY_RISK_TOPIC;
    std::string _localizationScoreTopic = DEFAULT_LOCALIZATION_SCORE_TOPIC;
    int _sectionOverrideTimeoutMs = 500;
    int _nodeOnlineTimeoutMs = 1000;
    int _disparityCooldownMs = 500;
    int _globalLocalizationRetryMs = 1500;
    std::string _globalLocalizationService = DEFAULT_GLOBAL_LOCALIZATION_SERVICE;
    uint64_t _lastGlobalLocalizationRequestNs = 0U;  // 0 = no request since localization was lost
    double _forcedMaxSpeed = 0.0;
    std::string _forcedAlgo;
    uint64_t _lastSpeedLimitNs = 0U;
    uint64_t _lastForceAlgoNs = 0U;
    uint64_t _disparityHoldUntilNs = 0U;

    bool emergencyBrakeEngaged = false;
    bool ppRecoveryEngaged = false;
    bool _deadmanActive = false;
    bool _riskTresholdExceeded = false;
    bool _localizationLost = false;
    int _lowLocScoreCount = 0;  // low localization scores in a row

    void disparityDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);
    void safetyDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);
    void purePursuitDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);
    void controllerDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);
    void sysidDriveCallback(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);
    void deadmanCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void speedLimitCallback(const std_msgs::msg::Float64::SharedPtr msg);
    void forceAlgoCallback(const std_msgs::msg::String::SharedPtr msg);
    void trajectoryRiskCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void localizationScoreCallback(const std_msgs::msg::Float32::SharedPtr msg);


    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr _drivePublisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr _masterHeartbeatPublisher;

    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr _disparityDriveSubscriber;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr _safetyDriveSubscriber;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr _purePursuitDriveSubscriber;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr _controllerDriveSubscriber;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr _sysidDriveSubscriber;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr _deadmanSubscriber;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr _speedLimitSubscriber;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr _forceAlgoSubscriber;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr _trajectoryRiskSubscriber;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr _localizationScoreSubscriber;

    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr global_localization_client_;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr _paramCallbackHandle;
};
