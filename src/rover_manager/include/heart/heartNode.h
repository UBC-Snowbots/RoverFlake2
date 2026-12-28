//* Meant to be like, the heart of the rover, each subsystem can be thought of as a muscle or organ. the heart can start/shutoff the flow of blood to each subsystem
//* One of these will run on each computer, and run/manage all nodes on that device

#include <rclcpp/rclcpp.hpp>
#include <rover_utils/include/roverCommon.h>
#include <rover_msgs/msg/heart_request.hpp>
#include <sys/types.h>
#include <sys/wait.h>
#include <signal.h>
#include <chrono>
#include <thread>
using namespace ConsoleFormat;
class HeartNode : public rclcpp::Node
{
public:
    HeartNode() : Node("broken_heart", rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true))
    {    
        std::string my_name = this->get_name();
    
        if(my_name == "broken_heart"){
        RCLCPP_ERROR(this->get_logger(), "Sorry, you need to launch me with a different name (use a launch file with name= ). I'm going to get confused otherwise.");
            rclcpp::shutdown();
    }
    rclcpp::Parameter topic_param;
    rclcpp::Parameter feedback_topic_param;
    rclcpp::Parameter heartbeat_rate_param;
    this->get_parameter("request_topic", topic_param);
    this->get_parameter("heart_feedback_topic", feedback_topic_param);
    this->get_parameter("heartbeat_rate", heartbeat_rate_param);
    // Kill every running subsystem when this heart shuts down (default on). Needed because setsid()
    // puts subsystems in their own group, so a launch file's SIGINT never reaches them and they'd be orphaned.
    // Set false to leave subsystems running after the heart exits - This would result in duplicate nodes... might just remove this param option altogether.
    this->get_parameter_or("kill_subsystems_on_exit", kill_subsystems_on_exit, true);

    // std::string request_topic = my_name + "/request";
    my_host_id = my_name;
    my_host_id.erase(0, 6);
    std::string request_topic = topic_param.value_to_string();
    std::string feedback_topic = feedback_topic_param.value_to_string();
    this->get_parameters("subsystems", params);
    
    
    RCLCPP_INFO(this->get_logger(), "I am %s, on topic %s", this->get_name(), request_topic.c_str());

    //* Construct Subsystems from Params
    { //just making a little scope for i, sure theres a better way
    int i = 0;
    for (const auto& [key, param] : params) {
        RCLCPP_INFO(this->get_logger(), "Got Subystem %s%s%s = %s%s%s", 
                    green(), key.c_str(), reset(), bright_blue(), param.value_to_string().c_str(), reset());
            SubSystem new_subsys;
            new_subsys.name = key;
            new_subsys.exec_command = param.value_to_string();
            new_subsys.index = i;
            subsystems_vector.push_back(new_subsys);
            subsystems[key] = new_subsys;
            i++;
    }
    if(i == 0){
        RCLCPP_WARN(this->get_logger(), "Warning, no subsystems defined. You sure you loaded parameters right? I'm useless without params, exiting.");
        rclcpp::shutdown();
    }
    }
    heart_request_sub = this->create_subscription<rover_msgs::msg::HeartRequest>(
        request_topic, 10, std::bind(&HeartNode::heartRequestCallback, this, std::placeholders::_1));
    heart_feedback_pub = this->create_publisher<rover_msgs::msg::HeartRequest>(
        feedback_topic, 20);

        double heartbeat_rate = heartbeat_rate_param.as_double();
        double heartbeat_period = 1.0/heartbeat_rate;

        heartbeat_timer = this->create_wall_timer(
            std::chrono::duration<double>(heartbeat_period), std::bind(&HeartNode::heartbeat, this));


    // runSubSystem(subsystems_vector[0]);
    }
    ~HeartNode();
private: 
struct SubSystem{
    std::string name;
    std::string exec_command;
    int index = -1;
    pid_t pid = -1;
    pid_t gpid = -1;
    pid_t sid = -1;
    bool online = false;
};
std::map<std::string, rclcpp::Parameter> params;
std::unordered_map<std::string, SubSystem> subsystems;

// std::unordered_map<std::string, std::SubSystem>;

std::string my_host_id;
bool kill_subsystems_on_exit = true;

std::vector<SubSystem> subsystems_vector;

void runSubSystem(SubSystem& subsys);
void killSubSystem(SubSystem& subsys);
void heartbeat();
void checkForExitedSubsystems(); // mark subsystems that exited on their own (crash, missing hardware, etc) offline. Non-blocking

// void runChildNode(std::string pkg, std::string node_or_launch_file, std::string subsytem_name, int type = NODE, bool kill_orphan = true);
bool killProcessGroup(pid_t pgid, int sig = SIGINT); // false if the signal couldn't be sent
bool processGroupExists(pid_t pgid);

// Process groups sent SIGINT that haven't died yet, and when to give up and send SIGTERM.
// Checked every heartbeat so a kill request never blocks the executor.
std::map<pid_t, std::chrono::steady_clock::time_point> pending_kills;
static constexpr std::chrono::seconds kill_grace_period{3};
static constexpr std::chrono::milliseconds shutdown_poll_period{100}; // how often the destructor re-checks pending_kills

    rclcpp::TimerBase::SharedPtr heartbeat_timer;

    rclcpp::Subscription<rover_msgs::msg::HeartRequest>::SharedPtr heart_request_sub;
        void heartRequestCallback(const rover_msgs::msg::HeartRequest::SharedPtr request);
    
    rclcpp::Publisher<rover_msgs::msg::HeartRequest>::SharedPtr heart_feedback_pub;
};




