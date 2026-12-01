#include "quadruped_wheel/qw_state_machine.hpp"

#include <cstdlib>
#include <string>

#ifdef USE_SIMULATION
    #define BACKWARD_HAS_DW 1
    #include "backward.hpp"
    namespace backward{
        backward::SignalHandling sh;
    }
#endif

using namespace types;
MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();

int main(){
    std::cout << "State Machine Start Running" << std::endl;

    // Keep the caller-selected DDS profile.  On the NX real-robot path this is
    // /etc/ros/m20_fastdds.xml, which binds DDS traffic to the dedicated M20
    // Ethernet link.  Simulation selects its own RMW configuration.
    rclcpp::init(0, 0);

    RemoteCommandType remote_command_type = RemoteCommandType::kGamepad;
    if (const char* control = std::getenv("M20_REMOTE_CONTROL")) {
        if (std::string(control) == "keyboard") {
            remote_command_type = RemoteCommandType::kKeyBoard;
        }
    }
    std::cout << "M20 remote control: "
              << (remote_command_type == RemoteCommandType::kGamepad ? "gamepad" : "keyboard")
              << std::endl;
    std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw::QwStateMachine>(
        RobotName::M20, remote_command_type);
    
    fsm->Start();
    fsm->Run();
    fsm->Stop();

    rclcpp::shutdown();
    return 0;
}
