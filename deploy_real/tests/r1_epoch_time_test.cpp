// Actual production LieDownState/JointDampingState with captured commands only.
// Explicit robot timestamps reproduce the physical board's absolute time base.
#ifndef M20_FSM_NO_MOTOR_TEST
#error Hardware-free test only
#endif
#include "quadruped_wheel/liedown_state.hpp"
#include "quadruped_wheel/joint_damping_state.hpp"
#include <iostream>
#include <stdexcept>

MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();
using namespace types;
static void check(bool value,const char* text){if(!value)throw std::runtime_error(text);}

class CaptureRobot final : public interface::RobotInterface {
public:
    double stamp=0;
    VecXf q=VecXf::Zero(16),dq=VecXf::Zero(16);
    MatXf captured=MatXf::Zero(16,5);
    CaptureRobot():RobotInterface("r1_epoch_no_motor",16){}
    void Start() override {}
    void Stop() override {}
    double GetInterfaceTimeStamp() override{return stamp;}
    VecXf GetJointPosition() override{return q;}
    VecXf GetJointVelocity() override{return dq;}
    VecXf GetJointTorque() override{return VecXf::Zero(16);}
    VecXf GetContactForce() override{return VecXf::Zero(4);}
    Vec3f GetImuRpy() override{return Vec3f::Zero();}
    Vec3f GetImuAcc() override{return Vec3f(0,0,9.81f);}
    Vec3f GetImuOmega() override{return Vec3f::Zero();}
    void SetJointCommand(Eigen::Matrix<float,Eigen::Dynamic,5> input) override {
        check(input.rows()==16&&input.cols()==5&&input.allFinite(),"invalid command");
        captured=input;
    }
};
class FixtureUser final : public interface::UserCommandInterface {
public:
    FixtureUser():UserCommandInterface(RobotName::M20){}
    void Start() override{}
    void Stop() override{}
    UserCommand* GetUserCommand() override{return usr_cmd_;}
};

static std::vector<MatXf> trajectory(double anchor){
    auto robot=std::make_shared<CaptureRobot>();
    auto user=std::make_shared<FixtureUser>();
    auto data=std::make_shared<ControllerData>();
    data->ri_ptr=robot;data->uc_ptr=user;data->cp_ptr=std::make_shared<ControlParameters>(RobotName::M20);
    // Leg configuration just before the recorded R1 press. The wheels are
    // continuous rotations; their position must never create a wheel Kp term.
    robot->q<<-.0251f,-.675f,.955f,-4500.f,.00279f,-.611f,1.04f,-4600.f,
              .0382f,.638f,-1.05f,-3980.f,-.0357f,.633f,-1.02f,-4190.f;
    robot->stamp=anchor;
    user->usr_cmd_->safe_control_mode=0;
    user->usr_cmd_->target_mode=uint8_t(RobotMotionState::LieDown);
    qw::LieDownState state(RobotName::M20,"liedown_state",data);
    state.OnEnter();
    check(StateBase::msfb_.GetCurrentState()==RobotMotionState::LieDown,"entry feedback");
    std::vector<MatXf> result;
    VecXf start=robot->q,goal=VecXf::Zero(16);
    const float h=.03f,l1=data->cp_ptr->thigh_len_,l2=data->cp_ptr->shank_len_;
    float hip=-std::acos((l1*l1+h*h-l2*l2)/(2*h*l1));
    float knee=M_PI-std::acos((l1*l1+l2*l2-h*h)/(2*l1*l2));
    LimitNumber(hip,data->cp_ptr->fl_joint_lower_(1),data->cp_ptr->fl_joint_upper_(1));
    LimitNumber(knee,data->cp_ptr->fl_joint_lower_(2),data->cp_ptr->fl_joint_upper_(2));
    for(int leg=0;leg<4;++leg){goal(leg*4+1)=leg<2?hip:-hip;goal(leg*4+2)=leg<2?knee:-knee;}
    for(int tick=0;tick<=400;++tick){
        const double elapsed=tick*.005;
        robot->stamp=anchor+elapsed;state.Run();
        result.push_back(robot->captured);
        check(robot->captured.allFinite(),"nonfinite trajectory");
        const float u=elapsed/2.,blend=u*u*(3-2*u);
        for(int i=0;i<16;++i){
            if(i%4==3){
                check(robot->captured(i,0)==0&&robot->captured(i,3)==0,"wheel position or speed actuation");
                continue;
            }
            check(std::abs(robot->captured(i,1)-(start(i)+(goal(i)-start(i))*blend))<3e-5f,
                  "absolute timestamp froze or distorted the 2s lie-down trajectory");
            check(robot->captured(i,0)==300.f,"official trajectory gain changed");
        }
        if(tick>0){
            const auto delta=(result.back().col(1)-result[result.size()-2].col(1)).eval();
            for(int i=0;i<16;++i)if(i%4!=3)check(std::abs(delta(i))<.02f,"trajectory discontinuity");
        }
    }
    check(std::abs(result[200](1,1)-(start(1)+goal(1))*.5f)<3e-5f,"midpoint missing");
    robot->stamp=anchor+2.005;state.Run();
    check(robot->captured.col(0).isZero()&&(robot->captured.col(2).array()>0).all(),"2s damping phase missing");
    robot->stamp=anchor+4.005;state.Run();
    check(robot->captured.isZero(),"4s fully passive phase missing");
    user->usr_cmd_->target_mode=uint8_t(RobotMotionState::JointDamping);
    check(state.LoseControlJudge(),"R2 must interrupt lie-down");
    user->usr_cmd_->safe_control_mode=1;
    check(state.GetNextStateName()==StateName::kJointDamping,"safety override missing");
    user->usr_cmd_->safe_control_mode=0;
    qw::JointDampingState damping(RobotName::M20,"joint_damping",data);
    robot->stamp=anchor;damping.OnEnter();
    robot->stamp=anchor+2.995;damping.Run();
    check(damping.GetNextStateName()==StateName::kJointDamping,"damping ended early");
    robot->stamp=anchor+3.005;damping.Run();
    check(damping.GetNextStateName()==StateName::kIdle,"absolute timestamp froze 3s damping exit");
    return result;
}

int main(){
    rclcpp::init(0,nullptr);
    try{
        const auto relative=trajectory(1.0);
        // Two anchors: ordinary absolute robot time and close to a float32 bin edge.
        for(double anchor:{1796103906.7498333,1796103999.999}){
            const auto absolute=trajectory(anchor);
            check(relative.size()==absolute.size(),"sample count");
            for(size_t i=0;i<relative.size();++i)for(int joint=0;joint<16;++joint)for(int col=0;col<5;++col){
                if(joint%4==3&&col==1)continue; // wheel Kp is zero; position is intentionally unused
                check(std::abs(relative[i](joint,col)-absolute[i](joint,col))<3e-5f,
                      "clock-origin-dependent leg/damping command");
            }
        }
        std::cout<<"R1_EPOCH_TIME=PASS actual_LieDownState=2s_spline_2s_damping_then_passive "
                    "epoch_vs_relative=3_anchors_401_ticks R2_override=PASS damping_exit_3s=PASS no_motor_io=true\n";
    }catch(const std::exception& e){std::cerr<<"R1_EPOCH_TIME=FAIL "<<e.what()<<'\n';rclcpp::shutdown();return 1;}
    rclcpp::shutdown();
}
