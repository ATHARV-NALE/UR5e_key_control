#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/frames.hpp>

#include <Eigen/Dense>

#include <termios.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#include <array>
#include <algorithm>
#include <chrono>


// Helper: run xacro and return URDF XML string
static std::string loadUrdfViaXacro(const std::string &xacro_path)
{
    std::string cmd = "xacro " + xacro_path + " name:=ur5e 2>/dev/null";
    FILE *pipe = popen(cmd.c_str(), "r");
    if (!pipe)
        throw std::runtime_error("popen() failed running xacro");

    std::string result;
    std::array<char, 4096> buf{};
    while (fgets(buf.data(), static_cast<int>(buf.size()), pipe))
        result += buf.data();

    int status = pclose(pipe);
    if (status != 0)
        throw std::runtime_error("xacro exited with status " +
                                 std::to_string(status));
    return result;
}


class VelocityControlNode : public rclcpp::Node
{
public:
    VelocityControlNode()
        : Node("velocity_control_node")
    {
        //parameters
        this->declare_parameter<std::string>("robot_description", "");
        this->declare_parameter<double>("publish_rate", 500.0);
        this->declare_parameter<std::string>("base_link", "base_link");
        this->declare_parameter<std::string>("tip_link", "tool0");
        this->declare_parameter<double>("linear_step", 0.05);
        this->declare_parameter<double>("angular_step", 0.2);
        this->declare_parameter<double>("damping", 0.01);

        publish_rate_ = this->get_parameter("publish_rate").as_double();
        lin_step_ = this->get_parameter("linear_step").as_double();
        ang_step_ = this->get_parameter("angular_step").as_double();
        lambda_ = this->get_parameter("damping").as_double();
        std::string base_link = this->get_parameter("base_link").as_string();
        std::string tip_link = this->get_parameter("tip_link").as_string();
        std::string urdf = this->get_parameter("robot_description").as_string();

        // auto-discover URDF 
        if (urdf.empty())
        {
            std::string pkg =
                ament_index_cpp::get_package_share_directory("ur5e_description");
            std::string xf = pkg + "/urdf/ur.urdf.xacro";
            RCLCPP_INFO(this->get_logger(), "Loading URDF via xacro: %s", xf.c_str());
            urdf = loadUrdfViaXacro(xf);
        }

        // URDF → KDL 
        KDL::Tree tree;
        if (!kdl_parser::treeFromString(urdf, tree))
            throw std::runtime_error("URDF → KDL parse failed");

        if (!tree.getChain(base_link, tip_link, chain_))
            throw std::runtime_error("No chain " + base_link + " → " + tip_link);

        nj_ = chain_.getNrOfJoints();
        RCLCPP_INFO(this->get_logger(),
                    "Chain %s → %s  (%u joints)", base_link.c_str(), tip_link.c_str(), nj_);

        //joint metadata
        joint_names_ = {"shoulder_pan_joint", "shoulder_lift_joint",
                        "elbow_joint", "wrist_1_joint",
                        "wrist_2_joint", "wrist_3_joint"};
        jl_ = {-2 * M_PI, -2 * M_PI, -M_PI, -2 * M_PI, -2 * M_PI, -2 * M_PI};
        ju_ = {2 * M_PI, 2 * M_PI, M_PI, 2 * M_PI, 2 * M_PI, 2 * M_PI};

        q_.resize(nj_);
        q_(0) = 0.0;
        q_(1) = -M_PI_2;
        q_(2) = 0.0;
        q_(3) = -M_PI_2;
        q_(4) = 0.0;
        q_(5) = 0.0;

        // KDL solvers 
        fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
        jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);

        // terminal raw mode 
        setupTerminal();

        // ROS pub + timer 
        js_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "joint_states", 10);

        auto period =
            std::chrono::microseconds(static_cast<int64_t>(1.0e6 / publish_rate_));
        timer_ = this->create_wall_timer(
            period, std::bind(&VelocityControlNode::timerCb, this));

        printHelp();
    }

    ~VelocityControlNode() override
    {
        restoreTerminal();
    }

private:
    //  Terminal handling

    void setupTerminal()
    {
        tcgetattr(STDIN_FILENO, &old_term_);
        termios raw = old_term_;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 0; 
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }

    void restoreTerminal()
    {
        tcsetattr(STDIN_FILENO, TCSANOW, &old_term_);
        std::cout << "\n";
    }


    void printHelp()
    {
        std::cout << "\033[2J\033[H";
        std::cout << R"(
           UR5e  Keyboard Velocity Control  (500 Hz)              
                                                                 
        Linear velocity (m/s)         Angular velocity (rad/s)        
         w / s  :  +/- vx              u / j  :  +/- ωx             
         a / d  :  +/- vy              i / k  :  +/- ωy             
         q / e  :  +/- vz              o / l  :  +/- ωz             
                                                                 
         SPACE  : stop all velocities    h      : show this help       
         + / -  : linear speed  ↑/↓     [ / ]  : angular speed  ↑/↓   
         Ctrl+C : quit                                                 
)" << std::endl;
    }

    void printStatus()
    {
        KDL::Frame ee;
        fk_->JntToCart(q_, ee);
        double roll, pitch, yaw;
        ee.M.GetRPY(roll, pitch, yaw);

        std::cout << "\r\033[K" << std::fixed << std::setprecision(3)
                  << "  v: [" << std::setw(7) << vx_
                  << "," << std::setw(7) << vy_
                  << "," << std::setw(7) << vz_ << "]  "
                  << "ω: [" << std::setw(7) << wx_
                  << "," << std::setw(7) << wy_
                  << "," << std::setw(7) << wz_ << "]"
                  << "  lin:" << lin_step_ << "  ang:" << ang_step_ << "\n";

        std::cout << "\033[K"
                  << "  EE: [" << std::setw(7) << ee.p.x()
                  << "," << std::setw(7) << ee.p.y()
                  << "," << std::setw(7) << ee.p.z() << "] m  "
                  << "RPY: [" << std::setw(7) << roll * 180 / M_PI
                  << "," << std::setw(7) << pitch * 180 / M_PI
                  << "," << std::setw(7) << yaw * 180 / M_PI << "]°  "
                  << "manip:" << std::setw(7) << manip_;

        std::cout << "\033[1A\r" << std::flush;
    }

    
    //  Keyboard → velocity

    void processKey(char c)
    {
        switch (c)
        {
        // linear
        case 'w': vx_ =  lin_step_; break;
        case 's': vx_ = -lin_step_; break;
        case 'a': vy_ =  lin_step_; break;
        case 'd': vy_ = -lin_step_; break;
        case 'q': vz_ =  lin_step_; break;
        case 'e': vz_ = -lin_step_; break;

        // angular
        case 'u': wx_ =  ang_step_; break;
        case 'j': wx_ = -ang_step_; break;
        case 'i': wy_ =  ang_step_; break;
        case 'k': wy_ = -ang_step_; break;
        case 'o': wz_ =  ang_step_; break;
        case 'l': wz_ = -ang_step_; break;

        // stop 
        case ' ':
            vx_ = vy_ = vz_ = wx_ = wy_ = wz_ = 0.0;
            break;

        // speed scaling
        case '+': case '=':
            lin_step_ = std::min(lin_step_ + 0.01, 0.50);
            break;
        case '-': case '_':
            lin_step_ = std::max(lin_step_ - 0.01, 0.005);
            break;
        case ']':
            ang_step_ = std::min(ang_step_ + 0.05, 2.0);
            break;
        case '[':
            ang_step_ = std::max(ang_step_ - 0.05, 0.01);
            break;

        case 'h':
            printHelp();
            break;

        default:
            break;
        }
    }

    //  500 Hz timer

    void timerCb()
    {
        // 1. Read all pending keys (non-blocking)
        char c;
        while (read(STDIN_FILENO, &c, 1) == 1)
            processKey(c);

        const double dt = 1.0 / publish_rate_;

        // 2. If any velocity component is non-zero → do Jacobian math
        bool moving = (vx_ != 0 || vy_ != 0 || vz_ != 0 ||
                       wx_ != 0 || wy_ != 0 || wz_ != 0);

        if (moving)
        {
            // Jacobian at current config 
            KDL::Jacobian jac(nj_);
            jac_solver_->JntToJac(q_, jac);

            // Eigen view: J is 6 × nj
            const Eigen::MatrixXd &J = jac.data;

            // damped pseudo-inverse
            // J⁺ = Jᵀ (J Jᵀ + λ²I)⁻¹
            Eigen::Matrix<double, 6, 6> JJt = J * J.transpose();
            JJt.diagonal().array() += lambda_ * lambda_;

            Eigen::Matrix<double, 6, 1> twist;
            twist << vx_, vy_, vz_, wx_, wy_, wz_;

            Eigen::VectorXd q_dot = J.transpose() * JJt.ldlt().solve(twist);

            // joint velocity limiting (UR5e max ≈ π rad/s) 
            double peak = q_dot.cwiseAbs().maxCoeff();
            if (peak > M_PI)
                q_dot *= (M_PI / peak);

            // integrate: q += q̇ · dt 
            for (unsigned i = 0; i < nj_; ++i)
            {
                q_(i) += q_dot(i) * dt;
                q_(i) = std::clamp(q_(i), jl_[i], ju_[i]);
            }

            // manipulability for display 
            manip_ = std::sqrt(std::abs((J * J.transpose()).determinant()));
        }

        // 3. Always publish
        publishJointState();

        // 4. Status display at ~10 Hz
        if (++tick_ % 50 == 0)
            printStatus();
    }

    void publishJointState()
    {
        sensor_msgs::msg::JointState msg;
        msg.header.stamp = this->now();
        msg.name = joint_names_;
        msg.position.resize(nj_);
        for (unsigned i = 0; i < nj_; ++i)
            msg.position[i] = q_(i);
        js_pub_->publish(msg);
    }

    // KDL
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;

    // joints
    unsigned int nj_{6};
    KDL::JntArray q_;
    std::vector<std::string> joint_names_;
    std::vector<double> jl_, ju_;

    // velocity command
    double vx_{0}, vy_{0}, vz_{0};
    double wx_{0}, wy_{0}, wz_{0};

    // tuning
    double publish_rate_{500.0};
    double lin_step_{0.05};   // m/s per key
    double ang_step_{0.20};   // rad/s per key
    double lambda_{0.01};     // damping factor

    // display
    double manip_{0};
    uint64_t tick_{0};

    // terminal
    termios old_term_{};

    // ROS
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VelocityControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
