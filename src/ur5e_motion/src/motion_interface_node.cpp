
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/frames.hpp>

#include <thread>
#include <mutex>
#include <atomic>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include <chrono>
#include <cstdio>
#include <array>
#include <algorithm>

static std::string loadUrdfViaXacro(const std::string &xacro_path)
{
    std::string cmd = "xacro " + xacro_path + " name:=ur5e 2>/dev/null";
    FILE *pipe = popen(cmd.c_str(), "r");
    if (!pipe)
    {
        throw std::runtime_error("popen() failed when running xacro");
    }

    std::string result;
    std::array<char, 4096> buf;
    while (fgets(buf.data(), static_cast<int>(buf.size()), pipe))
    {
        result += buf.data();
    }

    int status = pclose(pipe);
    if (status != 0)
    {
        throw std::runtime_error("xacro exited with status " +
                                 std::to_string(status));
    }
    return result;
}


class MotionInterfaceNode : public rclcpp::Node
{
public:
    MotionInterfaceNode()
        : Node("motion_interface_node")
    {
        //parameters
        this->declare_parameter<std::string>("robot_description", "");
        this->declare_parameter<double>("motion_duration", 3.0);
        this->declare_parameter<double>("publish_rate", 500.0);
        this->declare_parameter<std::string>("base_link", "base_link");
        this->declare_parameter<std::string>("tip_link", "tool0");

        motion_duration_ =
            this->get_parameter("motion_duration").as_double();
        double publish_rate =
            this->get_parameter("publish_rate").as_double();
        std::string base_link =
            this->get_parameter("base_link").as_string();
        std::string tip_link =
            this->get_parameter("tip_link").as_string();
        std::string urdf =
            this->get_parameter("robot_description").as_string();

        //auto-discover URDF if not provided
        if (urdf.empty())
        {
            std::string pkg =
                ament_index_cpp::get_package_share_directory("ur5e_description");
            std::string xacro_path = pkg + "/urdf/ur.urdf.xacro";
            RCLCPP_INFO(this->get_logger(),
                        "robot_description not set — loading via xacro: %s",
                        xacro_path.c_str());
            urdf = loadUrdfViaXacro(xacro_path);
        }

        //URDF → KDL tree → chain
        KDL::Tree tree;
        if (!kdl_parser::treeFromString(urdf, tree))
        {
            RCLCPP_FATAL(this->get_logger(), "Failed to parse URDF → KDL tree");
            throw std::runtime_error("URDF parse failed");
        }

        if (!tree.getChain(base_link, tip_link, chain_))
        {
            RCLCPP_FATAL(this->get_logger(),
                         "No chain from '%s' to '%s'",
                         base_link.c_str(), tip_link.c_str());
            throw std::runtime_error("KDL chain extraction failed");
        }

        n_joints_ = chain_.getNrOfJoints();
        RCLCPP_INFO(this->get_logger(),
                    "KDL chain: %s → %s  (%u revolute joints)",
                    base_link.c_str(), tip_link.c_str(), n_joints_);

        //joint metadata
        joint_names_ = {"shoulder_pan_joint", "shoulder_lift_joint",
                        "elbow_joint", "wrist_1_joint",
                        "wrist_2_joint", "wrist_3_joint"};

        //                        pan      lift     elbow    w1       w2       w3
        joint_lower_ = {-2 * M_PI, -2 * M_PI, -M_PI, -2 * M_PI, -2 * M_PI, -2 * M_PI};
        joint_upper_ = {2 * M_PI, 2 * M_PI, M_PI, 2 * M_PI, 2 * M_PI, 2 * M_PI};

        //joint arrays (home position)
        current_q_.resize(n_joints_);
        start_q_.resize(n_joints_);
        target_q_.resize(n_joints_);

        current_q_(0) = 0.0;
        current_q_(1) = -M_PI_2;
        current_q_(2) = 0.0;
        current_q_(3) = -M_PI_2;
        current_q_(4) = 0.0;
        current_q_(5) = 0.0;

        //KDL solvers
        fk_solver_ =
            std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
        jac_solver_ =
            std::make_unique<KDL::ChainJntToJacSolver>(chain_);
        ik_vel_solver_ =
            std::make_unique<KDL::ChainIkSolverVel_pinv>(chain_, 1e-6, 200);
        ik_pos_solver_ =
            std::make_unique<KDL::ChainIkSolverPos_NR>(
                chain_, *fk_solver_, *ik_vel_solver_, 200, 1e-6);

        //ROS publisher + 500 Hz timer   
        js_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "joint_states", 10);

        auto period_us =
            std::chrono::microseconds(
                static_cast<int64_t>(1.0e6 / publish_rate));
        timer_ = this->create_wall_timer(
            period_us,
            std::bind(&MotionInterfaceNode::timerCb, this));

        RCLCPP_INFO(this->get_logger(),
                    "Publishing joint_states at %.0f Hz  (period %ld µs)",
                    publish_rate, period_us.count());

        //interactive input thread   
        input_thread_ =
            std::thread(&MotionInterfaceNode::inputLoop, this);
    }

    ~MotionInterfaceNode() override
    {
        running_ = false;
        if (input_thread_.joinable())
            input_thread_.join();
    }

private:

    /// Hermite smooth-step: s(0)=0, s(1)=1, s'(0)=s'(1)=0.
    static double smoothStep(double t)
    {
        t = std::clamp(t, 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    /// Spherical linear interpolation between two KDL rotations.
    static KDL::Rotation slerp(const KDL::Rotation &r1,
                               const KDL::Rotation &r2,
                               double t)
    {
        double x1, y1, z1, w1;
        double x2, y2, z2, w2;
        r1.GetQuaternion(x1, y1, z1, w1);
        r2.GetQuaternion(x2, y2, z2, w2);

        double dot = x1 * x2 + y1 * y2 + z1 * z2 + w1 * w2;
        if (dot < 0.0)
        { // ensure shortest arc
            x2 = -x2;
            y2 = -y2;
            z2 = -z2;
            w2 = -w2;
            dot = -dot;
        }

        if (dot > 0.9995)
        { // quaternions nearly identical → lerp + normalise
            double xr = x1 + t * (x2 - x1);
            double yr = y1 + t * (y2 - y1);
            double zr = z1 + t * (z2 - z1);
            double wr = w1 + t * (w2 - w1);
            double n = std::sqrt(xr * xr + yr * yr + zr * zr + wr * wr);
            return KDL::Rotation::Quaternion(xr / n, yr / n, zr / n, wr / n);
        }

        double theta = std::acos(std::clamp(dot, -1.0, 1.0));
        double sn = std::sin(theta);
        double s1 = std::sin((1.0 - t) * theta) / sn;
        double s2 = std::sin(t * theta) / sn;

        return KDL::Rotation::Quaternion(
            s1 * x1 + s2 * x2,
            s1 * y1 + s2 * y2,
            s1 * z1 + s2 * z2,
            s1 * w1 + s2 * w2);
    }

    /// Clamp joint values to UR5e limits.
    void clampJoints(KDL::JntArray &q) const
    {
        for (unsigned i = 0; i < n_joints_; ++i)
            q(i) = std::clamp(q(i), joint_lower_[i], joint_upper_[i]);
    }

    void timerCb()
    {
        std::lock_guard<std::mutex> lk(mtx_);

        if (moving_)
        {
            double elapsed = (this->now() - motion_t0_).seconds();
            double t = std::clamp(elapsed / motion_duration_, 0.0, 1.0);
            double s = smoothStep(t);

            if (cartesian_mode_)
            {
                
                KDL::Vector pos =
                    start_frame_.p + s * (target_frame_.p - start_frame_.p);
                KDL::Rotation rot =
                    slerp(start_frame_.M, target_frame_.M, s);
                KDL::Frame interp(rot, pos);

                KDL::JntArray q_out(n_joints_);
                int rc = ik_pos_solver_->CartToJnt(current_q_, interp, q_out);
                if (rc >= 0)
                {
                    clampJoints(q_out);
                    current_q_ = q_out;
                }
                else
                {
                    RCLCPP_WARN_THROTTLE(
                        this->get_logger(), *this->get_clock(), 500,
                        "IK failed at s=%.3f (code %d) — holding position", s, rc);
                }
            }
            else
            {
                //Joint-space interpolation
                for (unsigned i = 0; i < n_joints_; ++i)
                    current_q_(i) =
                        start_q_(i) + s * (target_q_(i) - start_q_(i));
            }

            if (t >= 1.0)
            {
                moving_ = false;
                done_ = true;
                RCLCPP_INFO(this->get_logger(), "Motion complete.");
            }
        }

        // publish every tick regardless of motion state
        publishJointState();
    }

    void publishJointState()
    {
        sensor_msgs::msg::JointState msg;
        msg.header.stamp = this->now();
        msg.name = joint_names_;
        msg.position.resize(n_joints_);
        for (unsigned i = 0; i < n_joints_; ++i)
            msg.position[i] = current_q_(i);
        js_pub_->publish(msg);
    }



    void printState()
    {
        std::lock_guard<std::mutex> lk(mtx_);

        //  joints
       
        
        std::cout << "\n Current Joint State :- \n ";

        for (unsigned i = 0; i < n_joints_; ++i)
        {
            std::cout << "  " << std::left << std::setw(22)
                      << joint_names_[i]
                      << std::right << std::fixed << std::setprecision(2)
                      << std::setw(8) << (current_q_(i) * 180.0 / M_PI)
                      << " deg  ("
                      << std::setprecision(4) << current_q_(i) << " rad)\n";
        }

        //  FK 
        KDL::Frame ee;
        if (fk_solver_->JntToCart(current_q_, ee) >= 0)
        {
            double r, p, y;
            ee.M.GetRPY(r, p, y);
            std::cout << "\n  End-Effector Pose :- \n";
            std::cout << std::setprecision(4);
            std::cout << "  Position : ["
                      << ee.p.x() << ", " << ee.p.y() << ", " << ee.p.z()
                      << "] m\n";
            std::cout << "  RPY      : ["
                      << r * 180 / M_PI << ", "
                      << p * 180 / M_PI << ", "
                      << y * 180 / M_PI << "] deg\n";
        }

        // Jacobian 
        KDL::Jacobian jac(n_joints_);
        if (jac_solver_->JntToJac(current_q_, jac) >= 0)
        {
            std::cout << "\n  Jacobian  (6 × " << n_joints_ << ") :- \n";
        
            for (unsigned r = 0; r < 6; ++r)
            {
                std::cout << "  [";
                for (unsigned c = 0; c < n_joints_; ++c)
                {
                    std::cout << std::setw(10) << std::setprecision(4)
                              << jac(r, c);
                    if (c + 1 < n_joints_)
                        std::cout << ",";
                }
                std::cout << " ]\n";
            }
        }
        
    }

    void inputLoop()
    {
        // let publishers / RSP settle
        std::this_thread::sleep_for(std::chrono::seconds(2));

        while (running_.load() && rclcpp::ok())
        {
            printState();

            std::cout << "\n  Do you want to move in:\n"
                      << "    Joint space     → Press 0\n"
                      << "    Cartesian space → Press 1\n"
                      << "    Quit            → Press q\n"
                      << "  > ";

            std::string line;
            if (!std::getline(std::cin, line))
                break;
            if (!rclcpp::ok() || !running_.load())
                break;

            if (line == "q" || line == "Q")
            {
                RCLCPP_INFO(this->get_logger(), "Quit requested.");
                rclcpp::shutdown();
                return;
            }

            bool motion_started = false;
            if (line == "0")
                motion_started = handleJointInput();
            else if (line == "1")
                motion_started = handleCartesianInput();
            else
            {
                std::cout << "  ⚠  Invalid — enter 0, 1, or q.\n";
                continue;
            }

            // block until motion finishes (only if motion was started)
            if (motion_started)
            {
                while (running_.load() && rclcpp::ok())
                {
                    {
                        std::lock_guard<std::mutex> lk(mtx_);
                        if (done_)
                        {
                            done_ = false;
                            break;
                        }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            }
        }
    }

    //
    bool handleJointInput()
    {
        std::cout << "\n  Enter 6 target angles in DEGREES  "
                     "(pan lift elbow w1 w2 w3):\n  > ";

        std::string line;
        if (!std::getline(std::cin, line))
            return false;

        std::istringstream iss(line);
        std::vector<double> vals;
        double v;
        while (iss >> v)
            vals.push_back(v * M_PI / 180.0);

        if (vals.size() != n_joints_)
        {
            std::cout << "  ✗ Expected " << n_joints_
                      << " values, got " << vals.size() << "\n";
            return false;
        }

        for (unsigned i = 0; i < n_joints_; ++i)
        {
            if (vals[i] < joint_lower_[i] || vals[i] > joint_upper_[i])
            {
                std::cout << "  ⚠  Clamping " << joint_names_[i] << "\n";
                vals[i] = std::clamp(vals[i], joint_lower_[i], joint_upper_[i]);
            }
        }

        {
            std::lock_guard<std::mutex> lk(mtx_);
            start_q_ = current_q_;
            for (unsigned i = 0; i < n_joints_; ++i)
                target_q_(i) = vals[i];
            cartesian_mode_ = false;
            moving_ = true;
            done_ = false;
            motion_t0_ = this->now();
        }
        std::cout << "  ▶ Joint-space motion started ("
                  << motion_duration_ << " s) …\n";
        return true;
    }

    //Cartesian-space input handler
    bool handleCartesianInput()
    {
        std::cout << "\n  Enter target pose:  x  y  z  roll  pitch  yaw\n"
                     "  (metres / degrees):\n  > ";

        std::string line;
        if (!std::getline(std::cin, line))
            return false;

        std::istringstream iss(line);
        double x, y, z, roll, pitch, yaw;
        if (!(iss >> x >> y >> z >> roll >> pitch >> yaw))
        {
            std::cout << "  ✗ Expected 6 values: x y z roll pitch yaw\n";
            return false;
        }
        roll *= M_PI / 180.0;
        pitch *= M_PI / 180.0;
        yaw *= M_PI / 180.0;

        KDL::Frame target(
            KDL::Rotation::RPY(roll, pitch, yaw),
            KDL::Vector(x, y, z));

        // pre-check IK reachability (mutex-protected because solvers
        // have internal state that is not thread-safe)
        KDL::JntArray seed(n_joints_), q_sol(n_joints_);
        int rc;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            seed = current_q_;
            rc = ik_pos_solver_->CartToJnt(seed, target, q_sol);
        }

        if (rc < 0)
        {
            std::cout << "  ✗ IK failed (code " << rc
                      << "). Target may be unreachable.\n";
            return false;
        }

        std::cout << "  ✓ IK solution:\n";
        for (unsigned i = 0; i < n_joints_; ++i)
            std::cout << "      " << joint_names_[i] << ": "
                      << std::fixed << std::setprecision(2)
                      << q_sol(i) * 180 / M_PI << " deg\n";

        {
            std::lock_guard<std::mutex> lk(mtx_);
            fk_solver_->JntToCart(current_q_, start_frame_);
            target_frame_ = target;
            start_q_ = current_q_;
            cartesian_mode_ = true;
            moving_ = true;
            done_ = false;
            motion_t0_ = this->now();
        }
        std::cout << "  ▶ Cartesian-space motion started ("
                  << motion_duration_ << " s) …\n";
        return true;
    }

    // KDL
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
    std::unique_ptr<KDL::ChainIkSolverVel_pinv> ik_vel_solver_;
    std::unique_ptr<KDL::ChainIkSolverPos_NR> ik_pos_solver_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;

    // joints
    unsigned int n_joints_{6};
    KDL::JntArray current_q_, start_q_, target_q_;
    std::vector<std::string> joint_names_;
    std::vector<double> joint_lower_, joint_upper_;

    // Cartesian frames for interpolation
    KDL::Frame start_frame_, target_frame_;

    // motion state
    bool moving_{false};
    bool cartesian_mode_{false};
    bool done_{false};
    rclcpp::Time motion_t0_{0, 0, RCL_ROS_TIME};
    double motion_duration_{3.0};

    // ROS
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // threading
    std::thread input_thread_;
    std::mutex mtx_;
    std::atomic<bool> running_{true};
};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MotionInterfaceNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
