#include <iostream>
#include <chrono>
#include <thread>
#include <strstream>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include "ikdtree/ikdtree.hpp"
#include "manifold/manifold_math.hpp"

using namespace std::chrono_literals;
using sensor_msgs::msg::Imu;
using livox_ros_driver2::msg::CustomMsg;
using sensor_msgs::msg::PointCloud2;



int64_t header_time_ns(const std_msgs::msg::Header& header) {
    // Automatic expansion of data length.
    return header.stamp.sec * 1e9 + header.stamp.nanosec;
}

double difference_time_s(const int64_t t_last, const int64_t t_this) {
    return (t_this - t_last) / 1e9;
}

void point_cloud_transform(pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud, M3D& R, V3D& p) {
    for (auto& pnt : *cloud) {
        V3D res = R * V3D(pnt.x, pnt.y, pnt.z) + p;
        pnt.x = res(0);
        pnt.y = res(1);
        pnt.z = res(2);
    }
}

// a is ego, b is world.
M3D rotation_from_a2b(V3D a, V3D b) {
    V3D normal = (hat(a) * b).normalized();
    double theta = a.transpose() * b;
    theta = std::acos(theta / ( a.norm() * b.norm()));
    return SO3::Exp(normal * theta);
}

class DynamicKF {

    struct StatusDef {
        M3D rot = M3D::Identity();
        V3D pos = V3D(0, 0, 0);
        V3D velo = V3D(0, 0, 0);
        V3D bw = V3D(0, 0, 0);
        V3D ba = V3D(0, 0, 0);
        V3D g = V3D(0, 0, 0);
        M3D rli = M3D::Identity();
        V3D pli = V3D(0, 0, 0);
    };
    
    struct ImuVec {
        V3D omega;
        V3D accel_ms2;
        ImuVec(const Imu::SharedPtr ptr) {
            omega = V3D(ptr->angular_velocity.x, ptr->angular_velocity.y, ptr->angular_velocity.z);
            accel_ms2 = V3D(ptr->linear_acceleration.x, ptr->linear_acceleration.y, ptr->linear_acceleration.z);
        }
        ImuVec() = default;
    };

    DynamicKF() {
        inited = false;
        allow_accumulation = true;
        
        status_ready = false;
    }
    void set_imu_noise(double bw, double ba, double nbw, double nba) {
        this->cov_nw = M3D::Identity() * bw;
        this->cov_na = M3D::Identity() * ba;
        this->cov_nbw = M3D::Identity() * nbw;
        this->cov_nba = M3D::Identity() * nba;
    }

    void set_lidar_noise(double np) {
        this->cov_np = M3D::Identity() * np;
    }

    void set_extrinsic(std::vector<double>& p_lidar_imu, std::vector<double>& r_lidar_imu) {
        if (p_lidar_imu.size() != 9) {
            throw std::runtime_error("Wrong size of extrinsic rotation LI");
        }
        if (r_lidar_imu.size() != 3) {
            throw std::runtime_error("Wrong size of translation extrinsic LI");
        }
        for (auto & param : r_lidar_imu) {
            status.rli << param;
        }
        for (auto & param : p_lidar_imu) {
            status.pli << param;
        }
    }

    void imu_forward(const Imu::SharedPtr imu_msg) {
        if (inited == false) {
            this->imu_accumulation(imu_msg);
        }
    }

    void lidar_forward() {
        if (inited == false) {
            
        }
    }

    bool is_inited() { return inited; }
private:

    std::vector<V3D> imu_init_accel;
    std::vector<V3D> imu_init_gyro;
    int imu_init_msg_count = 0;
    void imu_accumulation(const Imu::SharedPtr imu_msg) {
        if (init_start_time == 0) {
            init_start_time = header_time_ns(imu_msg->header);
        }
        imu_queue_mtx.lock();
        imu_queue.push_back(imu_msg);
        imu_queue_mtx.unlock();
        if (allow_accumulation) {
            imu_init_msg_count += 1;
            imu_init_gyro.push_back(V3D(imu_msg->angular_velocity.x,
                imu_msg->angular_velocity.y,
                imu_msg->angular_velocity.z));
            imu_init_accel.push_back(V3D(imu_msg->linear_acceleration.x,
                                         imu_msg->linear_acceleration.y,
                                         imu_msg->linear_acceleration.z));
        }
    }

    int64_t lidar_init_time_base = 0;
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr init_cloud = nullptr;
    void lidar_accumulation(const pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud_ptr, int64_t timebase) {
        if (init_cloud == nullptr) {
            init_cloud = cloud_ptr;
            lidar_init_time_base = timebase;
        }
        else {
            double timebase_shift = (timebase - lidar_init_time_base) / 1e9;
            for (auto& pnt : *cloud_ptr) {
                pnt.curvature += timebase_shift;
                init_cloud->push_back(pnt);
            }
            if (timebase_shift > lidar_init_time) {
                allow_accumulation = false;
                init_pose_estimation();
            }
        }
    }

    void init_pose_estimation() {
        // mean
        V3D mean_accel (0, 0, 0);
        V3D mean_gyro (0, 0, 0);
        // V3D mean_cov_accel(0, 0, 0);
        M3D init_cov_nw = M3D::Identity();
        M3D init_cov_na = M3D::Identity();
        for (int i = 0; i < imu_init_msg_count; i ++) {
            mean_accel += V3D(imu_queue[i]->linear_acceleration.x,
                            imu_queue[i]->linear_acceleration.y,
                            imu_queue[i]->linear_acceleration.z);
            mean_gyro += V3D(imu_queue[i]->angular_velocity.x,
                            imu_queue[i]->angular_velocity.y,
                            imu_queue[i]->angular_velocity.z);
        }
        mean_accel /= imu_init_msg_count;
        mean_gyro /= imu_init_msg_count;

        status.bw = mean_gyro;
        status.g = V3D(0, 0, -9.8);
        status.ba = mean_accel / mean_accel.norm() * ( mean_accel.norm() - 1) * 9.8;
        V3D g_esti = -mean_accel / mean_accel.norm() * 9.8;  // estimated as g.

        for (int i = 0; i < imu_init_msg_count; i ++) {
            V3D diff_accel = V3D(imu_queue[i]->linear_acceleration.x,
                            imu_queue[i]->linear_acceleration.y,
                            imu_queue[i]->linear_acceleration.z) - mean_accel;
            init_cov_na += diff_accel * diff_accel.transpose();
            V3D diff_gyro = (V3D(imu_queue[i]->angular_velocity.x,
                            imu_queue[i]->angular_velocity.y,
                            imu_queue[i]->angular_velocity.z) - mean_gyro);
            init_cov_nw += diff_gyro * diff_gyro.transpose();
        }
        init_cov_na /= imu_init_msg_count;
        init_cov_nw /= imu_init_msg_count;

        status.rot = rotation_from_a2b(g_esti, status.g);
        
        
    }

    void undistort(pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud, int64_t timebase) {
        while(true) {
            imu_queue_mtx.lock();
            if ( header_time_ns(imu_queue.front()->header ) < timebase) {
                imu_queue.pop_front();
            }
            else {
                imu_queue_mtx.unlock();
                break;
            }
            imu_queue_mtx.unlock();
        }

        ImuVec cur_imu;
        auto imu_cur_it = imu_queue.end();
        int64_t lidar_max_time = timebase + (int64_t)((*cloud).end()->curvature* 1e9);
        while (true) {
            imu_queue_mtx.lock();
            if (header_time_ns((*imu_cur_it)->header) >= lidar_max_time) {
                imu_queue_mtx.unlock();
                imu_cur_it -= 1;
            }
            else {
                imu_queue_mtx.unlock();
                break;
            }
        }
        for (auto pnt = (*cloud).end(); pnt >= (*cloud).begin(); pnt--) {
            
        }
    }


    std::mutex imu_queue_mtx;
    std::deque<Imu::SharedPtr> imu_queue;
    std::mutex lidar_queue_mtx;
    std::deque<pcl::PointCloud<pcl::PointXYZINormal>::Ptr> lidar_queue;

    std::mutex status_mutex;
    StatusDef status;
    std::atomic_bool status_ready;

    int64_t init_start_time;
    std::atomic_bool allow_accumulation;
    bool inited;

    // cfg
    double lidar_init_time = 1.0;

private:  // covs
    V3D cov_nw;
    V3D cov_na;
    V3D cov_nba;
    V3D cov_nbw;
    V3D cov_np;
};

class OdometryNode: public rclcpp::Node {
public:
    OdometryNode(): rclcpp::Node("Odometry") {
        // std::string usrname = this->declare_parameter<std::string>("name", "tianle");
        // float imucov1 = this->declare_parameter<float>("imu.cov1", 0);
        // std::vector<double> v = this->declare_parameter<std::vector<double>>("lidar.exx", {0, 0, 0});
        
        cov_bw = this->declare_parameter<double>("imu.cov_bw", 0);
        cov_ba = this->declare_parameter<double>("imu.cov_ba", 0);
        cov_nbw = this->declare_parameter<double>("imu.cov_nbw", 0);
        cov_nba = this->declare_parameter<double>("imu.cov_nba", 0);
        cov_lidar = this->declare_parameter<double>("lidar.noise_cov", 0);
        lidar_extrinsics_p = this->declare_parameter<std::vector<double>>("lidar.extrinsics_p", std::vector<double>());
        lidar_extrinsics_r = this->declare_parameter<std::vector<double>>("lidar.extrinsics_r", std::vector<double>());
        
        std::strstream sst;
        sst << "Initialization: \n";
        sst << "covariance setting" << cov_bw << " " << cov_ba << " " << cov_nba << " " << cov_nbw  << cov_lidar << "\n";
        sst << "lidar extrinsics setting";
        for (auto i: lidar_extrinsics_r)
            sst << i << " ";
        for (auto i: lidar_extrinsics_p)
            sst << i << " ";
        sst << "\n";
        std::string res = sst.str();
        RCLCPP_INFO(this->get_logger(), res.c_str());

        lidar_subs = this->create_subscription<CustomMsg>(
        "/livox/lidar", rclcpp::QoS(1),
        [this](const CustomMsg::SharedPtr msg) { this->lidar_cbk(msg); });
        imu_subs = this->create_subscription<Imu>("/livox/imu",
        rclcpp::QoS(1),
        [this](const Imu::SharedPtr msg) { this->imu_cbk(msg); });
        map_pubs = this->create_publisher<PointCloud2>("/Map", rclcpp::QoS(1));
    }


private:

    // lidar local variables
    int64_t lidar_time_last = 0, lidar_time_this;
    sensor_msgs::msg::PointField map_fields;
    void lidar_cbk(const CustomMsg::SharedPtr msg) {
        
        lidar_time_this = header_time_ns(msg->header);
        double dt = difference_time_s(lidar_time_last, lidar_time_this);
        lidar_time_last = lidar_time_this;
        
        RCLCPP_INFO_STREAM(this->get_logger(), "lidar: freq" << 1 / dt << " " << "diff " << dt);

        pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud (new pcl::PointCloud<pcl::PointXYZINormal>);
        uint32_t point_num = msg->point_num;
        uint64_t timebase = msg->timebase;  // ns
        // uint32_t last_offset = 0;
        for (uint32_t i = 0; i < point_num; i++) {
            if (msg->points[i].tag != 0) { // check https://www.livoxtech.com/showcase/livox-tag
                point_num -= 1;
                continue;
            }
            pcl::PointXYZINormal p_new;
            p_new.x = msg->points[i].x;
            p_new.y = msg->points[i].y;
            p_new.z = msg->points[i].z;
            p_new.intensity = msg->points[i].reflectivity;
            p_new.curvature = msg->points[i].offset_time / 1e9;  //second
            cloud->push_back(p_new);

        }
        
        std::sort((*cloud).begin(),
                  (*cloud).end(),
                  [](pcl::PointXYZINormal& p1, pcl::PointXYZINormal& p2)
                  { return p1.curvature < p2.curvature; });
    }


    // imu local variables
    // std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds> last_imu;
    int64_t header_time_last = 0, header_time_this;
    void imu_cbk(const Imu::SharedPtr msg) {
        /// About 150 ~ 200 Hz for imu updates.
        // Now use standard timestamp for ROS system. Depending on Livox driver.

        std::stringstream sst;

        header_time_this = msg->header.stamp.sec * 1e9 + msg->header.stamp.nanosec;
        float dt = (header_time_this - header_time_last) / 1e6;
        header_time_last = header_time_this;
        sst << "freq " << std::setprecision(3) << 1000 / dt << " duration " << dt << " ms " << " w " << msg->angular_velocity.x << " " << msg->angular_velocity.y << " " << msg->angular_velocity.z << " " << " a " << msg->linear_acceleration.x << " " << msg->linear_acceleration.y << " " << msg->linear_acceleration.z ;
        sst << "\r";
    }
    
    // Subscrib
    rclcpp::Subscription<Imu>::SharedPtr imu_subs;
    rclcpp::Subscription<CustomMsg>::SharedPtr lidar_subs;
    rclcpp::Publisher<PointCloud2>::SharedPtr map_pubs;


    // parameters
    double cov_bw, cov_ba, cov_nbw, cov_nba;
    double cov_lidar;
    std::vector<double> lidar_extrinsics_r;  // row major
    std::vector<double> lidar_extrinsics_p;  
};


int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdometryNode>());
    rclcpp::shutdown();
    
    return 0;
}

