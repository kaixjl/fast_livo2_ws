#include "main.h"


void OdomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    static bool init=0;

    double x, y, z;
    double roll, pitch, yaw;
    x = msg->pose.pose.position.x;
    y = msg->pose.pose.position.y;
    z = msg->pose.pose.position.z;
    tf::Quaternion quat;                            
    tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);
    tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    Eigen::Affine3f Affine = pcl::getTransformation(x, y, z, roll, pitch, yaw);
    Eigen::Matrix4f matrix = Affine.matrix();

 
    poses_list.push_back(matrix);
    poses_time.push_back(msg->header.stamp.toSec());
    ROS_INFO("Odom callback: %f, %f, %f, %f, %f, %f", x, y, z, roll, pitch, yaw);
    lidar_odoms.push_back(msg);

    save_poses.push_back(matrix);          
    save_time.push_back(msg->header.stamp.toSec()); 
}


void imageCallback_0(const sensor_msgs::CompressedImage::ConstPtr& msg)
{
   cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }


    cv::resize(cv_ptr->image, cv_ptr->image, cv::Size(resolution[0][0], resolution[0][1]));    

    camera_list_0.push_back(cv_ptr->image);
    camera_time_0.push_back(msg->header.stamp.toSec());
    sensor_msgs::ImagePtr image_msg = cv_ptr->toImageMsg();
    image_msg->header = msg->header;    
    image0_msgs.push_back(image_msg);
}
void imageCallback_1(const sensor_msgs::CompressedImage::ConstPtr& msg)
{
   cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    cv::resize(cv_ptr->image, cv_ptr->image, cv::Size(resolution[1][0], resolution[1][1]));        
    camera_list_1.push_back(cv_ptr->image);
    camera_time_1.push_back(msg->header.stamp.toSec());
    sensor_msgs::ImagePtr image_msg = cv_ptr->toImageMsg();

    image_msg->header = msg->header;     
    image1_msgs.push_back(image_msg);    
}

void standard_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    pcl::PointCloud<PointType>::Ptr pc_ros(new pcl::PointCloud<PointType>());
    pcl::fromROSMsg(*msg, *pc_ros);
    lidar_list.push_back(pc_ros);
    lidar_time.push_back(msg->header.stamp.toSec());
    frame_id = msg->header.frame_id;
    
    lidar_msgs.push_back(msg);
}

int check_key_input() {
    fd_set readfds;
    struct timeval timeout;
    int ret;

    // 清空文件描述符集合
    FD_ZERO(&readfds);
    // 将标准输入（stdin）加入集合
    FD_SET(STDIN_FILENO, &readfds);

    // 设置超时值为0，表示不阻塞
    timeout.tv_sec = 0;
    timeout.tv_usec = 0;

    // 使用 select 检查输入是否准备好
    ret = select(STDIN_FILENO + 1, &readfds, NULL, NULL, &timeout);

    if (ret == -1) {
        perror("select()");
        exit(EXIT_FAILURE);
    }

    // 如果 stdin 可读，返回 1
    if (FD_ISSET(STDIN_FILENO, &readfds)) {
        return getchar();  // 返回输入字符
    }

    return -1;  // 没有输入，返回 -1
}

pcl::PointCloud<pcl::PointXYZRGB> all_pc;


int main(int argc, char* argv[]) {

    ros::init(argc, argv, "lidar_add_rgb_");
    ros::NodeHandle nh;    
    nh.param<std::string>("topic_lidar_in", topic_lidar_in, "");
    nh.param<std::string>("topic_odom_in", topic_odom_in, "");        
    nh.param<std::string>("topic_lidar_out", topic_lidar_out, "");        
    nh.param<std::string>("save_pcd", save_pcd, "");        
    nh.param<int>("down_size", down_size, 1);        
    nh.param<bool>("save_rosbag", save_rosbag, true);        
    nh.param<bool>("save_pcl", save_pcl, true);        
    
    
    
    nh.param<bool>("save_assessment", save_assessment, false);        
    nh.param<std::string>("save_assessment_dir", save_assessment_dir, "xx");        
    nh.param<std::string>("save_rosbag_dir", save_rosbag_dir, "xx");            
    nh.param<int>("method", method, 0);            
    



    sub_odom = nh.subscribe<nav_msgs::Odometry>(topic_odom_in, 10000, &OdomCallback );
    // sub_lidar = nh.subscribe<sensor_msgs::PointCloud2>(topic_lidar_in, 10000, &standard_handler );    
    // sub_camera_0 = nh.subscribe<sensor_msgs::CompressedImage>(topic_camera_in[0], 10000, &imageCallback_0 );
    // sub_camera_1 = nh.subscribe<sensor_msgs::CompressedImage>(topic_camera_in[1], 10000, &imageCallback_1 );    
    // pub_lidar  = nh.advertise<sensor_msgs::PointCloud2>(topic_lidar_out, 100000);



    

    std::cout<<"init finsh"<<std::endl; 



    ros::Rate rate(100);
    long index=0;
    while (ros::ok()) {
        ros::spinOnce();
        rate.sleep();
    }

    if(save_assessment){
        std::ofstream  file_pose_optimized;
        std::string pose_file (save_assessment_dir+ "/poses.txt");
        file_pose_optimized.open(pose_file, std::ios::out);                          //  使用std::ios::out 可实现覆盖
        if(!file_pose_optimized){
            std::cout << "can not open  file to save pose " << std::endl;
        }                
        for(int j =0;j<save_poses.size();j++){
            Eigen::Matrix3f R = save_poses[j].block(0,0,3,3).matrix();
            Eigen::Quaternionf quaternion(R);
            file_pose_optimized << std::fixed  
                                                        <<  save_time[j]  << " " << save_poses[j](0,3)   << " "<<   save_poses[j](1,3)  << " "  <<    save_poses[j](2,3)  <<  " "
                                                        <<  quaternion.x()  << " " << quaternion.y()   << " "<<   quaternion.z()  << " "  <<    quaternion.w()  
                                                        <<  std::endl;                        
        }
    }


    return 0;

}
