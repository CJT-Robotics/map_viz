#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h> // NEU: Für den Entfernungsfilter

class MapAccumulator {
private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_cloud_;
    ros::Publisher pub_map_;
    ros::Publisher pub_voxel_;
    
    pcl::PointCloud<pcl::PointXYZI>::Ptr global_map_;
    
    double leaf_size_dense_;
    double leaf_size_voxel_;
    double max_range_;

public:
    MapAccumulator() : global_map_(new pcl::PointCloud<pcl::PointXYZI>()) {
        nh_.param("leaf_size_dense", leaf_size_dense_, 0.05);
        nh_.param("leaf_size_voxel", leaf_size_voxel_, 0.10);
        nh_.param("max_range", max_range_, 100.0); // Alles über 100m wird ignoriert

        sub_cloud_ = nh_.subscribe("/cloud_registered", 10, &MapAccumulator::cloudCallback, this);
        
        pub_map_ = nh_.advertise<sensor_msgs::PointCloud2>("/map_accumulated", 1);
        pub_voxel_ = nh_.advertise<sensor_msgs::PointCloud2>("/map_voxelized", 1);
        
        ROS_INFO("Map Accumulator gestartet. Warte auf /cloud_registered...");
    }

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::fromROSMsg(*msg, *current_cloud);

        // 1. Sicherheits-Check: NaN (Not-a-Number) Werte entfernen
        std::vector<int> indices;
        pcl::removeNaNFromPointCloud(*current_cloud, *current_cloud, indices);

        // 2. Outlier abschneiden (Bounding Box klein halten)
        // Schneidet X, Y und Z auf realistische Werte zu, basierend auf dem Ursprung des Roboters
        pcl::PointCloud<pcl::PointXYZI>::Ptr cropped_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PassThrough<pcl::PointXYZI> pass;
        pass.setInputCloud(current_cloud);
        
        pass.setFilterFieldName("x");
        pass.setFilterLimits(-max_range_, max_range_);
        pass.filter(*cropped_cloud);
        
        pass.setInputCloud(cropped_cloud);
        pass.setFilterFieldName("y");
        pass.setFilterLimits(-max_range_, max_range_);
        pass.filter(*cropped_cloud);
        
        pass.setInputCloud(cropped_cloud);
        pass.setFilterFieldName("z");
        // Nach oben/unten reichen meist 20-30 Meter dicke
        pass.setFilterLimits(-30.0, 30.0); 
        pass.filter(*cropped_cloud);

        // 3. Neue (saubere) Punkte zur globalen Karte hinzufügen
        *global_map_ += *cropped_cloud;

        // 4. Dichte Karte filtern
        pcl::PointCloud<pcl::PointXYZI>::Ptr dense_filtered(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::VoxelGrid<pcl::PointXYZI> dense_filter;
        dense_filter.setInputCloud(global_map_);
        dense_filter.setLeafSize(leaf_size_dense_, leaf_size_dense_, leaf_size_dense_);
        dense_filter.filter(*dense_filtered);

        *global_map_ = *dense_filtered;

        // 5. Grobe Voxelmap generieren
        pcl::PointCloud<pcl::PointXYZI>::Ptr voxel_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::VoxelGrid<pcl::PointXYZI> coarse_filter;
        coarse_filter.setInputCloud(dense_filtered);
        coarse_filter.setLeafSize(leaf_size_voxel_, leaf_size_voxel_, leaf_size_voxel_);
        coarse_filter.filter(*voxel_cloud);

        // 6. Publizieren
        sensor_msgs::PointCloud2 map_msg;
        pcl::toROSMsg(*dense_filtered, map_msg);
        map_msg.header = msg->header; 
        pub_map_.publish(map_msg);

        sensor_msgs::PointCloud2 voxel_msg;
        pcl::toROSMsg(*voxel_cloud, voxel_msg);
        voxel_msg.header = msg->header;
        pub_voxel_.publish(voxel_msg);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "map_accumulator_node");
    MapAccumulator node;
    ros::spin();
    return 0;
}