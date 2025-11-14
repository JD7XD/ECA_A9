<launch>
	<arg name="use_sim_time" default="true"/>

	<node pkg="nav2_vehicle_odometry" name="pointcloud_publisher_node" exec="pointcloud_publisher_node" output="screen">
		<param name="use_sim_time" value="$(var use_sim_time)"/>
	</node>
</launch>
