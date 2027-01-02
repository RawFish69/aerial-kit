"""ROS2 node for terrain generation."""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Vector3
from std_msgs.msg import ColorRGBA, Header
import numpy as np

from .forest_generator import generate_forest, generate_random_forest
from .mountains_generator import generate_mountains, generate_mountain_ridge
from .plains_generator import generate_plains, generate_empty_plains
from .markers import marker_specs_from_obstacles


class TerrainGeneratorNode(Node):
    """ROS2 node that generates and publishes terrain obstacles."""
    
    def __init__(self):
        super().__init__('terrain_generator')
        
        # Declare parameters
        self.declare_parameter('terrain_type', 'forest')  # forest, mountains, plains
        self.declare_parameter('space_dim', [100.0, 100.0, 50.0])  # [x, y, z]
        self.declare_parameter('start_pos', [0.0, 0.0, 0.0])
        self.declare_parameter('random_seed', -1)  # <0 disables deterministic seeding
        self.declare_parameter('republish_period_sec', 5.0)  # <=0 disables periodic republish
        
        # Forest parameters
        self.declare_parameter('forest.grid_size', 10)
        self.declare_parameter('forest.radius_range', [0.5, 1.5])
        self.declare_parameter('forest.height_range', [5.0, 15.0])
        self.declare_parameter('forest.density', 0.7)
        self.declare_parameter('forest.local_cluster_radius', 0.0)
        self.declare_parameter('forest.local_cluster_num_trees', 0)
        
        # Mountains parameters
        self.declare_parameter('mountains.num_peaks', 15)
        self.declare_parameter('mountains.base_size_range', [3.0, 8.0])
        self.declare_parameter('mountains.height_range', [10.0, 30.0])
        self.declare_parameter('mountains.grid_resolution', 10.0)
        self.declare_parameter('mountains.ridge_count', 2)
        self.declare_parameter('mountains.pit_count', 6)
        self.declare_parameter('mountains.pit_depth_range', [5.0, 20.0])
        self.declare_parameter('mountains.steepness', 1.6)
        self.declare_parameter('mountains.min_height', 0.5)
        
        # Plains parameters
        self.declare_parameter('plains.num_obstacles', 10)
        self.declare_parameter('plains.obstacle_types', ['bush', 'rock'])
        self.declare_parameter('plains.local_cluster_radius', 0.0)
        
        # Publisher
        self.pub_markers = self.create_publisher(MarkerArray, '/terrain/obstacles', 10)
        
        # Generate terrain
        self.obstacles = []
        self.terrain_type = ''
        self.generate_and_publish()

        republish_period_sec = float(self.get_parameter('republish_period_sec').value)
        self.republish_timer = None
        if republish_period_sec > 0.0:
            # Republish terrain periodically to ensure RViz/Gazebo visual bridges still receive it.
            self.republish_timer = self.create_timer(republish_period_sec, self.republish_terrain)
        else:
            self.get_logger().info('Terrain periodic republish disabled (republish_period_sec <= 0)')
        
        self.get_logger().info('Terrain generator node started')
    
    def generate_and_publish(self):
        """Generate terrain based on parameters and publish markers."""
        terrain_type = self.get_parameter('terrain_type').get_parameter_value().string_value
        space_dim = self.get_parameter('space_dim').get_parameter_value().double_array_value
        start_pos = self.get_parameter('start_pos').get_parameter_value().double_array_value
        
        space_dim = np.array(space_dim)
        start_pos = np.array(start_pos)

        random_seed = int(self.get_parameter('random_seed').value)
        if random_seed >= 0:
            np.random.seed(random_seed)
            self.get_logger().info(f'Using deterministic terrain seed={random_seed}')
        
        # Store for republishing
        self.terrain_type = terrain_type
        self.space_dim = space_dim
        self.start_pos = start_pos
        
        obstacles = []
        
        if terrain_type == 'forest':
            grid_size = self.get_parameter('forest.grid_size').get_parameter_value().integer_value
            radius_range = tuple(self.get_parameter('forest.radius_range').get_parameter_value().double_array_value)
            height_range = tuple(self.get_parameter('forest.height_range').get_parameter_value().double_array_value)
            density = self.get_parameter('forest.density').get_parameter_value().double_value
            local_cluster_radius = self.get_parameter(
                'forest.local_cluster_radius'
            ).get_parameter_value().double_value
            local_cluster_num_trees = self.get_parameter(
                'forest.local_cluster_num_trees'
            ).get_parameter_value().integer_value
            
            obstacles = generate_forest(
                space_dim, grid_size=grid_size,
                radius_range=radius_range, height_range=height_range,
                density=density, start_pos=start_pos,
                local_cluster_radius=local_cluster_radius,
                local_cluster_num_trees=local_cluster_num_trees,
            )
            self.get_logger().info(f'Generated forest with {len(obstacles)} trees')
        
        elif terrain_type == 'mountains':
            num_peaks = self.get_parameter('mountains.num_peaks').get_parameter_value().integer_value
            base_size_range = tuple(self.get_parameter('mountains.base_size_range').get_parameter_value().double_array_value)
            height_range = tuple(self.get_parameter('mountains.height_range').get_parameter_value().double_array_value)
            grid_resolution = self.get_parameter('mountains.grid_resolution').get_parameter_value().double_value
            ridge_count = self.get_parameter('mountains.ridge_count').get_parameter_value().integer_value
            pit_count = self.get_parameter('mountains.pit_count').get_parameter_value().integer_value
            pit_depth_range = tuple(self.get_parameter('mountains.pit_depth_range').get_parameter_value().double_array_value)
            steepness = self.get_parameter('mountains.steepness').get_parameter_value().double_value
            min_height = self.get_parameter('mountains.min_height').get_parameter_value().double_value
            
            obstacles = generate_mountains(
                space_dim, num_peaks=num_peaks,
                base_size_range=base_size_range, height_range=height_range,
                start_pos=start_pos,
                grid_resolution=grid_resolution,
                ridge_count=ridge_count,
                pit_count=pit_count,
                pit_depth_range=pit_depth_range,
                steepness=steepness,
                min_height=min_height,
            )
            self.get_logger().info(f'Generated mountains with {len(obstacles)} obstacles')
        
        elif terrain_type == 'plains':
            num_obstacles = self.get_parameter('plains.num_obstacles').get_parameter_value().integer_value
            obstacle_types = self.get_parameter('plains.obstacle_types').get_parameter_value().string_array_value
            local_cluster_radius = self.get_parameter(
                'plains.local_cluster_radius'
            ).get_parameter_value().double_value
            
            obstacles = generate_plains(
                space_dim, num_obstacles=num_obstacles,
                obstacle_types=obstacle_types, start_pos=start_pos
                , local_cluster_radius=local_cluster_radius
            )
            self.get_logger().info(f'Generated plains with {len(obstacles)} obstacles')
        
        else:
            self.get_logger().warn(f'Unknown terrain type: {terrain_type}')
            obstacles = []
        
        # Store obstacles for republishing
        self.obstacles = obstacles
        
        # Publish markers
        self.publish_markers(obstacles, terrain_type)
    
    def publish_markers(self, obstacles, terrain_type):
        """Publish obstacle markers for visualization."""
        marker_array = MarkerArray()
        
        # Color based on terrain type
        if terrain_type == 'forest':
            color = ColorRGBA(r=0.0, g=0.5, b=0.0, a=0.8)  # Green
        elif terrain_type == 'mountains':
            color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.8)  # Gray
        else:  # plains
            color = ColorRGBA(r=0.8, g=0.6, b=0.2, a=0.8)  # Brown
        
        for i, spec in enumerate(marker_specs_from_obstacles(obstacles)):
            marker = Marker()
            marker.header = Header()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i
            marker.ns = 'terrain_obstacles'
            marker.type = Marker.CYLINDER if spec['kind'] == 'cylinder' else Marker.CUBE
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = spec['position']
            marker.pose.orientation.w = 1.0
            sx, sy, sz = spec['scale']
            marker.scale = Vector3(x=sx, y=sy, z=sz)
            marker.color = color
            marker_array.markers.append(marker)
        
        # Delete marker to clear old obstacles
        delete_marker = Marker()
        delete_marker.header = Header()
        delete_marker.header.frame_id = 'map'
        delete_marker.header.stamp = self.get_clock().now().to_msg()
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.insert(0, delete_marker)
        
        self.pub_markers.publish(marker_array)
        self.get_logger().info(f'Published {len(obstacles)} obstacle markers')
    
    def republish_terrain(self):
        """Republish terrain markers periodically to ensure RViz displays them."""
        if self.obstacles:
            self.publish_markers(self.obstacles, self.terrain_type)


def main(args=None):
    rclpy.init(args=args)
    node = TerrainGeneratorNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
