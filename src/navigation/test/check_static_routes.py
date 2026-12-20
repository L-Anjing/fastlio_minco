"""Run against static_terrain.launch.py on an isolated domain with the field PCD."""
import math
import time

from geometry_msgs.msg import PolygonStamped, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from navigation.msg import PlanMeta
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from pcd_to_occupancy_map.msg import Topology
from visualization_msgs.msg import MarkerArray


def check():
    node = rclpy.create_node('check_static_routes')
    initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    goal = node.create_publisher(PoseStamped, '/goal_pose', 10)
    layers = {}
    paths = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = {'/terrain/topology': Topology, '/map': OccupancyGrid,
              '/terrain/level': OccupancyGrid,
              '/terrain/virtual_obstacles': OccupancyGrid, '/terrain/elevation': Image,
              '/terrain/markers': MarkerArray}
    for topic, cls in topics.items():
        def receive(msg, key=topic):
            layers[key] = msg
        node.create_subscription(cls, topic, receive, qos)
    node.create_subscription(Path, '/plan', paths.append, 10)

    metadata = []
    node.create_subscription(PlanMeta, '/terrain_minco/plan_meta', metadata.append, 10)
    outlines = []
    node.create_subscription(PolygonStamped, '/global_costmap/published_footprint',
                             outlines.append, 1)

    def wait(predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(f'ROS timeout, received {list(layers)}')
            rclpy.spin_once(node, timeout_sec=.05)

    wait(lambda: len(layers) == len(topics) and initial.get_subscription_count()
         and goal.get_subscription_count())
    graph = layers['/terrain/topology']
    grid = layers['/map']
    assert layers['/terrain/elevation'].encoding == '32FC1'
    assert len(layers['/terrain/markers'].markers) >= 8
    assert 100 in layers['/terrain/virtual_obstacles'].data
    assert math.isclose(grid.info.resolution, .03, abs_tol=1e-8)
    assert grid.info == graph.info and grid.header == graph.header
    assert set(layers['/terrain/level'].data) == {-1, 0, 1, 2}

    def cell(pt):
        x = math.floor((pt.x-grid.info.origin.position.x)/grid.info.resolution)
        y = math.floor((pt.y-grid.info.origin.position.y)/grid.info.resolution)
        assert 0 <= x < grid.info.width and 0 <= y < grid.info.height
        return x + y*grid.info.width

    nav2 = any(info.node_name == 'planner_server'
               for info in node.get_publishers_info_by_topic('/plan'))

    def near(point, xy):
        return math.hypot(point.x-xy[0], point.y-xy[1]) < .01

    def at_start(start):
        if not outlines:
            return False
        points = outlines[-1].polygon.points
        assert len(points) == 4 and outlines[-1].header.frame_id == 'map'
        assert all(abs(math.hypot(p.x-q.x, p.y-q.y)-.60) < .001
                   for p, q in zip(points, points[1:]+points[:1]))
        return all(abs(sum(getattr(p, axis) for p in points)/4-value) < .01
                   for axis, value in zip(('x', 'y'), start))

    def run(start, end, expected, *, blocked_start=None):
        a = PoseWithCovarianceStamped()
        a.header.frame_id = 'map'
        first = blocked_start or start
        a.pose.pose.position.x, a.pose.pose.position.y = first
        a.pose.pose.orientation.w = 1.
        b = PoseStamped()
        b.header.frame_id = 'map'
        b.pose.position.x, b.pose.position.y = end
        b.pose.orientation.w = 1.
        paths.clear()
        initial.publish(a)
        if nav2:
            wait(lambda: at_start(first))
        else:
            time.sleep(.15)
        goal.publish(b)
        if blocked_start:
            # Hold the invalid pose past the former three-attempt limit.
            # Correct only the pose. Nav2 must resume without a second goal.
            deadline = time.monotonic() + 2.
            wait(lambda: time.monotonic() >= deadline)
            assert not any(path.poses for path in paths)
            assert metadata and metadata[-1].status == PlanMeta.BLOCKED
            a.pose.pose.position.x, a.pose.pose.position.y = start
            initial.publish(a)
            wait(lambda: at_start(start))
        # The active BT can still publish the previous goal during preemption.
        wait(lambda: paths and paths[-1].poses and
             near(paths[-1].poses[0].pose.position, start) and
             near(paths[-1].poses[-1].pose.position, end))
        msg = paths[-1]
        wait(lambda: any(m.status == PlanMeta.VALID and m.header == msg.header for m in metadata))
        meta = next(m for m in metadata if m.status == PlanMeta.VALID and m.header == msg.header)
        path = msg.poses
        assert path, f'no path {start} -> {end}'
        last = path[0].pose.position
        result = []
        active = 0
        assert grid.data[cell(last)] == 0
        for pose in path[1:]:
            pt = pose.pose.position
            i = cell(pt)
            assert grid.data[i] == 0
            j = graph.passage[i]
            if j:
                link = graph.passages[j-1]
                up = ((pt.x-last.x)*(link.upper_x-link.lower_x) +
                      (pt.y-last.y)*(link.upper_y-link.lower_y)) > 0
                assert link.allow_up if up else link.allow_down
                if j != active:
                    result.append((link.type, up))
            active, last = j, pt
        assert math.hypot(last.x-end[0], last.y-end[1]) < .01
        assert result == expected, (result, expected)
        print(f'{start} -> {end} passed, {len(path)} poses, {result}', flush=True)
        return meta

    print("Testing Nav2 with square footprint" if nav2 else "Testing standalone planner")
    time.sleep(.5)
    ramp, down, up = (2, True), (3, False), (3, True)
    east, west = (9., -2.125), (1., -2.125)
    landing, foot, top = (3.7, -2.125), (5.075, -3.375), (5.075, -5.4)
    # (5, 0) is blocked. The aligned square fits at (0, 0) with 0.35 m search clearance.
    ground = (1., -.5)
    run((0., 0.), (3.7, -3.2), [ramp], blocked_start=(5., 0.) if nav2 else None)
    run(ground, (3.7, -3.2), [ramp])
    run((9., -4.), (3.7, -3.2), [ramp])
    run(ground, foot, [ramp])
    # A full in-place turn here sweeps into an unknown cell.
    run((8.9, 0.), landing, [ramp])
    run((1., -3.), (3.7, -3.2), [ramp])
    route = run(east, landing, [ramp])
    # Recover from a lateral offset on the ramp without a sharp one-cell turn.
    joined = run((6., -2.08), landing, [ramp])
    assert joined.path_id == route.path_id and joined.reason == 'cache_trim'
    assert abs(joined.path_start_s - 3.) < .05
    run(landing, west, [down])
    run(foot, top, [up])
    run(top, foot, [down])
    run(top, west, [down, down])
    run(east, top, [ramp, up])


if __name__ == '__main__':
    rclpy.init()
    try:
        check()
    finally:
        rclpy.shutdown()
