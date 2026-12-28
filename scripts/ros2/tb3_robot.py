"""The TB3 waffle's SDF as `nav2_minimal_tb3_sim` has it, with two changes,
for `tb3_brain.launch.py` and `tb3_compare.py` (which hands it to Nav2's
`tb3_simulation_launch.py` as `robot_sdf`, so both navigators drive the
same robot):

- its IMU joined to the body: the SDF leaves `imu_link` without a joint,
  a loose body lying where the robot started, so the IMU reads no turn;
- Gazebo's pose publisher on the model: where the robot really is, on the
  Gazebo topic `TRUTH_TOPIC`, for scoring (AMCL's pose is what the robot
  believes, and a shove can make that wrong).
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory

NAME = "turtlebot3_waffle"
TRUTH_TOPIC = f"/model/{NAME}/pose"
IMU_JOINT = """<joint name="imu_joint" type="fixed">
        <parent>base_link</parent>
        <child>imu_link</child>
      </joint>

      """
TRUTH = """<plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_link_pose>false</publish_link_pose>
        <publish_model_pose>true</publish_model_pose>
        <use_pose_vector_msg>false</use_pose_vector_msg>
        <update_frequency>30</update_frequency>
      </plugin>

      """


def robot_sdf():
    """Path of a copy of the waffle's SDF (xacro) with the IMU joined and
    the pose publisher added."""
    with open(os.path.join(get_package_share_directory("nav2_minimal_tb3_sim"), "urdf", "gz_waffle.sdf.xacro")) as f:
        sdf = f.read()
    lidar = '<joint name="lidar_joint" type="fixed">'
    assert sdf.count(lidar) == 1 and "imu_joint" not in sdf and "<plugin" in sdf
    sdf = sdf.replace(lidar, IMU_JOINT + lidar)
    sdf = sdf.replace("<plugin", TRUTH + "<plugin", 1)
    if top := os.environ.get("TB3_TOP"):  # a slower robot (m/s)
        was = "<max_linear_velocity>0.46<"
        assert sdf.count(was) == 1
        sdf = sdf.replace(was, f"<max_linear_velocity>{float(top)}<")
    if hz := os.environ.get("TB3_SCAN_HZ"):  # a quicker laser (scans a second; 5)
        head, lidar, rest = sdf.partition('type="gpu_lidar">')
        was = "<update_rate>5</update_rate>"
        assert lidar and rest.index(was) < rest.index("</sensor>")
        sdf = head + lidar + rest.replace(was, f"<update_rate>{float(hz)}</update_rate>", 1)
    path = tempfile.mktemp(prefix="tb3_waffle_", suffix=".sdf.xacro")
    with open(path, "w") as f:
        f.write(sdf)
    return path
