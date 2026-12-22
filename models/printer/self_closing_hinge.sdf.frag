<plugin filename="static://gz::sim::systems::ApplyJointForce" name="gz::sim::systems::ApplyJointForce">
  <joint_name>door_hinge</joint_name>
</plugin>
<plugin filename="static://gz::sim::systems::PosePublisher" name="gz::sim::systems::PosePublisher">
  <publish_link_pose>true</publish_link_pose>
  <publish_sensor_pose>false</publish_sensor_pose>
  <publish_collision_pose>false</publish_collision_pose>
  <publish_visual_pose>false</publish_visual_pose>
  <publish_nested_model_pose>false</publish_nested_model_pose>
  <use_pose_vector_msg>false</use_pose_vector_msg>
  <static_publisher>false</static_publisher>
  <update_frequency>50</update_frequency>
  <topic>/printer/link_pose</topic>
</plugin>
<plugin filename="static://gz::sim::systems::TriggeredPublisher" name="gz::sim::systems::TriggeredPublisher">
  <input type="gz.msgs.Pose" topic="/printer/link_pose">
    <match field="name">"rebot_ground::printer::door_link"</match>
    <match field="orientation.z" tol="0.1305">0.0</match>
  </input>
  <output type="gz.msgs.Double" topic="/model/printer/joint/door_hinge/cmd_force">data: 0.4</output>
</plugin>
<plugin filename="static://gz::sim::systems::TriggeredPublisher" name="gz::sim::systems::TriggeredPublisher">
  <input type="gz.msgs.Pose" topic="/printer/link_pose">
    <match field="name">"rebot_ground::printer::door_link"</match>
    <match field="orientation.z" tol="0.1305" logic_type="negative">0.0</match>
  </input>
  <output type="gz.msgs.Double" topic="/model/printer/joint/door_hinge/cmd_force">data: 0.0</output>
</plugin>
<plugin filename="static://gz::sim::systems::TriggeredPublisher" name="gz::sim::systems::TriggeredPublisher">
  <input type="gz.msgs.Pose" topic="/printer/link_pose">
    <match field="name">"printer::door_link"</match>
    <match field="orientation.z" tol="0.1305">0.0</match>
  </input>
  <output type="gz.msgs.Double" topic="/model/printer/joint/door_hinge/cmd_force">data: 0.4</output>
</plugin>
<plugin filename="static://gz::sim::systems::TriggeredPublisher" name="gz::sim::systems::TriggeredPublisher">
  <input type="gz.msgs.Pose" topic="/printer/link_pose">
    <match field="name">"printer::door_link"</match>
    <match field="orientation.z" tol="0.1305" logic_type="negative">0.0</match>
  </input>
  <output type="gz.msgs.Double" topic="/model/printer/joint/door_hinge/cmd_force">data: 0.0</output>
</plugin>
