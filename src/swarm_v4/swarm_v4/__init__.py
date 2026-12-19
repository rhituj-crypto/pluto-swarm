"""swarm_v4: Pluto swarm v4 pipeline (simulation only).

  nodes/       ROS 2 node wrappers (plant, camera, perception, estimator, executive, supervisor, metrics, logger)
  controller/  cascaded PID + coupled safety + FaultSupervisor (controller_node)
  planner/     formation planning (Hungarian slots, A*, travelling wave)       - no ROS
  state_layer/ GCS fusion filter + RGB-D perception                            - no ROS
  simulation/  6-DoF rigid body, RGB-D camera simulator                        - no ROS
  mission/     pure-Python end-to-end Mission (reference implementation)       - no ROS
"""
