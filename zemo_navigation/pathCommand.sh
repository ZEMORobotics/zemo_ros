CAP='CircularArc'
SLP='StraightLine'
RP='Rotation'


ControllerPlugin=$RP
X=-1.0
Y=1.0

ros2 action send_goal /follow_path nav2_msgs/action/FollowPath "{
  path: {
    header: {
      frame_id: 'map'
    },
    poses: [
      {
        header: {
          frame_id: 'map'
        },
        pose: {
          position: {
            x: $X,
            y: $Y,
            z: 0.0
          },
          orientation: {
            x: 0.0,
            y: 0.0,
            z: 0.382683,
            w: 0.923880
          }
        }
      }
    ]
  },
  controller_id: $ControllerPlugin,
  goal_checker_id: '',
  progress_checker_id: ''
}"
