"""在同一组代价地图、速度平滑和行为树上替换规划插件。"""
def configure(cfg,planner,controller,seed):
    ps=cfg['planner_server']['ros__parameters']
    if planner=='rrt':
        ps['GridBased']=dict(plugin='indoor_planners::RRTStar',seed=seed,
            max_iterations=2000,timeout_ms=300,robot_radius=.26,step_m=.45,cost_weight=2.)
    else:
        ps['GridBased'].update(allow_unknown=False,tolerance=0.)
    cs=cfg['controller_server']['ros__parameters']
    if controller=='dwb':
        limit=cs['FollowPath']['vx_max']
        cs['FollowPath']=dict(plugin='dwb_core::DWBLocalPlanner',
            min_vel_x=-.35,max_vel_x=limit,min_vel_y=0.,max_vel_y=0.,
            max_vel_theta=1.9,min_speed_xy=0.,max_speed_xy=limit,min_speed_theta=0.,
            acc_lim_x=2.5,acc_lim_y=0.,acc_lim_theta=3.2,
            decel_lim_x=-2.5,decel_lim_y=0.,decel_lim_theta=-3.2,
            vx_samples=20,vy_samples=1,vtheta_samples=40,sim_time=1.7,
            linear_granularity=.05,angular_granularity=.025,transform_tolerance=.1,
            xy_goal_tolerance=.25,trans_stopped_velocity=.05,
            short_circuit_trajectory_evaluation=True,stateful=True,
            critics=['RotateToGoal','Oscillation','BaseObstacle','GoalAlign',
                     'PathAlign','PathDist','GoalDist'],
            BaseObstacle=dict(scale=.02),PathAlign=dict(scale=32.,forward_point_distance=.1),
            GoalAlign=dict(scale=24.,forward_point_distance=.1),
            PathDist=dict(scale=32.),GoalDist=dict(scale=24.),
            RotateToGoal=dict(scale=32.,slowing_factor=5.,lookahead_time=-1.))
    return cfg
