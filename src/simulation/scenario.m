function [vehicle, spawn] = scenario(world, s)
%SCENARIO  Spawn the ego vehicle and configure its physics.
%
%   Mirrors python_port/src/simulation/scenario.py and the ego-vehicle
%   setup section of simulation_carla_frenet_matlab.m.
%
%   Inputs:
%       world  - py.carla.World handle
%       s      - settings struct (from config/settings.m)
%
%   Outputs:
%       vehicle - py.carla.Actor (ego vehicle)
%       spawn   - py.carla.Transform (spawn transform)

    % Get blueprint and spawn points
    bp = world.get_blueprint_library().find(s.VEHICLE_BLUEPRINT);
    spawn_points = cell(world.get_map().get_spawn_points());
    spawn = spawn_points{s.SPAWN_POINT_INDEX};

    % Spawn ego vehicle
    vehicle = world.spawn_actor(bp, spawn);
    fprintf('Ego vehicle ''%s'' spawned at point %d.\n', ...
        s.VEHICLE_BLUEPRINT, s.SPAWN_POINT_INDEX);

    % Configure physics: set max brake torque (top-level, matches python_port)
    physics_control = vehicle.get_physics_control();
    py.setattr(physics_control, 'max_brake_torque', s.MAX_BRAKE_TORQUE);
    vehicle.apply_physics_control(physics_control);

    % NOTE: Initial velocity is set in main.m after traffic creation,
    % matching python_port/main.py (global frame: VX_REF along x-axis).
end
