function [client, world, sim_settings] = carla_client(s)
%CARLA_CLIENT  Connect to CARLA and configure the world for synchronous simulation.
%
%   MATLAB is the main driver.  CARLA is accessed via the Python engine
%   (py.carla.*).  This function mirrors python_port/src/simulation/carla_client.py.
%
%   Inputs:
%       s  - settings struct (from config/settings.m)
%
%   Outputs:
%       client       - py.carla.Client handle
%       world        - py.carla.World handle
%       sim_settings - original world settings (for cleanup)

    fprintf('Connecting to CARLA at %s:%d ...\n', s.CARLA_HOST, s.CARLA_PORT);

    client = py.carla.Client(s.CARLA_HOST, s.CARLA_PORT);
    client.set_timeout(s.CARLA_TIMEOUT);
    world = client.load_world(s.CARLA_MAP);

    % Disable buildings layer for performance (matches Python port)
    try
        world.unload_map_layer(py.getattr(py.carla.MapLayer, 'Buildings'));
    catch
        % Some CARLA builds may not support unload_map_layer
    end

    % Configure synchronous mode with fixed delta time
    sim_settings = world.get_settings();
    sim_settings.synchronous_mode = true;
    sim_settings.fixed_delta_seconds = s.FIXED_DELTA_SECONDS;
    world.apply_settings(sim_settings);

    fprintf('CARLA world loaded: %s (sync mode, dt=%.3f s)\n', ...
        s.CARLA_MAP, s.FIXED_DELTA_SECONDS);
end