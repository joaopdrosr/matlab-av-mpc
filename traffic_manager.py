"""
Traffic Manager Module for CARLA Simulation
Manages dynamic agents (vehicles) in the simulation environment
"""

import numpy as np
import carla


def get_driving_lane_type():
    try:
        return getattr(carla.LaneType, "Driving")
    except Exception:
        try:
            return getattr(carla.LaneType(), "Driving")
        except Exception:
            return None


class TrafficManagerController:
    """
    Gerencia a criação e controle de veículos dinâmicos no ambiente CARLA.
    """
    
    def __init__(self, client, world, port=8000):
        """
        Inicializa o Traffic Manager.
        Args:
            client: Cliente CARLA
            world: Mundo CARLA
            port: Porta do Traffic Manager (default: 8000)
        """
        self.client = client
        self.world = world
        self.traffic_manager = client.get_trafficmanager(port)
        self.agents = []
        self.driving_lane_type = get_driving_lane_type()
        
        # Configuração padrão
        self.traffic_manager.set_synchronous_mode(True)
        self.traffic_manager.set_global_distance_to_leading_vehicle(2.0)
        
        # Blueprints de veículos disponíveis
        self.agent_blueprints = [
            "vehicle.audi.a2",
            "vehicle.citroen.c3",
            "vehicle.dodge.charger_2020",
            "vehicle.nissan.patrol",
            "vehicle.toyota.prius",
            "vehicle.chevrolet.impala",
            "vehicle.audi.etron",
            "vehicle.mercedes.coupe_2020",
            "vehicle.bmw.grandtourer",
            "vehicle.ford.mustang"
        ]
    
    def create_dense_traffic(self, lane_waypoints, verbose=True):
        """
        Cria tráfego denso distribuído em 4 faixas.
        
        Args:
            lane_waypoints: Lista de waypoints da rota
            verbose: Se True, imprime informações detalhadas
            
        Returns:
            Lista de agentes criados
        """
        if verbose:
            print("Criando tráfego denso com Traffic Manager...")
        
        # Configuração de tráfego denso: ~25 veículos distribuídos em 4 faixas
        agent_configs = self._get_dense_traffic_config()
        
        if verbose:
            print(f"Configurando {len(agent_configs)} veículos...")
        
        spawned_count = 0
        
        for i, config in enumerate(agent_configs):
            success = self._spawn_agent(
                i, config, lane_waypoints, verbose=(verbose and i % 5 == 0)
            )
            if success:
                spawned_count += 1
                if verbose and spawned_count % 5 == 0:
                    print(f"  {spawned_count} veículos spawned...")
        
        if verbose:
            self._print_traffic_summary(spawned_count)
        
        return self.agents
    
    def _get_dense_traffic_config(self):
        """
        Retorna configuração para tráfego denso em 4 faixas.
        """
        configs = []
        
        # Faixa 4 (extrema direita - faixa do ego) - ye ≈ 0
        for pos in [0.08, 0.25, 0.35, 0.48, 0.68]:
            configs.append({
                'position': pos,
                'speed_reduction': np.random.randint(30, 50),
                'lane_offset': 0,
                'lane_name': 'Faixa 4 (direita)'
            })
        
        # Faixa 3 (centro-direita) - ye ≈ -3.5
        for pos in [0.18, 0.25, 0.35, 0.65]:
            configs.append({
                'position': pos,
                'speed_reduction': np.random.randint(20, 40),
                'lane_offset': -1,
                'lane_name': 'Faixa 3 (centro-dir)'
            })
        
        # Faixa 2 (centro-esquerda) - ye ≈ -7.0
        for pos in [0.20, 0.30, 0.50, 0.70]:
            configs.append({
                'position': pos,
                'speed_reduction': np.random.randint(10, 30),
                'lane_offset': -2,
                'lane_name': 'Faixa 2 (centro-esq)'
            })
        
        # Faixa 1 (extrema esquerda) - ye ≈ -10.5
        for pos in [0.22, 0.52, 0.82]:
            configs.append({
                'position': pos,
                'speed_reduction': np.random.randint(10, 20),
                'lane_offset': -3,
                'lane_name': 'Faixa 1 (esquerda)'
            })
        
        return configs
    
    def _spawn_agent(self, agent_id, config, lane_waypoints, verbose=False):
        """
        Spawna um único agente no ambiente.
        
        Args:
            agent_id: ID do agente
            config: Dicionário com configuração do agente
            lane_waypoints: Lista de waypoints
            verbose: Se True, imprime erros
            
        Returns:
            True se spawn bem-sucedido, False caso contrário
        """
        agent_idx = int(len(lane_waypoints) * config['position'])
        agent_wp = lane_waypoints[agent_idx]
        
        # Navegar para a faixa desejada
        target_wp = self._get_target_lane(agent_wp, config['lane_offset'])
        
        # Criar transform com pequena variação longitudinal
        agent_transform = self._create_agent_transform(target_wp)
        
        # Tentar spawnar com múltiplas tentativas
        agent_vehicle = self._attempt_spawn(
            agent_id, agent_transform, target_wp, verbose
        )
        
        if agent_vehicle is None:
            return False
        
        # Configurar comportamento do agente
        self._configure_agent_behavior(agent_vehicle, config)
        
        # Adicionar à lista de agentes
        self.agents.append({
            'vehicle': agent_vehicle,
            'id': agent_id,
            'lane_offset': config['lane_offset'],
            'lane_name': config['lane_name'],
            'L': 4.5,  # Comprimento
            'W': 2.5   # Largura
        })
        
        return True
    
    def _get_target_lane(self, waypoint, lane_offset):
        """
        Retorna waypoint na faixa desejada.
        
        Args:
            waypoint: Waypoint inicial
            lane_offset: Offset de faixa (negativo = esquerda, positivo = direita)
            
        Returns:
            Waypoint na faixa alvo
        """
        target_wp = waypoint
        
        if lane_offset != 0:
            for _ in range(abs(lane_offset)):
                if lane_offset < 0:  # Esquerda
                    next_lane = target_wp.get_left_lane()
                else:  # Direita
                    next_lane = target_wp.get_right_lane()
                
                if next_lane and (
                    self.driving_lane_type is None
                    or next_lane.lane_type == self.driving_lane_type
                ):
                    target_wp = next_lane
                else:
                    break
        
        return target_wp
    
    def _create_agent_transform(self, waypoint):
        """
        Cria transform para o agente com pequena variação.
        
        Args:
            waypoint: Waypoint base
            
        Returns:
            Transform para spawnar o agente
        """
        agent_transform = carla.Transform(
            waypoint.transform.location,
            waypoint.transform.rotation
        )
        agent_transform.location.z += 0.5
        
        # Adicionar variação longitudinal
        forward_offset = np.random.uniform(-2.0, 2.0)
        forward_vector = agent_transform.get_forward_vector()
        agent_transform.location.x += forward_vector.x * forward_offset
        agent_transform.location.y += forward_vector.y * forward_offset
        
        return agent_transform
    
    def _attempt_spawn(self, agent_id, transform, waypoint, verbose=False):
        """
        Tenta spawnar veículo com múltiplas tentativas.
        
        Args:
            agent_id: ID do agente
            transform: Transform inicial
            waypoint: Waypoint base
            verbose: Se True, imprime erros
            
        Returns:
            Veículo spawnado ou None
        """
        bp_name = self.agent_blueprints[agent_id % len(self.agent_blueprints)]
        bp = self.world.get_blueprint_library().filter(bp_name)[0]
        
        spawn_attempts = 0
        agent_vehicle = None
        current_wp = waypoint
        current_transform = transform
        
        while agent_vehicle is None and spawn_attempts < 5:
            try:
                agent_vehicle = self.world.spawn_actor(bp, current_transform)
            except RuntimeError as e:
                spawn_attempts += 1
                # Tentar mais à frente
                next_wps = current_wp.next(8.0 * spawn_attempts)
                if next_wps:
                    current_wp = next_wps[0]
                    current_transform = carla.Transform(
                        current_wp.transform.location,
                        current_wp.transform.rotation
                    )
                    current_transform.location.z += 0.5
                else:
                    if verbose:
                        print(f"  Aviso: Não foi possível spawnar veículo {agent_id}: {e}")
                    break
        
        return agent_vehicle
    
    def _configure_agent_behavior(self, vehicle, config):
        """
        Configura comportamento do agente no Traffic Manager.
        
        Args:
            vehicle: Veículo CARLA
            config: Dicionário com configuração
        """
        # Ativar autopilot
        vehicle.set_autopilot(True, self.traffic_manager.get_port())
        
        # Configurar velocidade
        self.traffic_manager.vehicle_percentage_speed_difference(
            vehicle,
            config['speed_reduction']
        )
        
        # Comportamento de direção
        self.traffic_manager.auto_lane_change(vehicle, False)
        self.traffic_manager.distance_to_leading_vehicle(vehicle, 2.0)
        self.traffic_manager.ignore_lights_percentage(vehicle, 100)
    
    def _print_traffic_summary(self, spawned_count):
        """
        Imprime sumário do tráfego criado.
        """
        print(f"Tráfego denso criado: {spawned_count} veículos em 4 faixas")
        
        # Contar veículos por faixa
        lane_counts = {}
        for agent in self.agents:
            lane = agent['lane_name']
            lane_counts[lane] = lane_counts.get(lane, 0) + 1
        
        for lane, count in sorted(lane_counts.items()):
            print(f"  {lane}: ~{count} veículos")
        
        print(f"  MPC considerará apenas os 4 MAIS PRÓXIMOS")
    
    def get_closest_obstacles(self, ego_s, ego_ye, clcs, max_obstacles=4,
                             lookahead_distance=30, lateral_range=10.0):
        """
        Encontra os obstáculos mais próximos à frente do ego vehicle.
        
        Args:
            ego_s: Coordenada s do ego vehicle
            ego_ye: Coordenada ye do ego vehicle
            clcs: Sistema de coordenadas curvilíneas
            max_obstacles: Número máximo de obstáculos a retornar
            lookahead_distance: Distância máxima de busca à frente (m)
            lateral_range: Alcance lateral máximo (m)
        
        Returns:
            Lista de obstáculos ordenados por proximidade
        """
        obstacles = []
        
        for agent in self.agents:
            if not agent['vehicle'].is_alive:
                continue
            
            agent_transform = agent['vehicle'].get_transform()
            agent_location = agent_transform.location
            
            # Converter para coordenadas de Frenet
            try:
                agent_s, agent_ye = clcs.convert_to_curvilinear_coords(
                    agent_location.x,
                    agent_location.y
                )
            except:
                continue
            
            # Filtrar: apenas à frente e dentro do alcance lateral
            distance_ahead = agent_s - ego_s
            lateral_distance = abs(agent_ye - ego_ye)
            
            if -5 < distance_ahead < lookahead_distance and lateral_distance < lateral_range:
                obstacles.append({
                    'id': agent['id'],
                    's': agent_s,
                    'ye': agent_ye,
                    'distance_ahead': distance_ahead,
                    'lateral_distance': lateral_distance,
                    'L': agent['L'],
                    'W': agent['W'],
                    'vehicle': agent['vehicle'],
                    'lane': agent.get('lane_offset', 0)
                })
        
        # Ordenar por distância à frente
        obstacles.sort(key=lambda x: x['distance_ahead'])
        
        return obstacles[:max_obstacles]
    
    def destroy_all_agents(self, verbose=True):
        """
        Destrói todos os agentes criados.
        
        Args:
            verbose: Se True, imprime progresso
        """
        if verbose:
            print(f"Destruindo {len(self.agents)} agentes...")
        
        for agent in self.agents:
            if agent['vehicle'] is not None:
                try:
                    agent['vehicle'].destroy()
                except:
                    pass
        
        self.agents.clear()
        
        if verbose:
            print("✓ Todos os agentes destruídos")
    
    def shutdown(self):
        """
        Desliga o Traffic Manager adequadamente.
        """
        self.traffic_manager.shut_down()
