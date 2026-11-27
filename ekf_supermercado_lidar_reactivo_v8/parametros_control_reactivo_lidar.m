function cfg = parametros_control_reactivo_lidar()
% Parametros del controlador reactivo v8, solo LiDAR para obstaculos.
% IMPORTANTE: FOV -135..135 grados NO confirmado por ApoloPort.pdf.
% Verificar con diagnostico_lidar_apolo antes de mover el robot.
cfg.numHacesEsperados = 541;
cfg.angMin = -135*pi/180;
cfg.angMax = 135*pi/180;
cfg.invertirHaces = false;
cfg.yawSensor = 0;
cfg.laserX = 0.10;                % XML: avance respecto al centro del robot
cfg.laserY = 0;
cfg.rangoMax = 30;
cfg.rangoEvaluar = 6;            % puntos cercanos para el chequeo predictivo
cfg.minDist = 0.04;
cfg.fraccionFrenteMin = 0.55;    % si falla, no mover
cfg.sectorFrontal = 25*pi/180;  % para diagnostico_lidar_apolo

% Huella conservadora del robot: radio aproximado mas margen.
% AJUSTAR a las dimensiones reales del Pioneer3AT de tu simulador.
cfg.radioSeguridad = 0.44;       % m, radio de inflado del cuerpo
cfg.margenCritico = 0.015;       % evita movimiento si ya esta demasiado cerca
cfg.horizonte = 1.0;             % s, prediccion local de posible colision
cfg.pasoPrediccion = 0.10;       % s

cfg.vMax = 0.20;
cfg.vBorde = 0.115;             % el rodeo DEBE poder avanzar aunque vRef=0
cfg.vMinBorde = 0.045;
cfg.wMax = 0.85;
cfg.wGiro = 0.70;
cfg.kMeta = 1.5;
cfg.kPared = 1.35;
cfg.distanciaPared = 0.80;      % distancia lateral deseada [m]
cfg.paredPerdida = 2.40;        % m, ausencia de pared lateral cercana
cfg.wBuscarPared = 0.16;        % rad/s, busqueda suave sin giros bruscos

% Distancia libre A PARTIR DE LA HUELLA del robot, no rayo crudo.
cfg.dRalentizar = 1.30;         % empieza frenada suave
cfg.dEvasion = 0.88;            % entra en seguimiento de borde
cfg.dParada = 0.26;             % detiene avance y gira si puede
cfg.dCodo = 0.65;               % cerca del obstaculo, manda giro mas fuerte
cfg.tMinBorde = 2.0;            % evita cambios de estado demasiado rapidos
cfg.progresoSalida = 0.15;      % salir de borde solo tras progresar hacia meta
cfg.distanciaVistaMeta = 1.7;   % comprueba corredor visible hacia meta
cfg.tMaxBorde = 65;             % bloqueo seguro si no encuentra salida
cfg.umbralLado = 0.17;          % m, preferencia de un lado frente al otro
end
