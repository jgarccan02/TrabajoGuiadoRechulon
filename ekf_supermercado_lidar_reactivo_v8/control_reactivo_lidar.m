function [u, estado, d] = control_reactivo_lidar(barrido, vRef, wRef, estado, cfg, dt, pose, meta)
% CONTROL_REACTIVO_LIDAR v8: reaccion local con memoria y huella del robot.
% Usa SOLO apoloGetLaserData para detectar obstaculos.
% pose = estimacion 3x1 [x;y;theta]; meta = [x;y] o [] (modo circulo).
% Comportamiento: RUTA -> BORDE (seguir obstaculo) -> RUTA.
% Comprueba trayectoria barrida de un disco de radio conservador.
% No garantiza salida de laberintos, ni evita obstaculos fuera del FOV.
if nargin < 8, meta=[]; end
if nargin < 7 || isempty(pose) || numel(pose)<3
    error('Pasar pose estimada [x;y;theta] (sin usar la pose real).');
end
if ~isscalar(dt) || ~isfinite(dt) || dt<=0
    error('dt invalido');
end
pose=double(pose(:));
if isempty(estado), estado=struct(); end
if ~isfield(estado,'modo'), estado.modo='RUTA'; end
if ~isfield(estado,'sentido'), estado.sentido=1; end
if ~isfield(estado,'tBorde'), estado.tBorde=0; end
if ~isfield(estado,'distEntrada'), estado.distEntrada=Inf; end
if ~isfield(estado,'vAnterior'), estado.vAnterior=0; end
if ~isfield(estado,'nEntradas'), estado.nEntradas=0; end

u=[0 0];
d=struct('sensorOK',false,'dFrente',NaN,'dPasillo',NaN, ...
    'dIzquierda',NaN,'dDerecha',NaN,'modo','SIN LIDAR', ...
    'evadiendo',false,'v',0,'w',0,'minCentro',NaN);
if ~isnumeric(barrido) || ~isvector(barrido) || numel(barrido)<40 || ...
        ~all(isfinite(pose(1:3)))
    return; % parada segura
end
r=double(barrido(:));
if cfg.invertirHaces, r=flipud(r); end
r(isinf(r) & r>0)=cfg.rangoMax;
ok=isfinite(r) & r>=cfg.minDist;
r(ok & r>cfg.rangoMax)=cfg.rangoMax;
a=linspace(cfg.angMin,cfg.angMax,numel(r)).'+cfg.yawSensor;
frente=abs(a)<25*pi/180;
if sum(frente)<3 || sum(ok & frente)<cfg.fraccionFrenteMin*sum(frente)
    d.modo='SENSOR INSUFICIENTE';
    return; % no hacer movimiento ciego
end
d.sensorOK=true;
d.dFrente=min(r(ok & frente));
d.dIzquierda=mediana_sector(r,ok,a, 40*pi/180,115*pi/180);
d.dDerecha=mediana_sector(r,ok,a,-115*pi/180,-40*pi/180);

% Obstaculos medidos en el marco del CENTRO del robot (no del sensor).
obst=ok & r<cfg.rangoEvaluar;
px=cfg.laserX+r(obst).*cos(a(obst)) - cfg.laserY*sin(a(obst));
py=cfg.laserY+r(obst).*sin(a(obst));
d.minCentro=Inf;
if ~isempty(px), d.minCentro=min(hypot(px,py)); end
R=cfg.radioSeguridad;
if d.minCentro<R+cfg.margenCritico
    d.modo='PARADA PROXIMIDAD';
    estado.vAnterior=0;
    return;
end

% Avance libre aproximado para el disco inflado en un pasillo recto.
% Si |py|<R, el robot toca el punto en x=px-sqrt(R^2-py^2).
sel=px>0 & abs(py)<R;
dLibre=cfg.rangoMax;
if any(sel)
    dLibre=min(px(sel)-sqrt(max(0,R^2-py(sel).^2)));
end
dLibre=max(0,dLibre);
d.dPasillo=dLibre;

% Rumbo a meta, si existe. Nunca usa la pose real de Apolo.
conMeta=~isempty(meta) && numel(meta)>=2 && all(isfinite(meta(1:2)));
errMeta=0;
distMeta=Inf;
if conMeta
    meta=double(meta(:));
    distMeta=norm(meta(1:2)-pose(1:2));
    errMeta=wrap(atan2(meta(2)-pose(2),meta(1)-pose(1))-pose(3));
    wRuta=max(-cfg.wMax,min(cfg.wMax,cfg.kMeta*errMeta));
    vRuta=min(cfg.vMax,max(0,vRef));
    if abs(errMeta)>pi/2
        vRuta=0; % primero reorientar hacia la meta
    elseif abs(errMeta)>pi/3
        vRuta=min(vRuta,0.07);
    end
    vRuta=min(vRuta,0.7*distMeta);
else
    wRuta=max(-cfg.wMax,min(cfg.wMax,wRef));
    vRuta=max(0,min(cfg.vMax,vRef));
end

% Cambio RUTA -> BORDE: se fija el lado de giro una sola vez.
% No evadir una estanteria situada MAS ALLA de la meta alcanzable.
metaAccesible=conMeta && linea_libre_meta(px,py,a,ok,meta,pose,cfg);
if strcmp(estado.modo,'RUTA') && dLibre<cfg.dEvasion && ~metaAccesible
    li=d.dIzquierda; ld=d.dDerecha;
    if ~isfinite(li), li=0; end
    if ~isfinite(ld), ld=0; end
    if li>ld+cfg.umbralLado
        estado.sentido=1;
    elseif ld>li+cfg.umbralLado
        estado.sentido=-1;
    elseif conMeta && abs(errMeta)>0.05
        estado.sentido=sign(errMeta);
    end
    estado.modo='BORDE';
    estado.tBorde=0;
    estado.distEntrada=distMeta;
    estado.nEntradas=estado.nEntradas+1;
end

% Si la direccion de la meta vuelve a estar libre y se ha progresado,
% salir del seguimiento de pared. NUNCA solo por un pico de dFrente.
if strcmp(estado.modo,'BORDE')
    estado.tBorde=estado.tBorde+dt;
    if estado.tBorde>cfg.tMaxBorde
        estado.modo='BLOQUEADO';
    elseif conMeta && estado.tBorde>=cfg.tMinBorde && ...
            distMeta < estado.distEntrada-cfg.progresoSalida && ...
            linea_libre_meta(px,py,a,ok,meta,pose,cfg)
        estado.modo='RUTA';
    end
end
if strcmp(estado.modo,'BLOQUEADO')
    d.modo='BLOQUEADO';
    estado.vAnterior=0;
    return;
end

if strcmp(estado.modo,'RUTA')
    vDeseada=vRuta;
    wDeseada=wRuta;
    d.modo='RUTA';
else
    % Seguimiento de pared con lado persistente:
    % sentido +1 gira inicialmente izquierda, pared queda a derecha.
    signoPared=-estado.sentido;
    if signoPared<0
        lateral=d.dDerecha;
    else
        lateral=d.dIzquierda;
    end
    if ~isfinite(lateral)
        lateral=cfg.distanciaPared+0.40; % busqueda lenta del borde
    end
    vDeseada=cfg.vBorde; % NO depende del vRef de seguimiento de metas
    if lateral>cfg.paredPerdida
        wDeseada=-estado.sentido*cfg.wBuscarPared;
    else
        wDeseada=signoPared*cfg.kPared*(lateral-cfg.distanciaPared);
    end
    if dLibre<cfg.dCodo
        wDeseada=estado.sentido*cfg.wGiro;
        vDeseada=min(vDeseada,0.08);
    end
    if dLibre<=cfg.dParada
        vDeseada=0;
        wDeseada=estado.sentido*cfg.wGiro;
    end
    d.modo='BORDE';
end

% Ralentizacion continua; dLibre ya tiene en cuenta el radio del robot.
factor=max(0,min(1,(dLibre-cfg.dParada)/(cfg.dRalentizar-cfg.dParada)));
vDeseada=min(vDeseada,cfg.vMax*factor);
if strcmp(estado.modo,'BORDE') && factor>0 && dLibre>cfg.dCodo
    vDeseada=max(min(cfg.vMinBorde,cfg.vMax*factor),vDeseada);
end
wDeseada=max(-cfg.wMax,min(cfg.wMax,wDeseada));

% Comprobacion predictiva: la huella circular NO debe intersectar el
% conjunto de puntos LiDAR en ningun instante del siguiente horizonte.
% Reducir v antes de recurrir a giro en el sitio, o parar si no es seguro.
vPrueba=vDeseada;
for j=1:9
    if barrido_seguro(px,py,vPrueba,wDeseada,cfg)
        break;
    end
    vPrueba=vPrueba/2;
end
if ~barrido_seguro(px,py,vPrueba,wDeseada,cfg)
    vPrueba=0;
end
if ~barrido_seguro(px,py,0,wDeseada,cfg)
    wDeseada=0;
end
% Los cambios de velocidad se pueden mandar inmediatamente a la baja.
% No forzamos una aceleracion minima que contradiga al LiDAR.
u=[vPrueba,wDeseada];
if u(1)==0 && u(2)==0
    d.modo='PARADA SEGURA';
end
estado.vAnterior=u(1);
d.evadiendo=strcmp(estado.modo,'BORDE');
d.v=u(1); d.w=u(2);
end

function m=mediana_sector(r,ok,a,amin,amax)
sel=ok & a>=amin & a<=amax;
if sum(sel)<3, m=NaN; else, m=median(min(r(sel),4)); end
end
function y=wrap(x)
y=atan2(sin(x),cos(x));
end
function si=linea_libre_meta(px,py,ang,ok,meta,pose,cfg)
% Comprueba visualizacion de la direccion y corredor inflado a la meta.
si=false;
beta=wrap(atan2(meta(2)-pose(2),meta(1)-pose(1))-pose(3));
if beta<cfg.angMin+0.15 || beta>cfg.angMax-0.15, return; end
if sum(ok & abs(wrap(ang-beta))<12*pi/180)<5, return; end
along=px*cos(beta)+py*sin(beta);
trans=abs(-px*sin(beta)+py*cos(beta));
R=cfg.radioSeguridad;
valid=along>0 & trans<R;
libre=cfg.rangoMax;
if any(valid)
    libre=min(along(valid)-sqrt(max(0,R^2-trans(valid).^2)));
end
distMeta=norm(meta(1:2)-pose(1:2));
si=libre>min(cfg.distanciaVistaMeta,distMeta)+0.15;
end
function si=barrido_seguro(px,py,v,w,cfg)
si=true;
if isempty(px), return; end
R2=cfg.radioSeguridad^2;
tiempos=0:cfg.pasoPrediccion:cfg.horizonte;
for j=1:numel(tiempos)
    t=tiempos(j);
    if abs(w)<1e-9
        x=v*t; y=0;
    else
        x=v/w*sin(w*t);
        y=v/w*(1-cos(w*t));
    end
    if any((px-x).^2+(py-y).^2<=R2)
        si=false;
        return;
    end
end
end
