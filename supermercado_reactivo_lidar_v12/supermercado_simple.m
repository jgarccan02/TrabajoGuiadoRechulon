function supermercado_simple()
% SUPERMERCADO_SIMPLE - A* + EKF + evasion reactiva con LiDAR
%
% El robot va al centro de un lateral de cada estanteria y vuelve a la base.
% Se repite para las 8 estanterias (16 trayectos).
%
% Solo hacen falta este archivo, supermercado_apolo.xml y las funciones
% apolo*.m instaladas con el simulador. Ejecutar: supermercado_simple
%
% Para ver las rutas sin mover el robot, poner soloPlanificar = true.
% El LiDAR tiene FOV de 270 grados, de -135 (derecha) a +135 (izquierda).
% IMPORTANTE: las medidas LiDAR NO se incorporan al mapa A*.
% A* se calcula una sola vez por etapa; el LiDAR rodea obstaculos localmente.

clc; close all;
robot = 'Pioneer3AT';
laser = 'LMS100';
carpetaApolo = 'C:\Users\Usuarie\Desktop\Apolo\Matlab';
if isfolder(carpetaApolo), addpath(carpetaApolo); end

soloPlanificar = false;  % true: mostrar las 16 rutas sin usar Apolo
base = [8.8117; 4.2; pi/2];
res = 0.20;             % tamano de celda de A* [m]
margen = 0.72;          % margen de seguridad alrededor de los obstaculos [m]
separacion = 0.99;      % distancia al lateral de la estanteria [m]
vMax = 0.20;            % velocidad maxima [m/s]
dt = 0.10;              % paso del control [s]
subpasos = 5;           % una actualizacion EKF cada 0.5 s
radioLlegada = 0.28;
maxPasosEtapa = 650;
% Si el robot no consigue avanzar, se detiene y guarda un diagnostico.
segundosSinAvance = 20;

% Obstaculo que se mueve. NO forma parte del mapa del A*.
% Se vera como una caja naranja en Apolo.
activarMovil = true;
movil.nombre = 'OBSTACULO_MOVIL';
movil.y = 5.45;           % delante de los pasillos hacia E2 y E3
movil.xMin = 8.10;        % extremos del recorrido horizontal
movil.xMax = 8.75;
movil.velocidad = 0.075;  % m/s: despacio para que el LiDAR reaccione
movil.distMinima = 0.85; % no acercar la caja al robot al moverla

% LiDAR: angulos y huella aproximada del robot.
% Angulos confirmados: barrido desde la derecha hasta la izquierda.
lidar.angMin = -135*pi/180;
lidar.angMax = 135*pi/180;
lidar.radio = 0.44;
lidar.laserX = 0.10;
lidar.distParada = 0.38;   % distancia LIBRE desde el cuerpo para detenerse
lidar.distFreno = 1.20;    % comienza a frenar aqui
lidar.distGiro = 0.70;     % si hay poco espacio delante, gira en el sitio
lidar.paredDeseada = 0.75; % distancia lateral aproximada al obstaculo

carpeta = fileparts(mfilename('fullpath'));
xml = fullfile(carpeta, 'supermercado_apolo.xml');
if ~isfile(xml), error('Falta supermercado_apolo.xml en esta carpeta.'); end
[B, estanterias, obstaculos] = leerXML(xml);
mapaBase = hacerMapa(obstaculos, res, margen);
% leerXML solo agrega ESTANTERIA y CAJA al mapa. OBSTACULO_MOVIL queda fuera.

% Elegir un lateral accesible de cada estanteria, y regresar a base.
metas = zeros(16,2);
for i = 1:8
    opciones = ladosEstanteria(estanterias(i,:), separacion);
    mejorCoste = inf;
    for j = 1:2
        [ruta, coste] = astar(mapaBase, base(1:2)', opciones(j,:));
        if ~isempty(ruta) && coste < mejorCoste
            mejorCoste = coste;
            metas(2*i-1,:) = opciones(j,:);
        end
    end
    if ~isfinite(mejorCoste)
        error('No hay camino libre a la estanteria %d.', i);
    end
    metas(2*i,:) = base(1:2)';
    fprintf('Estanteria %d: destino (%.2f, %.2f), %.2f m desde base\n', ...
        i, metas(2*i-1,1), metas(2*i-1,2), mejorCoste);
end

if soloPlanificar
    figure(1); clf; dibujarMapa(obstaculos, base, metas);
    for i = 1:8
        [r,~] = astar(mapaBase,base(1:2)',metas(2*i-1,:));
        plot(r(:,1),r(:,2),'b-');
    end
    title('Rutas A* a las 8 estanterias (ida y vuelta por la misma ruta)');
    return;
end

if exist('apoloGetLaserData','file')==0
    error('No se encuentran las funciones apolo*.m. Revisa carpetaApolo.');
end
barridoInicial = apoloGetLaserData(laser);
fprintf('LiDAR: %d haces, FOV 270 grados.\n',numel(barridoInicial));
if numel(barridoInicial)~=541
    warning('El barrido no tiene 541 haces. Comprueba los angulos configurados.');
end
if ~apoloPlaceMRobot(robot,[base(1:2)' 0],base(3))
    error('Apolo no ha podido colocar el robot en la base.');
end
apoloResetOdometry(robot,base');

% La caja existe en el XML; MATLAB cambia su posicion cada 0.1 s.
% Esta orden no comprueba colisiones. Por eso se limita su movimiento
% cuando el robot esta demasiado cerca.
posMovil = [8.25; movil.y];
sentidoMovil = 1;
if activarMovil
    if exist('apoloPlaceXYZ','file')==0
        error('Falta apoloPlaceXYZ.m en la carpeta de Apolo.');
    end
    apoloPlaceXYZ(movil.nombre,posMovil(1),posMovil(2),0);
end
apoloUpdate();
odoAnterior = apoloGetOdometry(robot); odoAnterior = odoAnterior(:);
assert(numel(odoAnterior)==3,'La odometria debe tener 3 valores.');

% EKF: se conserva la misma prediccion y correccion que funcionaban en V11.
X = base + [0.20;-0.20;0.10];
P = diag([0.05,0.05,0.01]);
Xodo = base;
Q = diag([1.1107e-4,2.9596e-5]);
R = diag([1.6250e-4,2.9957e-4]);

% Historicos para graficas. No intervienen en el control.
realHist = []; ekfHist = []; odoHist = [];
velHist = []; libreHist = []; etapaHist = []; evasionHist = [];
movilHist = [];    % solo para dibujarlo; NO se usa en A*
totalBalizas = 0; motivo = ''; completadas = 0;

% ---------------------------------------------------------------
% MISION: A* fija un camino hasta la estanteria y el LiDAR se encarga
% de evitar los obstaculos que surjan por el camino SIN replantear.
% ---------------------------------------------------------------
for etapa = 1:16
    destino = metas(etapa,:);
    [ruta, coste] = astar(mapaBase, X(1:2)', destino);
    if isempty(ruta)
        motivo = sprintf('Sin ruta A* para la etapa %d.',etapa);
        break;
    end
    indice = 2;
    evasion = struct('activo',false,'lado',1,'inicio',X(1:2), ...
                    'distInicio',inf,'pasos',0);
    posAvance = X(1:2);
    pasosQuieto = 0;
    fprintf('\nEtapa %d/16: ruta A* de %.2f m (SIN replanificar)\n', ...
            etapa, coste);

    for paso = 1:maxPasosEtapa
        pose = X; sumaV = 0; libre = inf;
        errorMovimiento = false;
        barrido = []; u = [0 0]; infoLidar = struct();

        % Cada ciclo EKF tiene 5 movimientos de 0.1 s.
        for s = 1:subpasos
            % La caja se mueve, pero JAMAS se anade al mapa de A*.
            if activarMovil
                xNuevo = posMovil(1) + sentidoMovil*movil.velocidad*dt;
                if xNuevo >= movil.xMax
                    xNuevo = movil.xMax; sentidoMovil = -1;
                elseif xNuevo <= movil.xMin
                    xNuevo = movil.xMin; sentidoMovil = 1;
                end
                if norm(pose(1:2)-[xNuevo;movil.y]) > movil.distMinima
                    posMovil(1) = xNuevo;
                    apoloPlaceXYZ(movil.nombre,posMovil(1),posMovil(2),0);
                end
            end

            % Control de la ruta habitual (obtenida por A*).
            [vRef,wRef,indice,punto] = seguirRuta(pose,ruta,indice, ...
                                                 mapaBase,vMax);

            % Control de EVASION: solo utiliza el LiDAR, SIN A*.
            barrido = apoloGetLaserData(laser);
            [u,evasion,infoLidar] = controlarLidar( ...
                       barrido,pose,punto,vRef,wRef,evasion,lidar);
            if ~infoLidar.valido
                motivo = 'No hay suficientes medidas fiables del LiDAR.';
                errorMovimiento = true; break;
            end
            if ~apoloMoveMRobot(robot,u,dt)
                motivo = sprintf('Apolo ha rechazado el movimiento en etapa %d.',etapa);
                errorMovimiento = true; break;
            end
            apoloUpdate();
            sumaV = sumaV + u(1);
            libre = min(libre,infoLidar.libre);
            thMedio = pose(3)+u(2)*dt/2;
            pose = pose + [u(1)*dt*cos(thMedio); ...
                           u(1)*dt*sin(thMedio); u(2)*dt];
            pose(3) = normalizar(pose(3));
        end
        if errorMovimiento
            guardarDiagnostico(barrido,X,destino,ruta,indice,u,infoLidar,motivo);
            break;
        end

        % PREDICCION EKF: usa solo los incrementos de odometria.
        odo = apoloGetOdometry(robot); odo = odo(:);
        if numel(odo)~=3 || any(~isfinite(odo))
            motivo='Lectura de odometria invalida.'; break;
        end
        delta = odo(1:2)-odoAnterior(1:2);
        dd = hypot(delta(1),delta(2));
        dth = normalizar(odo(3)-odoAnterior(3));
        if sumaV < 1e-6, dd = 0; end
        if dd > 0.35
            motivo='Salto de odometria demasiado grande.'; break;
        end
        odoAnterior = odo;
        th = X(3)+dth/2;
        Xpred = X + [dd*cos(th);dd*sin(th);dth];
        Xpred(3) = normalizar(Xpred(3));
        A = [1 0 -dd*sin(th); 0 1 dd*cos(th); 0 0 1];
        G = [cos(th) -dd*sin(th)/2; sin(th) dd*cos(th)/2; 0 1];
        Ppred = A*P*A' + G*Q*G';
        thOdo = Xodo(3)+dth/2;
        Xodo = Xodo+[dd*cos(thOdo);dd*sin(thOdo);dth];
        Xodo(3)=normalizar(Xodo(3));

        % CORRECCION EKF: las balizas siguen siendo independientes
        % del barrido utilizado para evitar obstaculos.
        lm = apoloGetLaserLandMarks(laser);
        [X,P,nUsadas] = corregirEKF(Xpred,Ppred,lm,B,R);
        totalBalizas = totalBalizas + nUsadas;

        p = apoloGetLocationMRobot(robot); % solo para graficas
        realHist(:,end+1) = [p(1);p(2);p(4)]; %#ok<AGROW>
        ekfHist(:,end+1) = X;                  %#ok<AGROW>
        odoHist(:,end+1) = Xodo;               %#ok<AGROW>
        velHist(end+1) = sumaV/subpasos;       %#ok<AGROW>
        libreHist(end+1) = libre;              %#ok<AGROW>
        etapaHist(end+1) = etapa;              %#ok<AGROW>
        evasionHist(end+1) = double(evasion.activo); %#ok<AGROW>
        if activarMovil
            movilHist(:,end+1) = posMovil;     %#ok<AGROW>
        end

        distancia = norm(X(1:2)-destino(:));
        if distancia < radioLlegada
            fprintf('  Llegada al destino. Distancia: %.2f m\n',distancia);
            completadas = completadas+1;
            motivo = ''; break;
        end

        % Limite de seguridad: NO se repite A* para un obstaculo
        % dinamico. Si no puede avanzar, se guarda el barrido.
        if norm(X(1:2)-posAvance) > 0.16
            posAvance = X(1:2); pasosQuieto = 0;
        else
            pasosQuieto = pasosQuieto + 1;
        end
        if pasosQuieto*dt*subpasos >= segundosSinAvance
            motivo = sprintf('Sin avance en etapa %d: revisar LiDAR.',etapa);
            guardarDiagnostico(barrido,X,destino,ruta,indice,u,infoLidar,motivo);
            break;
        end
    end

    if completadas ~= etapa
        if isempty(motivo), motivo=sprintf('Tiempo agotado en etapa %d.',etapa); end
        fprintf('\nMISION INTERRUMPIDA: %s\n',motivo);
        break;
    end
end

if completadas==16
    fprintf('\nMISION TERMINADA: 8 estanterias y 8 regresos a base.\n');
end
fprintf('Etapas completadas: %d/16. Balizas utilizadas: %d\n',completadas,totalBalizas);
if activarMovil
    fprintf('La caja movil NO estaba incluida en el mapa inicial A*.\n');
end
if ~isempty(ekfHist)
    e=ekfHist-realHist; e(3,:)=normalizar(e(3,:));
    eo=odoHist-realHist; eo(3,:)=normalizar(eo(3,:));
    fprintf('RMSE EKF: x=%.4f, y=%.4f, theta=%.4f\n',sqrt(mean(e.^2,2)));
    fprintf('RMSE odometria: x=%.4f, y=%.4f, theta=%.4f\n',sqrt(mean(eo.^2,2)));
end

% Dos figuras: mapa + movimiento, y velocidades / distancias / etapas.
figure(1); clf; [hBase,hMetas]=dibujarMapa(obstaculos,base,metas);
if ~isempty(realHist)
    hReal=plot(realHist(1,:),realHist(2,:),'k-');
    hOdo=plot(odoHist(1,:),odoHist(2,:),'g:');
    hEKF=plot(ekfHist(1,:),ekfHist(2,:),'r-');
    if ~isempty(movilHist)
        % Solo una ayuda visual: NO aparece en el mapa de ocupacion A*.
        hMovil = plot(movilHist(1,:),movilHist(2,:),'--', ...
            'Color',[1 0.4 0], 'LineWidth',1.5);
        plot(movilHist(1,end),movilHist(2,end),'s', ...
            'Color',[1 0.4 0],'MarkerFaceColor',[1 0.4 0]);
        legend([hBase,hMetas,hReal,hOdo,hEKF,hMovil], ...
            {'Base','Objetivos','Real','Odometria','EKF','Caja movil'}, ...
            'Location','southoutside');
    else
        legend([hBase,hMetas,hReal,hOdo,hEKF], ...
            {'Base','Objetivos','Real','Odometria','EKF'},'Location','southoutside');
    end
end
title(sprintf('Visitas: %d/16 etapas completadas',completadas));
figure(2); clf;
t=(1:numel(velHist))*dt*subpasos;
subplot(4,1,1); plot(t,velHist); ylabel('v (m/s)'); grid on;
subplot(4,1,2); plot(t,libreHist); ylabel('LiDAR libre (m)'); grid on;
subplot(4,1,3); stairs(t,evasionHist); ylim([-0.1 1.1]); ylabel('Evasion'); grid on;
subplot(4,1,4); stairs(t,etapaHist); ylabel('Etapa'); xlabel('Tiempo (s)'); grid on;
end

% ================================================================
% FUNCIONES AUXILIARES (en este mismo archivo para no tener 20 ficheros)
% ================================================================

function a=normalizar(a)
a=atan2(sin(a),cos(a));
end

function [B,est,obst]=leerXML(archivo)
% Lee balizas y rectangulos de estanterias/cajas del XML de Apolo.
doc=xmlread(archivo);
lm=doc.getElementsByTagName('LandMark');
B=nan(lm.getLength(),2);
for i=0:lm.getLength()-1
    nodo=lm.item(i); id=str2double(char(nodo.getAttribute('mark_id')));
    p=leer3(nodo.getElementsByTagName('position').item(0).getTextContent());
    if ~isfinite(id) || id<1 || id>size(B,1) || id~=floor(id)
        error('ID de baliza incorrecto en el XML.');
    end
    B(id,:)=p(1:2)';
end
if any(~isfinite(B(:))),error('Faltan IDs de balizas en el XML.');end
pr=doc.getElementsByTagName('PrismaticPart');
est=zeros(0,4); cajas=zeros(0,4);
for i=0:pr.getLength()-1
    nodo=pr.item(i); nombre=char(nodo.getAttribute('name'));
    if ~contains(nombre,'ESTANTERIA') && ~contains(nombre,'CAJA'),continue;end
    pos=leer3(nodo.getElementsByTagName('position').item(0).getTextContent());
    texto=char(nodo.getElementsByTagName('vertex').item(0).getTextContent());
    partes=regexp(texto,'\{[^}]+\}','match'); V=zeros(numel(partes),2);
    for j=1:numel(partes)
        xyz=leer3(partes{j}); V(j,:)=xyz(1:2)';
    end
    r=[pos(1)+min(V(:,1)),pos(1)+max(V(:,1)), ...
       pos(2)+min(V(:,2)),pos(2)+max(V(:,2))];
    if contains(nombre,'ESTANTERIA'),est(end+1,:)=r; %#ok<AGROW>
    else,cajas(end+1,:)=r; %#ok<AGROW>
    end
end
if size(est,1)~=8 || size(cajas,1)~=2
    error('El XML debe tener 8 estanterias y 2 cajas.');
end
[~,orden]=sortrows([(est(:,3)+est(:,4))/2, (est(:,1)+est(:,2))/2]);
est=est(orden,:);
obst=[est;cajas];
end

function p=leer3(t)
p=sscanf(regexprep(char(t),'[{}]',''),'%f,%f,%f');
if numel(p)~=3, error('Coordenadas incorrectas en el XML.');end
end

function mapa=hacerMapa(obst,res,margen)
mapa.res=res; mapa.nx=ceil(16/res); mapa.ny=ceil(17/res);
[x,y]=meshgrid(((1:mapa.nx)-0.5)*res,((1:mapa.ny)-0.5)*res);
ocupada=x<margen | x>16-margen | y<margen | y>17-margen;
for i=1:size(obst,1)
    r=obst(i,:);
    ocupada=ocupada | (x>=r(1)-margen & x<=r(2)+margen & ...
        y>=r(3)-margen & y<=r(4)+margen);
end
mapa.ocupada=ocupada;
mapa.margen=margen;
end

function lados=ladosEstanteria(r,separacion)
y=(r(3)+r(4))/2;
lados=[r(1)-separacion y; r(2)+separacion y];
end

function [fila,col]=celda(mapa,p)
fila=0; col=0;
if any(~isfinite(p(1:2))) || p(1)<0 || p(1)>=16 || p(2)<0 || p(2)>=17
    return;
end
col=floor(p(1)/mapa.res)+1;
fila=floor(p(2)/mapa.res)+1;
end

function libre=segmentoLibre(mapa,a,b)
% Evitar diagonales que corten estanterias: probar puntos del segmento.
a=a(:);b=b(:); n=max(2,ceil(norm(b-a)/(mapa.res/5))+1);
libre=true;
for t=linspace(0,1,n)
    p=a+t*(b-a); [f,c]=celda(mapa,p);
    if f<1 || mapa.ocupada(f,c),libre=false;return;end
end
end

function [camino,coste]=astar(mapa,inicio,fin)
% A* en 8 direcciones, sin cortar esquinas. Camino en metros.
camino=[]; coste=inf;
[fi,ci]=celda(mapa,inicio);[fg,cg]=celda(mapa,fin);
if fi==0 || fg==0 || mapa.ocupada(fi,ci) || mapa.ocupada(fg,cg),return;end
sz=size(mapa.ocupada); N=numel(mapa.ocupada);
ini=sub2ind(sz,fi,ci); meta=sub2ind(sz,fg,cg);
g=inf(N,1); f=inf(N,1); previo=zeros(N,1);
abierto=false(N,1); cerrado=false(N,1);
g(ini)=0; f(ini)=hypot(cg-ci,fg-fi)*mapa.res; abierto(ini)=true;
vecinos=[-1 0;1 0;0 -1;0 1;-1 -1;-1 1;1 -1;1 1];
while any(abierto)
    inds=find(abierto);[~,j]=min(f(inds));actual=inds(j);
    if actual==meta,break;end
    abierto(actual)=false; cerrado(actual)=true;
    [r,c]=ind2sub(sz,actual);
    for k=1:8
        dr=vecinos(k,1);dc=vecinos(k,2);nr=r+dr;nc=c+dc;
        if nr<1 || nc<1 || nr>sz(1) || nc>sz(2),continue;end
        if mapa.ocupada(nr,nc),continue;end
        if dr~=0 && dc~=0 && (mapa.ocupada(r+dr,c) || mapa.ocupada(r,c+dc))
            continue;
        end
        vecino=sub2ind(sz,nr,nc);
        if cerrado(vecino),continue;end
        nuevo=g(actual)+hypot(dr,dc)*mapa.res;
        if nuevo<g(vecino)
            previo(vecino)=actual; g(vecino)=nuevo;
            f(vecino)=nuevo+hypot(cg-nc,fg-nr)*mapa.res;
            abierto(vecino)=true;
        end
    end
end
if ~isfinite(g(meta)),return;end
indices=meta;
while indices(1)~=ini
    p=previo(indices(1));
    if p==0,camino=[];return;end
    indices=[p;indices]; %#ok<AGROW>
end
[filas,cols]=ind2sub(sz,indices);
camino=[inicio(:)';[(cols-.5)*mapa.res,(filas-.5)*mapa.res];fin(:)'];
camino=camino([true;any(abs(diff(camino))>1e-10,2)],:);
for k=2:size(camino,1)
    if ~segmentoLibre(mapa,camino(k-1,:),camino(k,:))
        camino=[];coste=inf;return;
    end
end
% Quitar puntos intermedios que estan en linea de vision libre.
suave=camino(1,:); i=1;
while i<size(camino,1)
    j=size(camino,1);
    while j>i+1 && ~segmentoLibre(mapa,camino(i,:),camino(j,:))
        j=j-1;
    end
    suave=[suave;camino(j,:)]; %#ok<AGROW>
    i=j;
end
camino=suave;
coste=sum(hypot(diff(camino(:,1)),diff(camino(:,2))));
end

function [v,w,indice,punto]=seguirRuta(X,ruta,indice,mapa,vMax)
% Sigue una ruta A* FIJA. Si el robot se separa de la ruta al esquivar
% un obstaculo, intenta incorporarse al punto mas avanzado visible.
n=size(ruta,1); indice=min(max(indice,2),n);
while indice<n && norm(X(1:2)-ruta(indice,:)')<0.24
    indice=indice+1;
end
for j=indice+1:n
    if segmentoLibre(mapa,X(1:2),ruta(j,:))
        indice=j;
    else
        break;
    end
end
punto=ruta(indice,:)';
D=punto-X(1:2);
dist=norm(D);
errorAng=normalizar(atan2(D(2),D(1))-X(3));
w=max(-0.75,min(0.75,1.8*errorAng));
v=vMax*max(0,cos(errorAng));
if abs(errorAng)>pi/3
    v=0;
elseif abs(errorAng)>pi/4
    v=min(v,0.07);
end
if indice==n, v=min(v,0.8*dist); end
end

function [u,estado,info]=controlarLidar(barrido,X,punto,vRef,wRef,estado,cfg)
% Control reactivo sencillo:
% 1. Sigue la ruta mientras el LiDAR detecta paso libre.
% 2. Si ve un obstaculo delante, ELIGE un lado y lo mantiene.
% 3. Rodea el obstaculo manteniendolo a un lado.
% 4. Cuando puede ver el siguiente punto, regresa a la ruta A*.
%
% NO modifica el mapa, NO llama a A*, NO usa la posicion real.
u=[0 0];
info=struct('valido',false,'libre',NaN,'evitando',estado.activo);
if ~isnumeric(barrido) || ~isvector(barrido) || numel(barrido)<40
    return;
end
r=double(barrido(:));
r(isinf(r)&r>0)=30; % sin deteccion = lejos
ang=linspace(cfg.angMin,cfg.angMax,numel(r))';
validos=isfinite(r)&r>0.04;
if sum(validos & abs(ang)<25*pi/180) < ...
        0.55*sum(abs(ang)<25*pi/180)
    return;
end
info.valido=true;

% Puntos detectados expresados respecto al CENTRO del robot.
sel=validos&r<5;
px=cfg.laserX+r(sel).*cos(ang(sel));
py=r(sel).*sin(ang(sel));

% Distancia libre frontal descontando el radio del robot.
frente=distanciaLibre(px,py,0,cfg.radio);
info.libre=frente;

D=punto-X(1:2);
dist=norm(D);
errorAng=normalizar(atan2(D(2),D(1))-X(3));
% Comprobar si existe un corredor de paso en direccion a la ruta.
corredor=distanciaLibre(px,py,errorAng,cfg.radio+0.08);
direcLibre=corredor>min(1.20,max(0.45,dist));

% Activar la evasion si se va hacia un obstaculo cercano.
if ~estado.activo && frente<1.05 && abs(errorAng)<pi/3
    estado.activo=true;
    estado.inicio=X(1:2);
    estado.distInicio=dist;
    estado.pasos=0;
    izq=puntuacionLado(r,ang,1);
    der=puntuacionLado(r,ang,-1);
    if (izq>1.5 && der>1.5) || abs(izq-der)<0.20
        % Si caben ambos caminos, preferir el lado del objetivo.
        if errorAng>=0, estado.lado=1; else, estado.lado=-1; end
    elseif izq>der
        estado.lado=1;
    else
        estado.lado=-1;
    end
    fprintf('  LiDAR: obstaculo; rodeando por %s.\n', ...
        palabraLado(estado.lado));
end

if estado.activo
    estado.pasos=estado.pasos+1;

    % Se deja de rodear cuando el camino hacia la ruta esta despejado.
    avance=estado.distInicio-dist;
    desvio=norm(X(1:2)-estado.inicio);
    if estado.pasos>10 && direcLibre && frente>0.95 && ...
            (avance>0.20 || desvio>0.70)
        estado.activo=false;
        fprintf('  LiDAR: vuelvo a la ruta A*.\n');
    end
end

if ~estado.activo
    v=max(0,min(0.20,vRef));
    w=wRef;
    % Frenado progresivo aunque aun no se haya activado la evasion.
    factor=max(0,min(1,(frente-cfg.distParada)/ ...
                            (cfg.distFreno-cfg.distParada)));
    v=v*factor;
else
    if frente<cfg.distGiro
        % Demasiado cerca: detener avance y orientarse hacia lado libre.
        v=0;
        w=0.65*estado.lado;
    else
        % Seguir el borde del obstaculo. El obstaculo queda al lado
        % contrario al giro inicial.
        ladoPared=-estado.lado;
        lateral=distanciaLateral(r,ang,ladoPared);
        if isfinite(lateral)
            w=1.2*estado.lado*(cfg.paredDeseada-lateral);
        else
            % Si ya no se ve el borde, acercarse suavemente a la meta.
            w=max(-0.30,min(0.30,0.7*errorAng));
        end
        if frente<1.15, w=w+0.5*estado.lado*(1.15-frente); end
        w=max(-0.7,min(0.7,w));
        factor=max(0,min(1,(frente-cfg.distParada)/0.9));
        v=0.13*factor;
    end
end

% Proteccion final con la huella del robot durante el proximo segundo.
% Nunca manda el comando si la trayectoria calculada se aproxima
% demasiado a los puntos medidos por el LiDAR.
radioSeguro=cfg.radio+0.05;
for intento=1:10
    if trayectoriaSegura(px,py,v,w,radioSeguro),break;end
    v=v/2;
end
if ~trayectoriaSegura(px,py,v,w,radioSeguro),v=0;end
if ~trayectoriaSegura(px,py,0,w,radioSeguro)
    w=0;v=0; % ni siquiera es seguro girar
end
u=[v w];
info.evitando=estado.activo;
end

function libre=distanciaLibre(px,py,angulo,radio)
% Distancia recorrible por el centro del robot en una direccion dada.
X=px*cos(angulo)+py*sin(angulo);
Y=-px*sin(angulo)+py*cos(angulo);
idx=X>0 & abs(Y)<radio;
if any(idx)
    libre=min(X(idx)-sqrt(max(0,radio^2-Y(idx).^2)));
else
    libre=30;
end
libre=max(0,libre);
end

function dist=distanciaLateral(r,ang,lado)
% Busca la pared/obstaculo lateral en el intervalo 55..105 grados.
idx=lado*ang>55*pi/180 & lado*ang<105*pi/180 & ...
    r>0.04 & r<2.0 & isfinite(r);
if any(idx),dist=min(r(idx));else,dist=inf;end
end

function puntuacion=puntuacionLado(r,ang,lado)
% Cuanto mayor sea el valor, mas despejado esta ese lado.
idx=lado*ang>20*pi/180 & lado*ang<95*pi/180 & ...
    r>0.04 & isfinite(r);
if ~any(idx),puntuacion=0;return;end
val=sort(min(4,r(idx)));
puntuacion=val(max(1,ceil(numel(val)*0.25)));
end

function nombre=palabraLado(lado)
if lado>0,nombre='izquierda';else,nombre='derecha';end
end

function ok=trayectoriaSegura(px,py,v,w,radio)
% Comprueba el movimiento simulado durante 1.2 segundos.
ok=true;
for t=0:0.1:1.2
    if abs(w)<1e-8
        x=v*t;y=0;
    else
        x=(v/w)*sin(w*t);
        y=(v/w)*(1-cos(w*t));
    end
    if any((px-x).^2+(py-y).^2<=radio^2)
        ok=false;return;
    end
end
end

function [X,P,usadas]=corregirEKF(X,P,lm,B,R)
% EKF con distancia y angulo de las balizas; descarta medidas anormales.
usadas=0; P=(P+P')/2;
if isempty(lm),return;end
if numel(lm)==1
    ids=lm.id(:);dist=lm.distance(:);ang=lm.angle(:);
else
    ids=[lm.id]';dist=[lm.distance]';ang=[lm.angle]';
end
ids=double(ids(:)); dist=double(dist(:)); ang=double(ang(:));
if numel(ids)~=numel(dist) || numel(ids)~=numel(ang),return;end
validos=isfinite(ids)&ids==fix(ids)&ids>=1&ids<=size(B,1)& ...
    isfinite(dist)&dist>0&isfinite(ang);
ids=ids(validos);dist=dist(validos);ang=ang(validos);
[ids,j]=unique(ids,'stable');dist=dist(j);ang=ang(j);
for i=1:numel(ids)
    th=X(3); xs=X(1)+0.1*cos(th); ys=X(2)+0.1*sin(th);
    dx=B(ids(i),1)-xs;dy=B(ids(i),2)-ys;
    q=dx^2+dy^2;
    if q<1e-10,continue;end
    r=sqrt(q);
    h=[r;atan2(dy,dx)-th];
    H=[-dx/r -dy/r 0.1*(dx*sin(th)-dy*cos(th))/r; ...
       dy/q -dx/q -1-0.1*(dx*cos(th)+dy*sin(th))/q];
    innov=[dist(i)-h(1);normalizar(ang(i)-h(2))];
    S=H*P*H'+R;
    nis=innov'*(S\innov);
    if ~isfinite(nis) || nis>13.8155,continue;end % NIS 99.9%, 2 DOF
    K=(P*H')/S;
    X=X+K*innov;X(3)=normalizar(X(3));
    J=eye(3)-K*H;
    P=J*P*J'+K*R*K';
    P=(P+P')/2;
    usadas=usadas+1;
end
end

function [hBase,hMetas]=dibujarMapa(obstaculos,base,metas)
hold on;axis equal;axis([0 16 0 17]);grid on;
for i=1:size(obstaculos,1)
    r=obstaculos(i,:);
    rectangle('Position',[r(1) r(3) r(2)-r(1) r(4)-r(3)], ...
        'FaceColor',[.83 .83 .83]);
end
hBase=plot(base(1),base(2),'bs','MarkerFaceColor','b');
hMetas=plot(metas(1:2:end,1),metas(1:2:end,2),'mp','MarkerFaceColor','m');
for i=1:8
    text(metas(2*i-1,1)+.10,metas(2*i-1,2)+.10,sprintf('E%d',i));
end
xlabel('X (m)');ylabel('Y (m)');
end

function guardarDiagnostico(barrido,X,destino,ruta,indice,u,infoLidar,motivo)
save('diagnostico_simple.mat','barrido','X','destino','ruta', ...
    'indice','u','infoLidar','motivo');
end
