function supermercado_guia(modo, pedidos)
% SUPERMERCADO_GUIA - ventana para poder pedirle al robot que estas buscando
% Uso:
%   supermercado_guia                         abre la ventana con los productos
%   supermercado_guia('sinVentana', [3 14])   hace los pedidos 3 y 14 del
%       catalogo sin ventana (cada uno con su vuelta a la base). Util para
%       pruebas y para sacar graficas para la memoria.

% IMPORTANTE: Ejecutar iniciar.m antes que este, ya que tiene el path a las
% funciones de apolo

if nargin < 1, modo = 'ventana'; end
if nargin < 2, pedidos = []; end
conVentana = strcmp(modo, 'ventana');

%% Catalogo
%            producto    estanteria  lateral
catalogo = { 'Manzanas',          1,  'izq'
             'Naranjas',          1,  'der'
             'Leche',             2,  'izq'
             'Yogures',           2,  'der'
             'Pan',               3,  'izq'
             'Magdalenas',        3,  'der'
             'Agua',              4,  'izq'
             'Zumos',             4,  'der'
             'Arroz',             5,  'izq'
             'Pasta',             5,  'der'
             'Galletas',          6,  'izq'
             'Cereales',          6,  'der'
             'Detergente',        7,  'izq'
             'Suavizante',        7,  'der'
             'Pasta de dientes',  8,  'izq'
             'Gel de ducha',      8,  'der' };
nProd = size(catalogo, 1);

%% Configuracion
robot = 'Pioneer3AT';
laser = 'LMS100';

% Base: junto a la caja registradora izquierda (CAJA_01)
base = [6.15; 2.82; pi/2];
tEspera = 1.5; % segundos mirando el producto antes de volver
res = 0.20;  margen = 0.72;  separacion = 0.99;
vMax = 0.20;  dt = 0.10;  subpasos = 5;
radioLlegada = 0.28;  maxPasosEtapa = 650;  segundosSinAvance = 20;

lidar.angMin = -135*pi/180;  lidar.angMax = 135*pi/180;
lidar.radio = 0.44;  lidar.laserX = 0.10;
lidar.distParada = 0.38;  lidar.distFreno = 1.20;
lidar.distGiro = 0.70;  lidar.paredDeseada = 0.75;

Q = diag([1.1107e-4, 2.9596e-5]);
R = diag([1.6250e-4, 2.9957e-4]);

%% ---------------- Mapa y destinos ----------------
carpeta = fileparts(mfilename('fullpath'));
xml = fullfile(carpeta, '..', 'mundos', 'supermercado_obstaculo.xml');
if ~isfile(xml), error('Falta mundos/supermercado_obstaculo.xml.'); end
[B, estanterias, obstaculos] = leerXML(xml);
mapaBase = hacerMapa(obstaculos, res, margen);
[fb, cb] = celda(mapaBase, base);
if fb == 0 || mapaBase.ocupada(fb, cb)
    error('La base (%.2f, %.2f) cae en zona ocupada del mapa A*.', base(1), base(2));
end

% Para cada producto: punto de parada (a 'separacion' del lateral, a media
% altura de la estanteria) y punto al que mirar (el centro de ese lateral)
destinos = zeros(nProd, 2);  mirar = zeros(nProd, 2);
for k = 1:nProd
    e = estanterias(catalogo{k,2}, :);
    lados = ladosEstanteria(e, separacion);           % fila 1 izq, fila 2 der
    if strcmp(catalogo{k,3}, 'izq')
        destinos(k,:) = lados(1,:);  mirar(k,:) = [e(1), mean(e(3:4))];
    else
        destinos(k,:) = lados(2,:);  mirar(k,:) = [e(2), mean(e(3:4))];
    end
    if isempty(astar(mapaBase, base(1:2)', destinos(k,:)))
        error('No hay camino libre de la base a %s.', catalogo{k,1});
    end
end

%% ---------------- Apolo y estado inicial ----------------
if exist('apoloGetLaserData','file') == 0
    error('No se encuentran las funciones apolo*.m. Ejecuta iniciar.m.');
end
if ~apoloPlaceMRobot(robot, [base(1:2)' 0], base(3))
    error('Apolo no ha podido colocar el robot en la base.');
end
apoloResetOdometry(robot, base');
apoloUpdate();
odoAnterior = apoloGetOdometry(robot);  odoAnterior = odoAnterior(:);

X = base + [0.20; -0.20; 0.10];       % mismo arranque del EKF que supermercado_simple
P = diag([0.05, 0.05, 0.01]);

realHist = zeros(3,0);  ekfHist = zeros(3,0);
navegando = false;  pararPedido = false;  cerrarAlTerminar = false;

%% ---------------- Ventana ----------------
hFig = [];  hEstado = [];  hBotones = [];  hParar = [];
hRobot = [];  hRastro = [];  hDestino = [];  hRuta = [];
if conVentana
    crearVentana();
    escribir('Elige un producto y te llevo hasta el.');
else
    for iPedido = pedidos(:)'
        pedir(iPedido);
    end
    resumen();
end

%% ===================== FUNCIONES ANIDADAS =====================
    function crearVentana()
        hFig = figure('Name', 'Robot guia del supermercado', 'NumberTitle', 'off', ...
            'MenuBar', 'none', 'ToolBar', 'none', 'Color', [0.97 0.97 0.97], ...
            'Units', 'normalized', 'Position', [0.06 0.08 0.84 0.8], ...
            'CloseRequestFcn', @cerrarVentana);
        uicontrol(hFig, 'Style', 'text', 'Units', 'normalized', ...
            'Position', [0.02 0.93 0.30 0.05], 'String', 'Que estas buscando?', ...
            'FontSize', 14, 'FontWeight', 'bold', 'BackgroundColor', [0.97 0.97 0.97]);
        % Una fila por estanteria: lateral izquierdo | lateral derecho
        alto = 0.065;  hBotones = gobjects(nProd, 1);
        for k = 1:nProd
            fila = catalogo{k,2};  col = 1 + strcmp(catalogo{k,3}, 'der');
            hBotones(k) = uicontrol(hFig, 'Style', 'pushbutton', 'Units', 'normalized', ...
                'Position', [0.045+(col-1)*0.14 0.92-fila*(alto+0.01) 0.135 alto], ...
                'String', catalogo{k,1}, 'FontSize', 10, ...
                'TooltipString', sprintf('Estanteria E%d, lateral %s', fila, catalogo{k,3}), ...
                'Callback', @(~,~) pedir(k));
        end
        for fila = 1:8
            uicontrol(hFig, 'Style', 'text', 'Units', 'normalized', ...
                'Position', [0.01 0.92-fila*(alto+0.01)+0.015 0.032 0.035], ...
                'String', sprintf('E%d', fila), 'FontSize', 10, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.97 0.97 0.97]);
        end
        hParar = uicontrol(hFig, 'Style', 'pushbutton', 'Units', 'normalized', ...
            'Position', [0.045 0.92-9*(alto+0.01)-0.01 0.275 alto], ...
            'String', 'Detener', 'FontSize', 10, 'Enable', 'off', ...
            'BackgroundColor', [1 0.8 0.8], 'Callback', @(~,~) detener());
        hEstado = uicontrol(hFig, 'Style', 'text', 'Units', 'normalized', ...
            'Position', [0.02 0.02 0.30 0.13], 'String', '', 'FontSize', 11, ...
            'HorizontalAlignment', 'left', 'BackgroundColor', [1 1 1]);

        ax = axes(hFig, 'Position', [0.36 0.07 0.62 0.89]);
        hold(ax, 'on');  axis(ax, 'equal');  axis(ax, [0 16 0 17]);  box(ax, 'on');
        for k = 1:size(obstaculos,1)
            r = obstaculos(k,:);
            rectangle(ax, 'Position', [r(1) r(3) r(2)-r(1) r(4)-r(3)], ...
                'FaceColor', [0.83 0.83 0.83], 'EdgeColor', [0.55 0.55 0.55]);
        end
        for i = 1:8
            e = estanterias(i,:);
            text(ax, mean(e(1:2)), mean(e(3:4)), sprintf('E%d', i), ...
                'HorizontalAlignment', 'center', 'FontSize', 9, 'FontWeight', 'bold');
        end
        for k = 1:nProd                 % nombre del producto junto a su lateral
            e = estanterias(catalogo{k,2},:);
            if strcmp(catalogo{k,3}, 'izq'), xt = e(1) - 0.25; else, xt = e(2) + 0.25; end
            text(ax, xt, mean(e(3:4)), catalogo{k,1}, 'HorizontalAlignment', 'center', ...
                'FontSize', 7, 'Rotation', 90, 'Color', [0.3 0.3 0.3]);
        end
        plot(ax, base(1), base(2), 'bs', 'MarkerFaceColor', 'b');
        text(ax, base(1)+0.25, base(2)-0.35, 'Base', 'Color', 'b');
        hRuta    = plot(ax, NaN, NaN, 'b--');
        hRastro  = plot(ax, NaN, NaN, 'k-', 'LineWidth', 1.2);
        hDestino = plot(ax, NaN, NaN, 'mp', 'MarkerSize', 16, 'MarkerFaceColor', 'm');
        hRobot   = plot(ax, X(1), X(2), 'ro', 'MarkerSize', 9, 'MarkerFaceColor', 'r');
        xlabel(ax, 'X (m)');  ylabel(ax, 'Y (m)');
        title(ax, 'Supermercado (pose estimada por el EKF en rojo)');
    end

    function pedir(k)
        % Un pedido completo: ir al producto, esperar mirandolo y volver
        if navegando, return; end
        navegando = true;  pararPedido = false;  bloquearBotones(true);
        nombre = catalogo{k,1};  ubic = sprintf('E%d, lateral %s', catalogo{k,2}, catalogo{k,3});

        [ok, motivo] = irA(destinos(k,:), mirar(k,:), sprintf('Te llevo a por %s (%s)', nombre, ubic));
        if ok
            escribir(sprintf('Aqui tienes %s (%s).', nombre, ubic));
            esperar(tEspera);
        elseif ~pararPedido
            escribir(sprintf('No he llegado a %s: %s. Vuelvo a la base.', nombre, motivo));
            esperar(tEspera);
        end
        if ~pararPedido
            [ok, motivo] = irA(base(1:2)', base(1:2)' + 50*[cos(base(3)) sin(base(3))], 'Vuelvo a la base');
            if ok
                escribir('Estoy en la base. Que mas necesitas?');
            elseif ~pararPedido
                escribir(sprintf('No he podido volver a la base: %s.', motivo));
            end
        end
        if pararPedido
            escribir('Detenido. Elige otro producto cuando quieras.');
        end
        navegando = false;  bloquearBotones(false);
        if cerrarAlTerminar && ~isempty(hFig) && ishandle(hFig), delete(hFig); end
    end

    function detener()
        pararPedido = true;
    end

    function cerrarVentana(~,~)
        if navegando
            pararPedido = true;  cerrarAlTerminar = true;
        else
            delete(hFig);
        end
    end

    function escribir(msg)
        fprintf('%s\n', msg);
        if ~isempty(hEstado) && ishandle(hEstado), set(hEstado, 'String', msg); end
    end

    function esperar(segundos)
        % Espera sin bloquear la ventana (se puede pulsar Detener)
        t0 = tic;
        while toc(t0) < segundos && ~pararPedido
            pause(0.05);
        end
    end

    function bloquearBotones(bloquear)
        if isempty(hBotones), return; end
        if bloquear, a = 'off'; b = 'on'; else, a = 'on'; b = 'off'; end
        set(hBotones, 'Enable', a);  set(hParar, 'Enable', b);
    end

    function [ok, motivo] = irA(destino, puntoMirar, mensaje)
        % Lleva el robot a 'destino' con A* + LiDAR + EKF y al llegar gira en
        % el sitio hasta quedar encarado hacia 'puntoMirar'.
        ok = false;  motivo = '';
        [ruta, coste] = astar(mapaBase, X(1:2)', destino);
        if isempty(ruta)
            motivo = 'no encuentro camino';  return
        end
        escribir(sprintf('%s: %.1f m.', mensaje, coste));
        if ~isempty(hRuta) && ishandle(hRuta)
            set(hRuta, 'XData', ruta(:,1), 'YData', ruta(:,2));
            set(hDestino, 'XData', destino(1), 'YData', destino(2));
        end

        indice = 2;  llegado = false;
        evasion = struct('activo',false, 'lado',1, 'inicio',X(1:2), 'distInicio',inf, 'pasos',0);
        posAvance = X(1:2);  pasosQuieto = 0;

        for paso = 1:maxPasosEtapa
            if pararPedido, motivo = 'detenido'; break; end
            pose = X;  sumaV = 0;  errorMov = false;
            for s = 1:subpasos
                if ~llegado
                    [vRef, wRef, indice, punto] = seguirRuta(pose, ruta, indice, mapaBase, vMax);
                    barrido = apoloGetLaserData(laser);
                    [u, evasion, infoL] = controlarLidar(barrido, pose, punto, vRef, wRef, evasion, lidar);
                    if ~infoL.valido, motivo = 'sin medidas fiables del LiDAR'; errorMov = true; break; end
                else
                    % Ya en el destino: girar en el sitio hacia puntoMirar
                    err = normalizar(atan2(puntoMirar(2)-pose(2), puntoMirar(1)-pose(1)) - pose(3));
                    u = [0, max(-0.5, min(0.5, 1.2*err))];
                end
                if ~apoloMoveMRobot(robot, u, dt)
                    motivo = 'Apolo ha rechazado el movimiento';  errorMov = true;  break
                end
                apoloUpdate();
                sumaV = sumaV + u(1);
                thm = pose(3) + u(2)*dt/2;
                pose = pose + [u(1)*dt*cos(thm); u(1)*dt*sin(thm); u(2)*dt];
                pose(3) = normalizar(pose(3));
            end
            if errorMov, break; end

            actualizarEKF(sumaV);
            dibujarRobot();

            if ~llegado && norm(X(1:2) - destino(:)) < radioLlegada
                llegado = true;
            end
            if llegado
                if abs(normalizar(atan2(puntoMirar(2)-X(2), puntoMirar(1)-X(1)) - X(3))) < 0.12
                    ok = true;  break
                end
                continue
            end

            if norm(X(1:2) - posAvance) > 0.16
                posAvance = X(1:2);  pasosQuieto = 0;
            else
                pasosQuieto = pasosQuieto + 1;
            end
            if pasosQuieto*dt*subpasos >= segundosSinAvance
                motivo = 'no consigo avanzar';  break
            end
        end
        apoloMoveMRobot(robot, [0 0], dt);  apoloUpdate();
        if ~ok && isempty(motivo), motivo = 'tiempo agotado'; end
    end

    function actualizarEKF(sumaV)
        % Prediccion con el incremento de odometria y correccion con balizas
        odo = apoloGetOdometry(robot);  odo = odo(:);
        delta = odo(1:2) - odoAnterior(1:2);
        dd = hypot(delta(1), delta(2));
        dth = normalizar(odo(3) - odoAnterior(3));
        if sumaV < 1e-6, dd = 0; end
        odoAnterior = odo;
        th = X(3) + dth/2;
        Xpred = X + [dd*cos(th); dd*sin(th); dth];  Xpred(3) = normalizar(Xpred(3));
        A = [1 0 -dd*sin(th); 0 1 dd*cos(th); 0 0 1];
        G = [cos(th) -dd*sin(th)/2; sin(th) dd*cos(th)/2; 0 1];
        Ppred = A*P*A' + G*Q*G';
        [X, P] = corregirEKF(Xpred, Ppred, apoloGetLaserLandMarks(laser), B, R);
        pReal = apoloGetLocationMRobot(robot);             % solo para graficas
        realHist(:,end+1) = [pReal(1); pReal(2); pReal(4)];
        ekfHist(:,end+1) = X;
    end

    function dibujarRobot()
        if isempty(hRobot) || ~ishandle(hRobot), return; end
        set(hRobot, 'XData', X(1), 'YData', X(2));
        set(hRastro, 'XData', ekfHist(1,:), 'YData', ekfHist(2,:));
        drawnow limitrate;          % tambien atiende el boton Detener
    end

    function resumen()
        if isempty(ekfHist), return; end
        e = ekfHist - realHist;  e(3,:) = normalizar(e(3,:));
        fprintf('RMSE EKF: x=%.4f, y=%.4f, theta=%.4f\n', sqrt(mean(e.^2, 2)));
    end
end


% ================================================================
% FUNCIONES AUXILIARES (copiadas sin cambios de supermercado_simple.m)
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