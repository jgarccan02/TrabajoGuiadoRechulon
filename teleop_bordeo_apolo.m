function teleop_bordeo_apolo_v2()
% TELEOP_BORDEO_APOLO_V2
% Control del Pioneer3AT con LMS100 en Apolo.
%
% CONTROLES:
% IZQUIERDA / DERECHA: orientar el robot.
% ARRIBA: avanzar conservando la direccion elegida.
% ARRIBA + IZQUIERDA/DERECHA: modificar la direccion.
% ESPACIO: detener.
% ESC: salir.
%
% CONTROL REACTIVO:
% NORMAL -> APARTAR -> BORDEAR -> VOLVER -> NORMAL.
%
% Uso exclusivo en simulacion.

robot = 'Pioneer3AT';
laser = 'LMS100';

rutaApolo = 'C:\Users\Jaime\OneDrive\Escritorio\Apolo-master\installer\Matlab';

if isfolder(rutaApolo)
    addpath(rutaApolo);
end

if exist('apoloMoveMRobot','file')~=2 || ...
        exist('apoloGetOdometry','file')~=2 || ...
        exist('apoloGetLaserData','file')~=2 || ...
        exist('apoloUpdate','file')~=2

    error('Faltan funciones de Apolo. Revisa rutaApolo.');
end

%% PARAMETROS

dt = 0.10;

vNormal = 0.15;
vRodeo = 0.10;

wTecla = 0.55;
wMax = 0.60;

kDireccion = 1.5;
anticipacion = 1.80;

% Distancias de seguridad
dDetectar = 0.82;
dGirar = 0.48;
dEmergencia = 0.24;
dMinAbsoluto = 0.19;
dReducir = 0.95;
dLadoNecesario = 0.45;

% Parametros del rodeo
offsetInicial = 0.95;
offsetMaximo = 1.45;
incrementoOffset = 0.22;

progresoParaVolver = 1.25;

dLateralOcupada = 1.00;
dLateralLibre = 1.30;

lecturasLibres = 7;

% Si izquierda/derecha del LiDAR aparecen intercambiadas:
invertirLaser = false;

%% VARIABLES DE CONTROL

% Estados:
% 0 = NORMAL
% 1 = APARTAR
% 2 = BORDEAR
% 3 = VOLVER

modo = 0;

lado = 0;

origenLinea = [0;0];

rumboDeseado = 0;
rumboApartar = 0;

progresoChoque = 0;
progresoUltimaVista = 0;

offsetObjetivo = offsetInicial;

vioObstaculoLateral = false;
contadorLibre = 0;

giroBloqueado = false;

activo = true;
tieneLinea = false;

arribaAnterior = false;
bloqueoChoque = false;

pasos = 0;

teclas = struct( ...
    'arriba',false, ...
    'abajo',false, ...
    'izquierda',false, ...
    'derecha',false);

%% VENTANA DE CONTROL

fig = figure( ...
    'Name','Apolo - teleoperacion con bordeo v2', ...
    'NumberTitle','off', ...
    'MenuBar','none', ...
    'ToolBar','none', ...
    'Color',[0.97 0.97 0.98], ...
    'Position',[110 110 670 315], ...
    'WindowKeyPressFcn',@alPulsar, ...
    'WindowKeyReleaseFcn',@alSoltar, ...
    'CloseRequestFcn',@alCerrar);

uicontrol( ...
    'Parent',fig, ...
    'Style','text', ...
    'Units','normalized', ...
    'Position',[0.04 0.80 0.75 0.12], ...
    'String','FLECHAS: rumbo y avance | ESPACIO: stop | ESC: salir', ...
    'BackgroundColor',[0.97 0.97 0.98], ...
    'HorizontalAlignment','left', ...
    'FontSize',11, ...
    'FontWeight','bold');

uicontrol( ...
    'Parent',fig, ...
    'Style','pushbutton', ...
    'Units','normalized', ...
    'Position',[0.81 0.78 0.16 0.17], ...
    'String','STOP', ...
    'BackgroundColor',[1.00 0.72 0.72], ...
    'FontWeight','bold', ...
    'Callback',@alParar);

texto = uicontrol( ...
    'Parent',fig, ...
    'Style','text', ...
    'Units','normalized', ...
    'Position',[0.04 0.12 0.93 0.58], ...
    'BackgroundColor',[0.97 0.97 0.98], ...
    'HorizontalAlignment','left', ...
    'FontSize',12, ...
    'String','Listo: orienta con laterales y manten ARRIBA.');

limpieza = onCleanup(@() frenar(robot));

%% BUCLE PRINCIPAL

while activo && isgraphics(fig)

    drawnow;

    if ~activo || ~isgraphics(fig)
        break;
    end

    v = 0;
    w = 0;

    dF = NaN;
    dI = NaN;
    dD = NaN;
    dInterior = NaN;

    errorLinea = NaN;

    estado = 'PARADO';
    valido = false;

    %% LECTURA DE SENSORES

    try

        odom = double(apoloGetOdometry(robot));
        odom = odom(:);

        if numel(odom)<3 || ~all(isfinite(odom(1:3)))
            error('Odometria no valida.');
        end

        pos = odom(1:2);
        theta = odom(3);

        [a,r,dF,dI,dD,dMin,valido] = ...
            leerBarrido( ...
                apoloGetLaserData(laser), ...
                invertirLaser);

    catch ME

        estado = ['ERROR DE SENSOR: ' ME.message];

    end

    %% CONTROL

    if bloqueoChoque

        estado = 'COLISION EN APOLO: SUELTA ARRIBA PARA REARMAR';

    elseif valido

        %% FIJAR LA DIRECCION DEL USUARIO

        if teclas.arriba && ~arribaAnterior

            rumboDeseado = theta;
            origenLinea = pos;

            tieneLinea = true;

            modo = 0;
            lado = 0;

        end

        ordenLateral = ...
            double(teclas.izquierda) - ...
            double(teclas.derecha);

        %% CAMBIO VOLUNTARIO DE DIRECCION

        if teclas.arriba && tieneLinea && ordenLateral~=0

            rumboDeseado = normalizar( ...
                rumboDeseado + ordenLateral*wTecla*dt);

            origenLinea = pos;

            modo = 0;
            lado = 0;

        end

        %% SEGURIDAD DE EMERGENCIA

        if dMin<dMinAbsoluto || dF<dEmergencia

            estado = 'PARADA: OBSTACULO DEMASIADO CERCA';

        elseif teclas.arriba && tieneLinea

            %% TRAYECTORIA DE REFERENCIA

            dir = [cos(rumboDeseado); sin(rumboDeseado)];

            normal = [-sin(rumboDeseado); cos(rumboDeseado)];

            progreso = (pos-origenLinea)'*dir;

            errorLinea = (pos-origenLinea)'*normal;

            puntoRetorno = origenLinea + ...
                (max(0,progreso)+anticipacion)*dir;

            alfaRetorno = normalizar( ...
                atan2( ...
                    puntoRetorno(2)-pos(2), ...
                    puntoRetorno(1)-pos(1)) - theta);

            distanciaRetorno = norm(puntoRetorno-pos);

            libreHaciaLinea = distanciaEnSector( ...
                a,r,alfaRetorno,pi/15);

            %% DETECCION DEL OBSTACULO

            if modo==0 && dF<dDetectar

                % Elegir el lado mas despejado

                if dI>=dD
                    lado = 1;
                else
                    lado = -1;
                end

                progresoChoque = progreso;
                progresoUltimaVista = progreso;

                offsetObjetivo = offsetInicial;

                rumboApartar = normalizar( ...
                    rumboDeseado + lado*pi/3);

                giroBloqueado = false;

                contadorLibre = 0;
                vioObstaculoLateral = false;

                modo = 1;

            end

            %% DISTANCIAS A CADA LADO

            if lado>0

                dExterior = dI;
                dInterior = dD;

            else

                dExterior = dD;
                dInterior = dI;

            end

            %% MAQUINA DE ESTADOS

            switch modo

                %% ESTADO 0: AVANZAR NORMALMENTE

                case 0

                    w = limitar( ...
                        kDireccion*alfaRetorno, ...
                        -wMax,wMax);

                    v = vNormal;

                    estado = ...
                        'NORMAL: SIGUIENDO EL RUMBO DEL USUARIO';

                %% ESTADO 1: APARTARSE DEL OBSTACULO

                case 1

                    if giroBloqueado && dF>=dGirar

                        rumboApartar = theta;
                        giroBloqueado = false;

                    end

                    errorGiro = normalizar( ...
                        rumboApartar-theta);

                    w = limitar( ...
                        kDireccion*errorGiro, ...
                        -wMax,wMax);

                    v = vRodeo;

                    if abs(errorGiro)>0.40

                        v = min(v,0.04);

                    end

                    % Comprobar separacion lateral conseguida

                    if lado*errorLinea>=offsetObjetivo

                        modo = 2;

                    end

                    estado = ...
                        'APARTANDOSE: GANAR SEPARACION LATERAL';

                %% ESTADO 2: BORDEAR EL OBSTACULO

                case 2

                    errorRumbo = normalizar( ...
                        rumboDeseado-theta);

                    corr = 0;

                    if lado*errorLinea<offsetObjetivo

                        corr = lado*0.20;

                    elseif lado*errorLinea>offsetObjetivo+0.38

                        corr = -lado*0.15;

                    end

                    w = limitar( ...
                        kDireccion*errorRumbo+corr, ...
                        -wMax,wMax);

                    v = vRodeo;

                    %% MANTENER DISTANCIA LATERAL

                    if dInterior<0.62

                        w = limitar( ...
                            w+lado*0.32, ...
                            -wMax,wMax);

                        v = min(v,0.065);

                    end

                    %% DETECTAR SI EL OBSTACULO SIGUE AL LADO

                    if dInterior<dLateralOcupada

                        vioObstaculoLateral = true;

                        contadorLibre = 0;

                        progresoUltimaVista = progreso;

                    elseif dInterior>dLateralLibre && ...
                            vioObstaculoLateral

                        contadorLibre = contadorLibre+1;

                    else

                        contadorLibre = 0;

                    end

                    %% COMPROBAR SI HEMOS SUPERADO EL OBSTACULO

                    objetoSuperado = ...
                        contadorLibre>=lecturasLibres && ...
                        (progreso-progresoUltimaVista)>0.38;

                    haAvanzado = ...
                        progreso>=progresoChoque+progresoParaVolver;

                    lineaVisible = ...
                        ~isnan(libreHaciaLinea) && ...
                        libreHaciaLinea>distanciaRetorno+0.25;

                    % Alternativa cuando no se detecta el costado

                    avanceAlternativo = ...
                        ~vioObstaculoLateral && ...
                        progreso>progresoChoque+2.40;

                    %% COMENZAR REGRESO

                    if haAvanzado && lineaVisible && ...
                            (objetoSuperado || avanceAlternativo)

                        modo = 3;

                    end

                    estado = ...
                        'BORDEANDO: MANTENER DISTANCIA Y AVANZAR';

                    %% AMPLIAR RODEO SI SIGUE BLOQUEADO

                    if dF<dGirar && offsetObjetivo<offsetMaximo

                        offsetObjetivo = min( ...
                            offsetMaximo, ...
                            offsetObjetivo+incrementoOffset);

                        rumboApartar = normalizar( ...
                            theta+lado*pi/3);

                        giroBloqueado = false;

                        modo = 1;

                    end

                %% ESTADO 3: VOLVER A LA TRAYECTORIA

                case 3

                    lineaVisible = ...
                        ~isnan(libreHaciaLinea) && ...
                        libreHaciaLinea>min( ...
                            distanciaRetorno+0.15,1.45);

                    if ~lineaVisible

                        modo = 2;

                        v = 0;
                        w = 0;

                        estado = ...
                            'RETORNO BLOQUEADO: SEGUIR BORDEANDO';

                    else

                        w = limitar( ...
                            kDireccion*alfaRetorno, ...
                            -wMax,wMax);

                        v = vRodeo;

                        estado = ...
                            'VOLVIENDO A LA LINEA ORIGINAL';

                        %% REENGANCHE COMPLETADO

                        if abs(errorLinea)<0.20 && ...
                                abs(normalizar( ...
                                    rumboDeseado-theta))<0.22

                            modo = 0;
                            lado = 0;

                        end

                    end

            end

            %% SUPERVISOR DE SEGURIDAD

            if modo~=0 && dExterior<dLadoNecesario

                v = 0;
                w = 0;

                estado = ...
                    'SIN ANCHURA SUFICIENTE PARA RODEAR';

            elseif modo==2 && dInterior<0.40

                v = 0;
                w = lado*min(wMax,0.40);

                estado = ...
                    'SEPARANDOSE DEL OBJETO LATERAL';

            elseif modo~=0 && dF<dGirar

                if dExterior>dLadoNecesario

                    v = 0;
                    w = lado*wMax;

                    if modo==1
                        giroBloqueado = true;
                    end

                    estado = ...
                        'FRENANDO Y GIRANDO PARA NO CHOCAR';

                else

                    v = 0;
                    w = 0;

                    estado = ...
                        'SIN HUECO LATERAL: PARADA';

                end

            elseif dF<dReducir

                v = min(v,0.07);

            end

        %% MARCHA ATRAS DESHABILITADA

        elseif teclas.abajo

            estado = ...
                'MARCHA ATRAS INHIBIDA: LIDAR SIN VISION TRASERA';

            tieneLinea = false;
            modo = 0;

        %% GIRO MANUAL

        else

            w = ordenLateral*wTecla;

            tieneLinea = false;

            modo = 0;
            lado = 0;

            if w~=0
                estado = 'GIRO MANUAL';
            end

        end

    else

        v = 0;
        w = 0;

        if strcmp(estado,'PARADO')
            estado = 'LECTURA INVALIDA: PARADA';
        end

    end

    %% ENVIAR VELOCIDADES A APOLO

    arribaAnterior = teclas.arriba;

    try

        aceptado = apoloMoveMRobot(robot,[v w],dt);

        if ~aceptado && (v~=0 || w~=0)

            frenar(robot);

            teclas.arriba = false;
            arribaAnterior = false;

            tieneLinea = false;
            modo = 0;

            bloqueoChoque = true;

            estado = ...
                'APOLO DETECTO COLISION: SUELTA ARRIBA';

        end

        pasos = pasos+1;

        if mod(pasos,5)==0
            apoloUpdate();
        end

    catch ME

        warning( ...
            'Fallo de conexion Apolo: %s', ...
            ME.message);

        break;

    end

    %% MOSTRAR INFORMACION

    if isgraphics(texto)

        set(texto,'String',sprintf([ ...
            '%s\n' ...
            'Frente %.2f m | Izq %.2f m | Der %.2f m\n' ...
            'Desvio lateral %.2f m | Lado interior %.2f m\n' ...
            'Modo %d | Lecturas libres %d/%d | v %.2f | w %.2f'], ...
            estado,dF,dI,dD,errorLinea,dInterior, ...
            modo,contadorLibre,lecturasLibres,v,w));

    end

    drawnow limitrate;
    pause(0.01);

end

%% FINALIZAR

frenar(robot);

if isgraphics(fig)
    delete(fig);
end

%% FUNCIONES DEL TECLADO

    function alPulsar(~,evento)

        switch evento.Key

            case 'uparrow'
                teclas.arriba = true;

            case 'downarrow'
                teclas.abajo = true;

            case 'leftarrow'
                teclas.izquierda = true;

            case 'rightarrow'
                teclas.derecha = true;

            case 'space'
                alParar([],[]);

            case 'escape'
                activo = false;

        end

    end

    function alSoltar(~,evento)

        switch evento.Key

            case 'uparrow'

                teclas.arriba = false;
                bloqueoChoque = false;

            case 'downarrow'
                teclas.abajo = false;

            case 'leftarrow'
                teclas.izquierda = false;

            case 'rightarrow'
                teclas.derecha = false;

        end

    end

    function alParar(~,~)

        teclas = struct( ...
            'arriba',false, ...
            'abajo',false, ...
            'izquierda',false, ...
            'derecha',false);

        tieneLinea = false;
        bloqueoChoque = false;

        modo = 0;

        frenar(robot);

    end

    function alCerrar(objeto,~)

        activo = false;

        frenar(robot);

        if isgraphics(objeto)
            delete(objeto);
        end

    end

end


%% =========================================================
% FUNCIONES AUXILIARES
% ==========================================================

function [a,r,dF,dI,dD,dMin,ok] = leerBarrido(datos,invertir)

a = [];
r = [];

dF = NaN;
dI = NaN;
dD = NaN;
dMin = NaN;

ok = false;

if ~isnumeric(datos) || numel(datos)<40
    return;
end

r = double(datos(:));

if invertir
    r = flipud(r);
end

a = linspace(-3*pi/4,3*pi/4,numel(r))';

validos = r>0 & ~isnan(r);

sector = abs(a)<=pi/9;

if nnz(validos & sector)<0.7*nnz(sector)
    return;
end

dF = distanciaEnSector(a,r,0,pi/9);

dI = distanciaEnSector(a,r,pi/2,pi/9);

dD = distanciaEnSector(a,r,-pi/2,pi/9);

dMin = min(r(validos));

ok = ~isnan(dF) && ~isnan(dMin);

if isnan(dI)
    dI = 0;
end

if isnan(dD)
    dD = 0;
end

end


function d = distanciaEnSector(a,r,centro,semiangulo)

if abs(centro)>3*pi/4

    d = NaN;
    return;

end

mask = abs(normalizar(a-centro))<=semiangulo & ...
       r>0 & ~isnan(r);

rr = r(mask);

if isempty(rr)

    d = NaN;

else

    d = min(rr);

end

end


function x = limitar(x,a,b)

x = min(b,max(a,x));

end


function a = normalizar(a)

a = atan2(sin(a),cos(a));

end


function frenar(robot)

try

    apoloMoveMRobot(robot,[0 0],0.1);

catch

end

end