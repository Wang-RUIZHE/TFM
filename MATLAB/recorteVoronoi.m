function varargout = recorteVoronoi(modo,varargin)
% Punto único de acceso a los dos procedimientos de recorte originales.
switch modo
    case 'clasico'
        [varargout{1:nargout}] = recortarVoronoi(varargin{:});
    case 'arcos'
        [varargout{1:nargout}] = recortarVoronoiConArcos(varargin{:});
    otherwise
        error('Modo de recorte desconocido: %s',modo);
end
end

function voronoi = recortarVoronoi( ...
    candidatos,vertices,aristas,obstaculos, ...
    tolIgualdad,tolVoronoi,tolProyeccion,minPuntosSegmento,radioRobot,arcos)

voronoi.rectas = struct( ...
    'tipo',{},'vertice1',{},'vertice2',{},'puntos',{});

voronoi.parabolas = struct( ...
    'tipo',{},'vertice',{},'arista',{},'puntos',{});

voronoi.bisectrices = struct( ...
    'tipo',{},'arista1',{},'arista2',{},'rama',{},'puntos',{});

%% ------------------------------------------------------------------------
% A. PUNTO-PUNTO筛选
% -------------------------------------------------------------------------

contador = 0;

for i = 1:numel(candidatos.rectas)

    f = candidatos.rectas(i);

    V1 = obtenerVertice(vertices,f.vertice1);
    V2 = obtenerVertice(vertices,f.vertice2);

    puntos = f.puntos;
    valido = false(size(puntos,1),1);

    for k = 1:size(puntos,1)

        X = puntos(k,:);

        if puntoNoValidoRobotCircular(X,obstaculos,vertices,aristas,radioRobot)
            continue;
        end

        d1 = norm(X-V1);
        d2 = norm(X-V2);

        if abs(d1-d2)>tolIgualdad
            continue;
        end

        dGenerador = 0.5*(d1+d2);

        dOtros = distanciaMinimaOtrosElementos( ...
            X,vertices,aristas,[f.vertice1 f.vertice2],[]);

        if dGenerador<=dOtros+tolVoronoi
            valido(k)=true;
        end
    end

    segmentos = separarSegmentos( ...
        puntos,valido,minPuntosSegmento);

    for s = 1:numel(segmentos)
        contador = contador+1;
        voronoi.rectas(contador).tipo = 'Punto-Punto';
        voronoi.rectas(contador).vertice1 = f.vertice1;
        voronoi.rectas(contador).vertice2 = f.vertice2;
        voronoi.rectas(contador).puntos = segmentos{s};
    end
end

%% ------------------------------------------------------------------------
% B. PUNTO-ARISTA
% -------------------------------------------------------------------------

contador = 0;

for i = 1:numel(candidatos.parabolas)

    f = candidatos.parabolas(i);

    V = obtenerVertice(vertices,f.vertice);

    filaA = aristas(aristas(:,1)==f.arista,:);
    A = obtenerVertice(vertices,filaA(2));
    B = obtenerVertice(vertices,filaA(3));

    puntos = f.puntos;
    valido = false(size(puntos,1),1);

    for k = 1:size(puntos,1)

        X = puntos(k,:);

        if puntoNoValidoRobotCircular(X,obstaculos,vertices,aristas,radioRobot)
            continue;
        end

        [dArista,tArista] = distanciaPuntoSegmentoConParametro(X,A,B);
        dPunto = norm(X-V);

        if tArista<-tolProyeccion || tArista>1+tolProyeccion
            continue;
        end

        if abs(dPunto-dArista)>tolIgualdad
            continue;
        end

        dGenerador = 0.5*(dPunto+dArista);

        dOtros = distanciaMinimaOtrosElementos( ...
            X,vertices,aristas,f.vertice,f.arista);

        if dGenerador<=dOtros+tolVoronoi
            valido(k)=true;
        end
    end

    segmentos = separarSegmentos( ...
        puntos,valido,minPuntosSegmento);

    for s = 1:numel(segmentos)
        contador = contador+1;
        voronoi.parabolas(contador).tipo = 'Punto-Arista';
        voronoi.parabolas(contador).vertice = f.vertice;
        voronoi.parabolas(contador).arista = f.arista;
        voronoi.parabolas(contador).puntos = segmentos{s};
    end
end

%% ------------------------------------------------------------------------
% C. ARISTA-ARISTA
% -------------------------------------------------------------------------

contador = 0;

for i = 1:numel(candidatos.bisectrices)

    f = candidatos.bisectrices(i);

    fila1 = aristas(aristas(:,1)==f.arista1,:);
    fila2 = aristas(aristas(:,1)==f.arista2,:);

    A1 = obtenerVertice(vertices,fila1(2));
    B1 = obtenerVertice(vertices,fila1(3));
    A2 = obtenerVertice(vertices,fila2(2));
    B2 = obtenerVertice(vertices,fila2(3));

    puntos = f.puntos;
    valido = false(size(puntos,1),1);

    for k = 1:size(puntos,1)

        X = puntos(k,:);

        if puntoNoValidoRobotCircular(X,obstaculos,vertices,aristas,radioRobot)
            continue;
        end

        [d1,t1] = distanciaPuntoSegmentoConParametro(X,A1,B1);
        [d2,t2] = distanciaPuntoSegmentoConParametro(X,A2,B2);

        % Condición esencial:
        % el punto más próximo debe estar en el interior de ambas aristas.
        if t1<-tolProyeccion || t1>1+tolProyeccion
            continue;
        end

        if t2<-tolProyeccion || t2>1+tolProyeccion
            continue;
        end

        if abs(d1-d2)>tolIgualdad
            continue;
        end

        dGenerador = 0.5*(d1+d2);

        dOtros = distanciaMinimaOtrosElementos( ...
            X,vertices,aristas,[],[f.arista1 f.arista2]);

        % La distancia global debe incluir los arcos expandidos.
        % Sin esta comprobacion se conservan bisectrices espurias
        % dentro de las regiones dominadas por un arco.
        for j = 1:numel(arcos)
            [dArco,proyeccionEnArco] = distanciaPuntoArcoExacta(X,arcos(j));
            if ~proyeccionEnArco
                E1 = arcos(j).centro + arcos(j).radio * ...
                    [cos(arcos(j).theta1),sin(arcos(j).theta1)];
                E2 = arcos(j).centro + arcos(j).radio * ...
                    [cos(arcos(j).theta2),sin(arcos(j).theta2)];
                dArco = min(norm(X-E1),norm(X-E2));
            end
            dOtros = min(dOtros,dArco);
        end

        if dGenerador<=dOtros+tolVoronoi
            valido(k)=true;
        end
    end

    % Evita que uno o dos puntos rechazados por error numérico rompan una
    % bisectriz recta que geométricamente debe ser continua.
    % No reactivar puntos rechazados por la prueba global de distancia.
    % valido = cerrarHuecosCortos(valido,2);

    segmentos = separarSegmentos( ...
        puntos,valido,minPuntosSegmento);

    for s = 1:numel(segmentos)
        contador = contador+1;
        voronoi.bisectrices(contador).tipo = 'Arista-Arista';
        voronoi.bisectrices(contador).arista1 = f.arista1;
        voronoi.bisectrices(contador).arista2 = f.arista2;
        voronoi.bisectrices(contador).rama = f.rama;
        voronoi.bisectrices(contador).puntos = segmentos{s};
    end
end

end


%% ########################################################################
function dMin = distanciaMinimaOtrosElementos( ...
    X,vertices,aristas,verticesExcluir,aristasExcluir)

dMin = inf;

for i = 1:size(vertices,1)

    if size(vertices,2)>=5 && vertices(i,5)<0.5
        continue;
    end

    idV = vertices(i,1);

    if ismember(idV,verticesExcluir)
        continue;
    end

    d = norm(X-vertices(i,2:3));
    dMin = min(dMin,d);
end

for i = 1:size(aristas,1)

    idA = aristas(i,1);

    if ismember(idA,aristasExcluir)
        continue;
    end

    A = obtenerVertice(vertices,aristas(i,2));
    B = obtenerVertice(vertices,aristas(i,3));

    d = distanciaPuntoSegmento(X,A,B);
    dMin = min(dMin,d);
end

end


%% ########################################################################
function noValido = puntoNoValidoPorEntorno(X,obstaculos)
% Debe quedar dentro de la frontera exterior y fuera de obstáculos internos.

Pext = obstaculos{1};
[inExt,onExt] = inpolygon(X(1),X(2),Pext(:,1),Pext(:,2));

if ~(inExt || onExt)
    noValido = true;
    return;
end

for i = 2:numel(obstaculos)

    P = obstaculos{i};
    [in,on] = inpolygon(X(1),X(2),P(:,1),P(:,2));

    if in && ~on
        noValido = true;
        return;
    end
end

noValido = false;

end


%% ########################################################################
function noValido = puntoNoValidoRobotCircular(X,obstaculos,vertices,aristas,radioRobot)
% El entorno ya está expandido. Cuando radioRobot == 0 basta comprobar
% pertenencia al espacio libre; recorrer todas las aristas sería redundante
% y extremadamente costoso durante el recorte Voronoi.

noValido = puntoNoValidoPorEntorno(X,obstaculos);
if noValido
    return;
end

if radioRobot <= 1e-12
    return;
end

for i = 1:size(aristas,1)
    A = obtenerVertice(vertices,aristas(i,2));
    B = obtenerVertice(vertices,aristas(i,3));
    if distanciaPuntoSegmento(X,A,B) < radioRobot
        noValido = true;
        return;
    end
end
end


%% ########################################################################
function [d,t] = distanciaPuntoSegmentoConParametro(P,A,B)

AB = B-A;
den = dot(AB,AB);

if den<1e-12
    t = 0;
    d = norm(P-A);
    return;
end

tSinLimitar = dot(P-A,AB)/den;
t = tSinLimitar;

tLimitado = max(0,min(1,tSinLimitar));
Q = A+tLimitado*AB;

d = norm(P-Q);

end


%% ########################################################################
function d = distanciaPuntoSegmento(P,A,B)

[d,~] = distanciaPuntoSegmentoConParametro(P,A,B);

end


%% ########################################################################
function segmentos = separarSegmentos( ...
    puntos,valido,minPuntosSegmento)

segmentos = {};
inicio = [];

for i = 1:numel(valido)

    if valido(i) && isempty(inicio)
        inicio = i;
    end

    esUltimo = i==numel(valido);
    termina = ~valido(i) || esUltimo;

    if termina && ~isempty(inicio)

        if valido(i)
            fin = i;
        else
            fin = i-1;
        end

        if fin-inicio+1>=minPuntosSegmento
            segmentos{end+1} = puntos(inicio:fin,:); %#ok<AGROW>
        end

        inicio = [];
    end
end

end


%% ########################################################################
function P = obtenerVertice(vertices,idVertice)

fila = vertices(vertices(:,1)==idVertice,:);

if isempty(fila)
    error('No existe el vértice con id %d.',idVertice);
end

P = fila(1,2:3);

end


%% ########################################################################
function [vpA,vAR,vAA] = recortarVoronoiConArcos(cPA,cAR,cAA,puntos,segmentos,arcos, ...
    obstaculos,tolFormula,tolVoronoi,minPts)
vpA=struct('tipo',{},'punto',{},'arco',{},'puntos',{});
vAR=struct('tipo',{},'arco',{},'segmento',{},'rama',{},'puntos',{});
vAA=struct('tipo',{},'arco1',{},'arco2',{},'puntos',{});

cont=0;
for i=1:numel(cPA)
    f=cPA(i); P0=puntos(f.punto).P; arc=arcos(f.arco);
    P=f.puntos; valido=false(size(P,1),1);
    for k=1:size(P,1)
        X=P(k,:);
        if puntoNoValidoPorEntorno(X,obstaculos), continue; end
        [dArc,okArc]=distanciaPuntoArcoExacta(X,arc);
        if ~okArc, continue; end
        dP=norm(X-P0);
        if abs(dArc-dP)>tolFormula, continue; end
        dGen=0.5*(dArc+dP);
        dOtros=distanciaMinimaPrimitivas(X,puntos,segmentos,arcos, ...
            f.punto,[],f.arco);
        if dGen<=dOtros+tolVoronoi, valido(k)=true; end
    end
    trozos=separarSegmentos(P,valido,minPts);
    for q=1:numel(trozos)
        cont=cont+1; vpA(cont)=f; vpA(cont).puntos=trozos{q};
    end
end

cont=0;
for i=1:numel(cAR)
    f=cAR(i); arc=arcos(f.arco); seg=segmentos(f.segmento);
    P=f.puntos; valido=false(size(P,1),1);
    for k=1:size(P,1)
        X=P(k,:);
        if puntoNoValidoPorEntorno(X,obstaculos), continue; end
        [dArc,okArc]=distanciaPuntoArcoExacta(X,arc);
        [dSeg,t]=distanciaPuntoSegmentoConParametro(X,seg.A,seg.B);
        if ~okArc || t<0 || t>1, continue; end
        if abs(dArc-dSeg)>tolFormula, continue; end
        dGen=0.5*(dArc+dSeg);
        dOtros=distanciaMinimaPrimitivas(X,puntos,segmentos,arcos, ...
            [],f.segmento,f.arco);
        if dGen<=dOtros+tolVoronoi, valido(k)=true; end
    end
    trozos=separarSegmentos(P,valido,minPts);
    for q=1:numel(trozos)
        cont=cont+1; vAR(cont)=f; vAR(cont).puntos=trozos{q};
    end
end

% -------------------------------------------------------------------------
% C. ARCO-ARCO
% -------------------------------------------------------------------------
cont=0;
for i=1:numel(cAA)
    f=cAA(i);
    arc1=arcos(f.arco1);
    arc2=arcos(f.arco2);
    P=f.puntos;
    valido=false(size(P,1),1);

    for k=1:size(P,1)
        X=P(k,:);
        if puntoNoValidoPorEntorno(X,obstaculos), continue; end

        [d1,ok1]=distanciaPuntoArcoExacta(X,arc1);
        [d2,ok2]=distanciaPuntoArcoExacta(X,arc2);

        % La proyección radial debe pertenecer a ambos arcos finitos.
        if ~ok1 || ~ok2, continue; end
        if abs(d1-d2)>tolFormula, continue; end

        dGen=0.5*(d1+d2);
        dOtros=distanciaMinimaPrimitivas(X,puntos,segmentos,arcos, ...
            [],[],[f.arco1 f.arco2]);

        if dGen<=dOtros+tolVoronoi
            valido(k)=true;
        end
    end

    valido=cerrarHuecosCortos(valido,2);
    trozos=separarSegmentos(P,valido,minPts);
    for q=1:numel(trozos)
        cont=cont+1;
        vAA(cont)=f;
        vAA(cont).puntos=trozos{q};
    end
end
end

%% ########################################################################
function valido = cerrarHuecosCortos(valido,maxHueco)
% Rellena únicamente huecos interiores muy cortos. No prolonga los extremos
% de una curva ni crea ramas nuevas.
valido = valido(:);
n = numel(valido);
i = 2;
while i < n
    if valido(i)
        i = i + 1;
        continue;
    end
    ini = i;
    while i <= n && ~valido(i)
        i = i + 1;
    end
    fin = i - 1;
    if ini > 1 && i <= n && valido(ini-1) && valido(i) && ...
            (fin-ini+1) <= maxHueco
        valido(ini:fin) = true;
    end
end
end

%% ########################################################################
function [d,pertenece]=distanciaPuntoArcoExacta(X,arc)
% Usa la distancia radial del profesor, pero solo si la proyección radial
% cae dentro del intervalo angular de la circunferencia finita.
v=X-arc.centro;
ang=atan2(v(2),v(1));
pertenece=anguloEnArco(ang,arc.theta1,arc.theta2,arc.sentido);
d=abs(norm(v)-arc.radio);
end

%% ########################################################################
function ok=anguloEnArco(theta,t1,t2,sentido)
% Tolerancia angular para que la transición segmento-arco no se corte por
% redondeo o por la discretización de la curva de nivel.
tolAng = deg2rad(2.0);
if sentido>0
    while theta<t1-tolAng, theta=theta+2*pi; end
    ok=theta<=t2+tolAng;
else
    while theta>t1+tolAng, theta=theta-2*pi; end
    ok=theta>=t2-tolAng;
end
end

%% ########################################################################
function dMin=distanciaMinimaPrimitivas(X,puntos,segmentos,arcos,excP,excS,excA)
dMin=inf;
for i=1:numel(puntos)
    if ~isempty(excP) && ismember(i,excP), continue; end
    dMin=min(dMin,norm(X-puntos(i).P));
end
for i=1:numel(segmentos)
    if ~isempty(excS) && ismember(i,excS), continue; end
    dMin=min(dMin,distanciaPuntoSegmento(X,segmentos(i).A,segmentos(i).B));
end
for i=1:numel(arcos)
    if ~isempty(excA) && ismember(i,excA), continue; end
    [d,ok]=distanciaPuntoArcoExacta(X,arcos(i));
    if ok
        dMin=min(dMin,d);
    else
        E1=arcos(i).centro+arcos(i).radio*[cos(arcos(i).theta1) sin(arcos(i).theta1)];
        E2=arcos(i).centro+arcos(i).radio*[cos(arcos(i).theta2) sin(arcos(i).theta2)];
        dMin=min([dMin,norm(X-E1),norm(X-E2)]);
    end
end
end