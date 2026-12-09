function [nodos,aristasGrafo] = construirGrafoVoronoiModulo(voronoi,obstaculos,pasoMuestreo,tolUnion,vertices,aristas,radioRobot)
[nodos,aristasGrafo] = construirGrafoVoronoi(voronoi,obstaculos,pasoMuestreo,tolUnion,vertices,aristas,radioRobot);
end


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

function P = obtenerVertice(vertices,idVertice)

fila = vertices(vertices(:,1)==idVertice,:);

if isempty(fila)
    error('No existe el vértice con id %d.',idVertice);
end

P = fila(1,2:3);

end


%% ########################################################################

function [nodos,aristasGrafo] = construirGrafoVoronoi( ...
    voronoi,obstaculos,pasoMuestreo,tolUnion,vertices,aristas,radioRobot)

nodos = zeros(0,2);
aristasGrafo = zeros(0,2);

familias = {
    voronoi.rectas;
    voronoi.parabolas;
    voronoi.bisectrices;
    voronoi.puntoArco;
    voronoi.arcoRecta;
    voronoi.arcoArco
};

for iFamilia = 1:numel(familias)

    features = familias{iFamilia};

    for iFeature = 1:numel(features)

        puntosOriginales = features(iFeature).puntos;

        if size(puntosOriginales,1)<2
            continue;
        end

        puntos = remuestrearPolilinea(puntosOriginales,pasoMuestreo);

        ids = zeros(size(puntos,1),1);

        for k = 1:size(puntos,1)
            [nodos,ids(k)] = buscarOCrearNodo( ...
                nodos,puntos(k,:),tolUnion);
        end

        for k = 1:numel(ids)-1

            iNodo = ids(k);
            jNodo = ids(k+1);

            if iNodo==jNodo
                continue;
            end

            if ~segmentoLibre( ...
                    nodos(iNodo,:),nodos(jNodo,:),obstaculos,vertices,aristas,radioRobot)
                continue;
            end

            aristasGrafo = agregarAristaUnica( ...
                aristasGrafo,iNodo,jNodo);
        end
    end
end

end


%% ########################################################################

function puntosNuevos = remuestrearPolilinea(puntos,paso)
% 按弧长重新采样曲线，避免图节点过密或分布不均。

if size(puntos,1)<2
    puntosNuevos = puntos;
    return;
end

distancias = sqrt(sum(diff(puntos,1,1).^2,2));
longitudAcumulada = [0;cumsum(distancias)];
longitudTotal = longitudAcumulada(end);

if longitudTotal<1e-12
    puntosNuevos = puntos(1,:);
    return;
end

sNuevos = (0:paso:longitudTotal)';

if sNuevos(end)<longitudTotal
    sNuevos(end+1,1) = longitudTotal;
end

x = interp1(longitudAcumulada,puntos(:,1),sNuevos,'linear');
y = interp1(longitudAcumulada,puntos(:,2),sNuevos,'linear');

puntosNuevos = [x y];

end


%% ########################################################################

function [nodos,idNodo] = buscarOCrearNodo(nodos,punto,tolUnion)
% 若已有节点距离当前点足够近，则复用该节点；
% 否则创建一个新节点。

if isempty(nodos)
    nodos = punto;
    idNodo = 1;
    return;
end

distancias = sqrt(sum((nodos-punto).^2,2));
[dMin,idMin] = min(distancias);

if dMin<=tolUnion
    idNodo = idMin;
else
    nodos(end+1,:) = punto;
    idNodo = size(nodos,1);
end

end


%% ########################################################################

function aristas = agregarAristaUnica(aristas,iNodo,jNodo)
% 添加无向边，并避免重复边。

a = min(iNodo,jNodo);
b = max(iNodo,jNodo);

if isempty(aristas)
    aristas = [a b];
    return;
end

existe = any(aristas(:,1)==a & aristas(:,2)==b);

if ~existe
    aristas(end+1,:) = [a b];
end

end


%% ########################################################################

function libre = segmentoLibre(P1,P2,obstaculos,vertices,aristas,radioRobot)
% 通过均匀采样检查线段是否位于可行空间内。

longitud = norm(P2-P1);
n = max(10,ceil(longitud/0.02));

t = linspace(0,1,n)';
puntos = P1+t.*(P2-P1);

libre = true;

for i = 1:size(puntos,1)

    if puntoNoValidoRobotCircular(puntos(i,:),obstaculos,vertices,aristas,radioRobot)
        libre = false;
        return;
    end
end

end


%% ########################################################################