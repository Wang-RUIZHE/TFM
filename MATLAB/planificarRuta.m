function P = planificarRuta(nodosGrafo,aristasGrafo,puntoInicial,puntoFinal,obstaculos,numeroConexionesTerminal,vertices,aristas,radioColision)
validarPuntoTerminal(puntoInicial,obstaculos,vertices,aristas,radioColision,'Inicio');
validarPuntoTerminal(puntoFinal,obstaculos,vertices,aristas,radioColision,'Final');
[nodosCompletos,aristasCompletas,nodoInicial,nodoFinal] = agregarTerminalesAlGrafo( ...
 nodosGrafo,aristasGrafo,puntoInicial,puntoFinal,obstaculos,numeroConexionesTerminal,vertices,aristas,radioColision);
matrizCostes = construirMatrizCostes(nodosCompletos,aristasCompletas);
[Camino,Coste] = Dijkstra(matrizCostes,nodoInicial,nodoFinal);
if isempty(Camino) || isinf(Coste)
 error('No se ha encontrado una ruta factible.');
end
coordenadasCamino = nodosCompletos(Camino,:);
P = struct('nodos',nodosCompletos,'aristas',aristasCompletas,'matrizCostes',matrizCostes, ...
 'Camino',Camino,'Coste',Coste,'coordenadasCamino',coordenadasCamino, ...
 'puntoInicial',puntoInicial,'puntoFinal',puntoFinal);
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

function [nodos,aristas,nodoInicial,nodoFinal] = agregarTerminalesAlGrafo( ...
    nodos,aristas,puntoInicial,puntoFinal,obstaculos,nConexiones,vertices,aristasGeom,radioRobot)
% 将起点和终点添加为图节点，并分别连接到若干个最近且可见的
% Voronoi 图节点。连接线必须不穿过内部障碍物。

numeroNodosVoronoi = size(nodos,1);

nodos(end+1,:) = puntoInicial;
nodoInicial = size(nodos,1);

nodos(end+1,:) = puntoFinal;
nodoFinal = size(nodos,1);

aristas = conectarTerminal( ...
    nodos,aristas,nodoInicial, ...
    1:numeroNodosVoronoi,obstaculos,nConexiones,vertices,aristasGeom,radioRobot);

aristas = conectarTerminal( ...
    nodos,aristas,nodoFinal, ...
    1:numeroNodosVoronoi,obstaculos,nConexiones,vertices,aristasGeom,radioRobot);

% 若起点和终点之间可直接连通，也把直连边加入图。
if segmentoLibre(puntoInicial,puntoFinal,obstaculos,vertices,aristasGeom,radioRobot)
    aristas = agregarAristaUnica(aristas,nodoInicial,nodoFinal);
end

end


%% ########################################################################

function aristas = conectarTerminal( ...
    nodos,aristas,idTerminal,idsCandidatos,obstaculos,nConexiones,vertices,aristasGeom,radioRobot)

terminal = nodos(idTerminal,:);
puntosCandidatos = nodos(idsCandidatos,:);

distancias = sqrt(sum((puntosCandidatos-terminal).^2,2));
[~,orden] = sort(distancias,'ascend');

numeroConectadas = 0;
% Evitar atajos terminales largos que ocultan el trazado Voronoi.
maxLongitudTerminal=2.2;

for k = 1:numel(orden)

    idCandidato = idsCandidatos(orden(k));

    if distancias(orden(k))<=maxLongitudTerminal && ...
       segmentoLibre(terminal,nodos(idCandidato,:),obstaculos,vertices,aristasGeom,radioRobot)

        aristas = agregarAristaUnica( ...
            aristas,idTerminal,idCandidato);

        numeroConectadas = numeroConectadas+1;

        if numeroConectadas>=nConexiones
            break;
        end
    end
end

if numeroConectadas==0
    error('起点或终点无法连接到 Voronoi 图。');
end

end


%% ########################################################################

function libre = segmentoLibre(P1,P2,obstaculos,vertices,aristas,radioRobot)
% Comprobacion robusta: intersecciones con TODOS los bordes poligonales.
% No se acepta una cuerda que atraviese un obstaculo entre dos muestras.
libre = ~puntoNoValidoRobotCircular(P1,obstaculos,vertices,aristas,radioRobot) && ...
        ~puntoNoValidoRobotCircular(P2,obstaculos,vertices,aristas,radioRobot);
if ~libre, return; end
for k=1:numel(obstaculos)
 Q=obstaculos{k};
 for j=1:size(Q,1)
  A=Q(j,:); B=Q(mod(j,size(Q,1))+1,:);
  if segmentosCruzan(P1,P2,A,B)
   libre=false;return;
  end
 end
end
% Asegurar que el segmento no permanece dentro de un obstaculo.
for t=[0.25 0.5 0.75]
 if puntoNoValidoRobotCircular(P1+t*(P2-P1),obstaculos,vertices,aristas,radioRobot)
  libre=false;return;
 end
end
end

function tf=segmentosCruzan(A,B,C,D)
% Interseccion propia, excluye contactos exactamente en extremos.
cr=@(u,v) u(1)*v(2)-u(2)*v(1);
r=B-A; s=D-C; den=cr(r,s);
tf=false;
if abs(den)<1e-12,return;end
u=cr(C-A,s)/den; v=cr(C-A,r)/den;
eps0=1e-8;
tf=u>eps0 && u<1-eps0 && v>eps0 && v<1-eps0;
end


%% ########################################################################

function validarPuntoTerminal(P,obstaculos,vertices,aristas,radioRobot,nombre)
% 检查起点或终点是否位于可行空间中。

if puntoNoValidoRobotCircular(P,obstaculos,vertices,aristas,radioRobot)
    error('%s [%.3f, %.3f] 位于不可行区域。', ...
        nombre,P(1),P(2));
end

end


%% ########################################################################

function matrizCostes = construirMatrizCostes(nodos,aristas)
% 根据无向图边构建 Dijkstra 使用的邻接代价矩阵。
% 不相连的节点代价为 Inf，对角线代价为0。

N = size(nodos,1);
matrizCostes = inf(N,N);
matrizCostes(1:N+1:end) = 0;

for i = 1:size(aristas,1)

    a = aristas(i,1);
    b = aristas(i,2);

    coste = norm(nodos(a,:)-nodos(b,:));

    matrizCostes(a,b) = min(matrizCostes(a,b),coste);
    matrizCostes(b,a) = min(matrizCostes(b,a),coste);
end

end


%% ########################################################################